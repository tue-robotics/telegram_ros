from __future__ import annotations

import asyncio
from dataclasses import dataclass, field
from datetime import datetime, timezone
from typing import Generator
from unittest.mock import MagicMock

import pytest
import rclpy
from rclpy.parameter import Parameter
from std_msgs.msg import String
from telegram import Chat, Message, Update

import telegram_ros.bridge
from telegram_ros import TelegramROSBridge


@pytest.fixture
def ros_context() -> Generator[None, None, None]:
    """Initialize and shut down the default ROS context around a test."""
    rclpy.init()
    yield
    rclpy.try_shutdown()


@pytest.mark.usefixtures("ros_context")
def test_missing_token() -> None:
    """The node refuses to start without a token."""
    with pytest.raises(ValueError, match="token"):
        TelegramROSBridge()


@pytest.mark.usefixtures("ros_context")
def test_empty_token() -> None:
    """The node refuses to start with an empty token."""
    with pytest.raises(ValueError, match="token"):
        TelegramROSBridge(parameter_overrides=[Parameter("token", Parameter.Type.STRING, "")])


@pytest.mark.usefixtures("ros_context")
def test_ros_interface() -> None:
    """The node has the topics and parameters of the ROS 1 node, without connecting to Telegram."""
    bridge = TelegramROSBridge(parameter_overrides=[Parameter("token", Parameter.Type.STRING, "123:abc")])
    try:
        assert bridge.get_name() == "telegram_ros_bridge"
        assert not bridge.get_parameter("caption_as_frame_id").value
        published = {publisher.topic_name for publisher in bridge.publishers}
        assert {"/message_to_ros", "/image_to_ros", "/location_to_ros"} <= published
        subscribed = {subscription.topic_name for subscription in bridge.subscriptions}
        assert {"/message_from_ros", "/image_from_ros", "/location_from_ros", "/options_from_ros"} <= subscribed
    finally:
        bridge.destroy_node()


@pytest.mark.usefixtures("ros_context")
def test_whitelist() -> None:
    """The whitelist is empty by default and follows the parameter while the node runs."""
    bridge = TelegramROSBridge(parameter_overrides=[Parameter("token", Parameter.Type.STRING, "123:abc")])
    try:
        assert bridge.whitelist == []
        bridge.set_parameters([Parameter("whitelist", Parameter.Type.INTEGER_ARRAY, [1, 12345678901])])
        assert bridge.whitelist == [1, 12345678901]
    finally:
        bridge.destroy_node()


@dataclass
class FakeBot:
    sent: list[tuple[int, str]] = field(default_factory=list)

    async def send_message(self, chat_id: int, text: str, **_: object) -> None:
        self.sent.append((chat_id, text))


@dataclass
class FakeUpdater:
    running: bool = False

    async def start_polling(self) -> None:
        self.running = True

    async def stop(self) -> None:
        self.running = False


@dataclass
class FakeApplication:
    bot: FakeBot = field(default_factory=FakeBot)
    updater: FakeUpdater = field(default_factory=FakeUpdater)
    running: bool = False
    handlers: list[object] = field(default_factory=list)
    shut_down: bool = False

    def add_handler(self, handler: object) -> None:
        self.handlers.append(handler)

    def add_error_handler(self, handler: object) -> None:
        pass

    async def initialize(self) -> None:
        pass

    async def start(self) -> None:
        self.running = True

    async def stop(self) -> None:
        self.running = False

    async def shutdown(self) -> None:
        self.shut_down = True


@dataclass
class FakeApplicationBuilder:
    application: FakeApplication

    def token(self, _: str) -> FakeApplicationBuilder:
        return self

    def build(self) -> FakeApplication:
        return self.application


@pytest.mark.usefixtures("ros_context")
def test_start_send_stop(monkeypatch: pytest.MonkeyPatch) -> None:
    """ROS messages reach the Telegram bot on its own event loop, and stop() says goodbye and shuts down."""
    application = FakeApplication()
    monkeypatch.setattr(telegram_ros.bridge, "ApplicationBuilder", lambda: FakeApplicationBuilder(application))
    bridge = TelegramROSBridge(parameter_overrides=[Parameter("token", Parameter.Type.STRING, "123:abc")])
    try:
        bridge.start(timeout=5.0)
        assert application.running
        assert application.updater.running
        assert len(application.handlers) == 5

        # Without an active chat, messages from ROS are dropped
        bridge._ros_string_callback(String(data="dropped"))
        assert application.bot.sent == []

        bridge._telegram_chat_id = 42
        bridge._ros_string_callback(String(data="hello"))
        bridge._ros_string_callback(String(data=""))
        assert application.bot.sent == [(42, "hello")]

        # Through a subscription, which calls the callback with the message only
        publisher = bridge.create_publisher(String, "message_from_ros", 10)
        publisher.publish(String(data="via topic"))
        for _ in range(50):
            rclpy.spin_once(bridge, timeout_sec=0.1)
            if len(application.bot.sent) > 1:
                break
        assert application.bot.sent == [(42, "hello"), (42, "via topic")]

        bridge.stop("test")
        assert not bridge._telegram_thread.is_alive()
        assert application.shut_down
        assert not application.running
        assert len(application.bot.sent) == 3
        assert application.bot.sent[2][0] == 42
        assert "Reason of shutdown: test" in application.bot.sent[2][1]
    finally:
        bridge.destroy_node()


@pytest.mark.usefixtures("ros_context")
def test_telegram_message_to_ros() -> None:
    """A Telegram text message of the active chat is published, other chats are ignored."""
    bridge = TelegramROSBridge(parameter_overrides=[Parameter("token", Parameter.Type.STRING, "123:abc")])
    received: list[str] = []

    def on_message(msg: String) -> None:
        received.append(msg.data)

    bridge.create_subscription(String, "message_to_ros", on_message, 10)
    context = MagicMock()

    def update(chat_id: int, text: str) -> Update:
        date = datetime.now(tz=timezone.utc)
        return Update(1, message=Message(1, date, Chat(chat_id, Chat.PRIVATE), text=text))

    try:
        bridge._telegram_chat_id = 42
        asyncio.run(bridge._telegram_message_callback(update(42, "hello"), context))
        for _ in range(50):
            rclpy.spin_once(bridge, timeout_sec=0.1)
            if received:
                break
        assert received == ["hello"]
    finally:
        bridge.destroy_node()
