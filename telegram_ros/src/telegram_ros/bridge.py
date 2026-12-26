"""Bridge between a Telegram chat conversation and ROS 2."""

from __future__ import annotations

import asyncio
import concurrent.futures
import functools
import threading
from io import BytesIO
from typing import Any, Callable, Coroutine, TypeVar

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.exceptions import ParameterUninitializedException
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image, NavSatFix
from std_msgs.msg import Header, String
from telegram import Bot, Location, ReplyKeyboardMarkup, Update
from telegram.error import TelegramError
from telegram.ext import Application, ApplicationBuilder, CommandHandler, ContextTypes, MessageHandler, filters
from telegram_ros_interfaces.msg import Options

T = TypeVar("T")
TelegramCallback = Callable[["TelegramROSBridge", Update, ContextTypes.DEFAULT_TYPE], Coroutine[Any, Any, None]]
RosCallback = Callable[["TelegramROSBridge", int, Any], None]

#: Maximum number of buttons on a row of the reply keyboard of an Options message
OPTIONS_PER_ROW = 5


def telegram_callback(callback_function: TelegramCallback) -> TelegramCallback:
    """Restrict a Telegram callback to the active chat, or ask the user to /start one.

    Args:
        callback_function: A coroutine callback function taking a telegram.Update and a context

    Returns:
        Wrapped coroutine callback function
    """

    @functools.wraps(callback_function)
    async def wrapper(self: TelegramROSBridge, update: Update, context: ContextTypes.DEFAULT_TYPE) -> None:
        self.get_logger().debug(f"Incoming update from telegram: {update}")
        if update.message is None:
            self.get_logger().debug("Discarding update without a (new) message")
        elif self._telegram_chat_id is None:
            self.get_logger().warning("Discarding message. No active chat_id.")
            await update.message.reply_text("ROS Bridge not initialized. Type /start to set-up ROS bridge")
        elif self._telegram_chat_id != update.message.chat_id:
            self.get_logger().warning("Discarding message. Invalid chat_id")
            await update.message.reply_text(
                "ROS Bridge initialized to another chat_id. Type /start to connect to this chat_id"
            )
        else:
            await callback_function(self, update, context)

    return wrapper


def ros_callback(callback_function: RosCallback) -> Callable[[TelegramROSBridge, Any], None]:
    """Verify that there is an active chat id and handle Telegram errors.

    Args:
        callback_function: A callback function taking the active chat id and a ROS message

    Returns:
        Wrapped callback function, taking a ROS message
    """

    def wrapper(self: TelegramROSBridge, msg: Any) -> None:  # noqa: ANN401
        chat_id = self._telegram_chat_id
        if chat_id is None:
            self.get_logger().error(f"ROS Bridge not initialized, dropping message of type {type(msg).__name__}")
            return
        try:
            callback_function(self, chat_id, msg)
        except TelegramError as e:
            self.get_logger().error(f"Telegram error: {e}")

    # Not functools.wraps: rclpy inspects the signature of a subscription callback, following __wrapped__, to decide
    # whether to pass the MessageInfo as well. The signature of the wrapper, (msg), is the one rclpy has to see.
    wrapper.__name__ = callback_function.__name__
    wrapper.__qualname__ = callback_function.__qualname__
    wrapper.__doc__ = callback_function.__doc__
    return wrapper


class TelegramROSBridge(Node):
    """ROS 2 node that bridges between a Telegram chat conversation and ROS.

    As of python-telegram-bot 20, the library is fully asyncio based, while the rclpy executor blocks the thread that
    spins it. The Telegram Application, together with its own asyncio event loop, therefore runs in a dedicated
    background thread. Coroutines triggered from ROS callbacks are scheduled onto this loop with
    :func:`asyncio.run_coroutine_threadsafe`.

    Parameters:
        token (string): Telegram Bot API token, required
        caption_as_frame_id (bool): Put the caption of an incoming image in the frame_id of the Image message
        whitelist (integer array): Telegram user IDs that are allowed to /start a chat, unset allows everyone
    """

    def __init__(
        self,
        node_name: str = "telegram_ros_bridge",
        *,
        namespace: str | None = None,
        parameter_overrides: list[Parameter] | None = None,
    ) -> None:
        """Create the node, read its parameters and create its publishers and subscriptions.

        The Telegram connection is only made by :meth:`start` (or :meth:`spin`).

        Args:
            node_name: Name of the node
            namespace: Namespace of the node, see :class:`rclpy.node.Node`
            parameter_overrides: Parameter values that override the ones from the command line, see
                :class:`rclpy.node.Node`

        Raises:
            ValueError: The token parameter is not set
        """
        super().__init__(node_name, namespace=namespace, parameter_overrides=parameter_overrides)

        self.declare_parameter("token", Parameter.Type.STRING)
        self.declare_parameter("caption_as_frame_id", value=False)
        self.declare_parameter("whitelist", Parameter.Type.INTEGER_ARRAY)

        try:
            self._api_token = self.get_parameter("token").get_parameter_value().string_value
        except ParameterUninitializedException:
            self._api_token = ""
        if not self._api_token:
            msg = "Parameter 'token' is not set, it must hold the Telegram Bot API token"
            raise ValueError(msg)
        self._caption_as_frame_id = self.get_parameter("caption_as_frame_id").get_parameter_value().bool_value

        self._from_telegram_string_publisher = self.create_publisher(String, "message_to_ros", 10)
        self._from_telegram_image_publisher = self.create_publisher(Image, "image_to_ros", 10)
        self._from_telegram_location_publisher = self.create_publisher(NavSatFix, "location_to_ros", 10)

        self._to_telegram_string_subscriber = self.create_subscription(
            String, "message_from_ros", self._ros_string_callback, 10
        )
        self._to_telegram_image_subscriber = self.create_subscription(
            Image, "image_from_ros", self._ros_image_callback, 10
        )
        self._to_telegram_location_subscriber = self.create_subscription(
            NavSatFix, "location_from_ros", self._ros_location_callback, 10
        )
        self._to_telegram_options_subscriber = self.create_subscription(
            Options, "options_from_ros", self._ros_options_callback, 10
        )

        self._cv_bridge = CvBridge()

        # Telegram IO
        self._telegram_chat_id: int | None = None

        self._event_loop = asyncio.new_event_loop()
        # Resolved once the Telegram Application is polling, or holds the exception that prevented it
        self._started: concurrent.futures.Future[None] = concurrent.futures.Future()
        self._stop_event: asyncio.Event | None = None  # Created inside the event loop thread
        self._telegram_thread = threading.Thread(target=self._run_event_loop, name="telegram_event_loop", daemon=True)
        # Built inside _telegram_main() so all asyncio primitives are created in the correct event loop context
        self._application: Application | None = None

    @property
    def whitelist(self) -> list[int]:
        """Telegram user IDs that are allowed to /start a chat, empty when everyone is allowed.

        Read from the parameter on every access, so it can be changed while the node runs.
        """
        try:
            return list(self.get_parameter("whitelist").get_parameter_value().integer_array_value)
        except ParameterUninitializedException:
            return []

    def start(self, timeout: float = 30.0) -> None:
        """Start the Telegram Application in a background thread and wait until it is polling for updates.

        Args:
            timeout: Seconds to wait for the Telegram Application to start

        Raises:
            telegram.error.TelegramError: The Telegram Application could not connect, e.g. because of an invalid token
            RuntimeError: The Telegram Application did not start within the timeout
        """
        self._telegram_thread.start()
        try:
            self._started.result(timeout=timeout)
        except concurrent.futures.TimeoutError:
            msg = f"Telegram event loop failed to start within {timeout} seconds"
            raise RuntimeError(msg) from None
        self.get_logger().info("Telegram updater started polling")

    def stop(self, reason: str) -> None:
        """Send a goodbye message to the current chat and stop the Telegram Application.

        Args:
            reason: Reason of the shutdown, shown to the Telegram user
        """
        if self._stop_event is None or not self._telegram_thread.is_alive():
            return
        chat_id = self._telegram_chat_id
        if chat_id is not None:
            try:
                self._run_coroutine(
                    self._bot.send_message(
                        chat_id,
                        f"Stopping Telegram ROS bridge, ending this chat. Reason of shutdown: {reason}."
                        " Type /start to connect again after starting a new Telegram ROS bridge.",
                    )
                )
            except TelegramError as e:
                self.get_logger().error(f"Could not send the shutdown message: {e}")
        self.get_logger().info("Shutting down Telegram updater ...")
        self._event_loop.call_soon_threadsafe(self._stop_event.set)
        self._telegram_thread.join(timeout=30.0)

    def spin(self) -> None:
        """Start the Telegram Application, spin this node until ROS shuts down, then stop the Telegram Application.

        Raises:
            KeyboardInterrupt: On SIGINT, after stopping the Telegram Application
            rclpy.executors.ExternalShutdownException: On a ROS shutdown, after stopping the Telegram Application
        """
        self.start()
        reason = "the node stopped spinning"
        try:
            self.get_logger().info("Spinning ..")
            rclpy.spin(self)
        except KeyboardInterrupt:
            reason = "keyboard interrupt"
            raise
        except ExternalShutdownException:
            reason = "ROS shutdown"
            raise
        finally:
            self.stop(reason)

    @property
    def _bot(self) -> Bot:
        """The Telegram bot of the Application.

        Raises:
            RuntimeError: The Telegram Application is not created yet
        """
        if self._application is None:
            msg = "The Telegram Application is not created yet"
            raise RuntimeError(msg)
        bot: Bot = self._application.bot
        return bot

    def _run_event_loop(self) -> None:
        """Thread target: install the event loop on this thread and run the Telegram Application until shutdown."""
        asyncio.set_event_loop(self._event_loop)
        try:
            self._event_loop.run_until_complete(self._telegram_main())
        except Exception as e:
            if self._started.done():
                raise
            # Report the failure to start() instead of only printing it in this thread
            self._started.set_exception(e)
        finally:
            self._event_loop.close()

    async def _telegram_main(self) -> None:
        """Initialize, start and poll the Telegram Application, then wait for the stop event before shutting down."""
        self._stop_event = asyncio.Event()

        # Build the Application here, inside the running event loop, so that all internal asyncio primitives
        # (e.g. asyncio.Queue) are bound to self._event_loop.
        application = ApplicationBuilder().token(self._api_token).build()
        application.add_error_handler(self._telegram_error_callback)
        application.add_handler(CommandHandler("start", self._telegram_start_callback))
        application.add_handler(CommandHandler("stop", self._telegram_stop_callback))
        application.add_handler(MessageHandler(filters.TEXT, self._telegram_message_callback))
        application.add_handler(MessageHandler(filters.PHOTO, self._telegram_photo_callback))
        application.add_handler(MessageHandler(filters.LOCATION, self._telegram_location_callback))
        updater = application.updater
        if updater is None:
            msg = "The Telegram Application has no updater"
            raise RuntimeError(msg)
        self._application = application

        await application.initialize()
        try:
            await application.start()
            await updater.start_polling()
            self._started.set_result(None)
            await self._stop_event.wait()
        finally:
            if updater.running:
                await updater.stop()
            if application.running:
                await application.stop()
            await application.shutdown()

    def _run_coroutine(self, coroutine: Coroutine[Any, Any, T]) -> T:
        """Schedule a coroutine on the Telegram event loop from another (e.g. a ROS) thread and wait for its result.

        Args:
            coroutine: The coroutine to run on the Telegram event loop

        Returns:
            The result of the coroutine
        """
        future = asyncio.run_coroutine_threadsafe(coroutine, self._event_loop)
        return future.result()

    async def _telegram_error_callback(self, update: object, context: ContextTypes.DEFAULT_TYPE) -> None:
        """Log an error that occurred while handling a Telegram update.

        Args:
            update: The update that caused the error (may be None)
            context: The context holding the error in context.error
        """
        self.get_logger().error(f"Update {update} caused error {context.error}")

    async def _telegram_start_callback(self, update: Update, _: ContextTypes.DEFAULT_TYPE) -> None:
        """Connect the bridge to the chat of a Telegram user that sends the '/start' command.

        This checks whether the user is on the whitelist, all users are allowed when the whitelist is empty.

        Args:
            update: Received update event that holds the chat_id and message data
        """
        message = update.message
        if message is None:
            return
        user_id = message.from_user.id if message.from_user is not None else None
        whitelist = self.whitelist
        if whitelist and user_id not in whitelist:
            self.get_logger().warning(f"Discarding message. User {message.from_user} not whitelisted")
            await message.reply_text(f"You (user id {user_id}) are not authorized to chat with this bot")
            return

        previous_chat_id = self._telegram_chat_id
        if previous_chat_id is not None and previous_chat_id != message.chat_id:
            self.get_logger().warning("Changing to different chat_id!")
            new_user = message.chat.first_name or "'somebody'"
            await self._bot.send_message(
                previous_chat_id, f"Lost ROS bridge connection to this chat_id {message.chat_id} ({new_user} took over)"
            )

        self.get_logger().info(f"Starting Telegram ROS bridge for new chat id {message.chat_id}")
        self._telegram_chat_id = message.chat_id

        await message.reply_text(
            f"Telegram ROS bridge initialized, only replying to chat_id {self._telegram_chat_id} (current)"
        )

    @telegram_callback
    async def _telegram_stop_callback(self, update: Update, _: ContextTypes.DEFAULT_TYPE) -> None:
        """Disconnect the user that sends the '/stop' command, who no longer receives messages.

        Args:
            update: Received update event that holds the chat_id and message data
        """
        if update.message is None:
            return
        self.get_logger().info(f"Stopping Telegram ROS bridge for chat id {self._telegram_chat_id}")
        await update.message.reply_text(
            f"Disconnecting chat_id {self._telegram_chat_id}. So long and thanks for all the fish!"
            " Type /start to reconnect"
        )
        self._telegram_chat_id = None

    @telegram_callback
    async def _telegram_message_callback(self, update: Update, _: ContextTypes.DEFAULT_TYPE) -> None:
        """Publish a Telegram text message of the bridged conversation.

        Args:
            update: Received update that holds the chat_id and message data
        """
        if update.message is None or update.message.text is None:
            return
        self._from_telegram_string_publisher.publish(String(data=update.message.text))

    @ros_callback
    def _ros_string_callback(self, chat_id: int, msg: String) -> None:
        """Send a ROS String message to the Telegram conversation.

        Args:
            chat_id: Active chat id
            msg: String message
        """
        if msg.data:
            self._run_coroutine(self._bot.send_message(chat_id, msg.data))
        else:
            self.get_logger().warning("Ignoring empty string message")

    @telegram_callback
    async def _telegram_photo_callback(self, update: Update, _: ContextTypes.DEFAULT_TYPE) -> None:
        """Publish a Telegram photo of the bridged conversation, and its caption.

        Args:
            update: Received update that holds the chat_id and message data
        """
        message = update.message
        if message is None or not message.photo:
            return
        self.get_logger().debug("Received image, downloading highest resolution image ...")
        photo_file = await message.photo[-1].get_file()
        byte_array = await photo_file.download_as_bytearray()
        self.get_logger().debug("Download complete, publishing ...")

        img = cv2.imdecode(np.asarray(byte_array, dtype=np.uint8), cv2.IMREAD_COLOR)
        msg = self._cv_bridge.cv2_to_imgmsg(img, encoding="bgr8")
        msg.header.stamp = self.get_clock().now().to_msg()

        if self._caption_as_frame_id and message.caption:
            msg.header.frame_id = message.caption
        self._from_telegram_image_publisher.publish(msg)

        if message.caption:
            self._from_telegram_string_publisher.publish(String(data=message.caption))

    @ros_callback
    def _ros_image_callback(self, chat_id: int, msg: Image) -> None:
        """Send a ROS Image message to the Telegram conversation, with its frame_id as caption.

        Args:
            chat_id: Active chat id
            msg: Image message
        """
        cv2_img = self._cv_bridge.imgmsg_to_cv2(msg, "bgr8")
        self._run_coroutine(
            self._bot.send_photo(
                chat_id, photo=BytesIO(cv2.imencode(".jpg", cv2_img)[1].tobytes()), caption=msg.header.frame_id
            )
        )

    @telegram_callback
    async def _telegram_location_callback(self, update: Update, _: ContextTypes.DEFAULT_TYPE) -> None:
        """Publish a Telegram location of the bridged conversation.

        Args:
            update: Received update that holds the chat_id and message data
        """
        if update.message is None or update.message.location is None:
            return
        self._from_telegram_location_publisher.publish(
            NavSatFix(
                header=Header(stamp=self.get_clock().now().to_msg()),
                latitude=update.message.location.latitude,
                longitude=update.message.location.longitude,
                position_covariance_type=NavSatFix.COVARIANCE_TYPE_UNKNOWN,
            )
        )

    @ros_callback
    def _ros_location_callback(self, chat_id: int, msg: NavSatFix) -> None:
        """Send a ROS NavSatFix message to the Telegram conversation.

        Args:
            chat_id: Active chat id
            msg: NavSatFix that the robot wants to share
        """
        self._run_coroutine(
            self._bot.send_location(chat_id, location=Location(longitude=msg.longitude, latitude=msg.latitude))
        )

    @ros_callback
    def _ros_options_callback(self, chat_id: int, msg: Options) -> None:
        """Send a ROS Options message to the Telegram conversation, as a question with a reply keyboard.

        Args:
            chat_id: Active chat id
            msg: Options that the robot wants to share
        """
        keyboard = [msg.options[i : i + OPTIONS_PER_ROW] for i in range(0, len(msg.options), OPTIONS_PER_ROW)]
        self._run_coroutine(
            self._bot.send_message(
                chat_id,
                text=msg.question,
                reply_markup=ReplyKeyboardMarkup(keyboard, resize_keyboard=True, one_time_keyboard=True),
            )
        )
