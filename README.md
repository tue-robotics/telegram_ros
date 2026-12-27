# telegram_ros

[![CI](https://github.com/tue-robotics/telegram_ros/actions/workflows/main.yml/badge.svg)](https://github.com/tue-robotics/telegram_ros/actions/workflows/main.yml)

Bridges between a [Telegram](https://telegram.org/) conversation and [ROS 2](https://docs.ros.org).

The ROS 1 version is on the [`ros1`](https://github.com/tue-robotics/telegram_ros/tree/ros1) branch. See
[MIGRATION.md](MIGRATION.md) for what changed.

The repository holds two packages:

- `telegram_ros_interfaces`: the `Options` message
- `telegram_ros`: the `telegram_ros_bridge` node

Only a single Telegram user can send and receive text, images and locations to/from the ROS bridge.
A user must send the `/start` command to start a conversation. A new user can then `/start` as well and take over.
Once connected, a user can type `/stop` to disconnect

Currently, there is *no* authentication other than the whitelist (Issue #6)

## Installation (from source)

Go to the `src` directory of your colcon workspace and clone the repository from GitHub:

```bash
git clone https://github.com/tue-robotics/telegram_ros.git
```

Install the required dependencies:

```bash
rosdep install --from-paths telegram_ros -y -i
```

python-telegram-bot 20 or newer is needed. Ubuntu 24.04 has it as `python3-python-telegram-bot`, otherwise install
`python-telegram-bot` with pip.

Compile your workspace

```bash
colcon build --packages-up-to telegram_ros  # source install/setup.bash afterwards
```

## Create a bot

If you don't have a bot yet, chat to [BotFather](https://core.telegram.org/bots#6-botfather) in Telegram to create one. You can provide a name for your bot and you will receive the API token.

## Run

```bash
ros2 run telegram_ros telegram_ros_bridge --ros-args -p token:="YourToken:FromBotFather"

ros2 param set /telegram_ros_bridge whitelist "[1, 2]"  # For the user IDs that should be allowed
```

Without a token, or with a token that Telegram rejects, the node logs a fatal error and exits with code 1.

## ROS API

### Topics

#### Output

- `message_to_ros` (`std_msgs/msg/String`)
- `image_to_ros` (`sensor_msgs/msg/Image`)
- `location_to_ros` (`sensor_msgs/msg/NavSatFix`)

#### Input

- `message_from_ros` (`std_msgs/msg/String`)
- `image_from_ros` (`sensor_msgs/msg/Image`)
- `location_from_ros` (`sensor_msgs/msg/NavSatFix`)
- `options_from_ros` (`telegram_ros_interfaces/msg/Options`): a question, with the options as a reply keyboard

### Parameters

- `token` (string): Telegram Bot API token, required
- `caption_as_frame_id` (bool): Whether to put the caption of the image in the frame_id (default: `false`)
- `whitelist` (integer array): Telegram user IDs that are allowed to talk with the bot. Leave it unset to allow
  everyone. It is read on every `/start`, so it can be changed while the node runs.
