# Migrating from ROS 1

The ROS 1 version is on the [`ros1`](https://github.com/tue-robotics/telegram_ros/tree/ros1) branch. The repository
now holds two packages:

| Package | Contents |
|---|---|
| `telegram_ros_interfaces` | The `Options` message (ament_cmake, rosidl) |
| `telegram_ros` | The `telegram_ros_bridge` node and the `TelegramROSBridge` class (ament_python, rclpy) |

## Interfaces

The `Options` message moved from `telegram_ros` to `telegram_ros_interfaces`. Its fields are unchanged.

| ROS 1 | ROS 2 |
|---|---|
| `telegram_ros/Options` | `telegram_ros_interfaces/msg/Options` |

```python
# ROS 1
from telegram_ros.msg import Options

# ROS 2
from telegram_ros_interfaces.msg import Options
```

In `package.xml`, a package that only publishes `Options` depends on `telegram_ros_interfaces` instead of
`telegram_ros`.

## Running the node

The executable, node name, topics and the `token` and `caption_as_frame_id` parameters are unchanged.

```bash
# ROS 1
rosrun telegram_ros telegram_ros_bridge _token:="YourToken:FromBotFather"
rosparam set /telegram_ros_bridge/whitelist '[1, 2]'

# ROS 2
ros2 run telegram_ros telegram_ros_bridge --ros-args -p token:="YourToken:FromBotFather"
ros2 param set /telegram_ros_bridge whitelist "[1, 2]"
```

The ROS 2 launch file is `robot_launch_files`' `launch/interaction/telegram.launch.py`.

### Parameters

| Parameter | ROS 1 | ROS 2 |
|---|---|---|
| `token` | string, required | string, required. Without it, the node logs a fatal error and exits with code 1 |
| `caption_as_frame_id` | bool, default `False` | bool, default `false` |
| `whitelist` | `False` or a list of user IDs, read from the parameter server on every `/start` | integer array, read on every `/start`, so `ros2 param set` still works while the node runs. Leave it unset to allow everyone |

`whitelist: false` is no longer accepted, because a ROS 2 parameter has one type. Leave the parameter out instead. An
empty list (`[]`) in a YAML parameter file has no integer type either, so leave it out too.

## Python API

`TelegramROSBridge` is now an rclpy `Node`. It reads its own parameters, instead of taking them as arguments.

```python
# ROS 1
rospy.init_node("telegram_ros_bridge")
bridge = TelegramROSBridge(rospy.get_param("~token"), rospy.get_param("~caption_as_frame_id", False))
bridge.spin()

# ROS 2
rclpy.init()
bridge = TelegramROSBridge()  # node_name="telegram_ros_bridge", namespace=None, parameter_overrides=None
bridge.spin()
```

- `TelegramROSBridge(...)` raises `ValueError` when the `token` parameter is not set or empty.
- `spin()` starts the Telegram Application, spins the node with `rclpy.spin()`, and stops the Telegram Application when
  spinning ends. It re-raises the `KeyboardInterrupt` or `ExternalShutdownException` that ended it.
- `start(timeout=30.0)` and `stop(reason)` do the two halves of `spin()`, for use with your own executor. `start()`
  raises the `telegram.error.TelegramError` that stopped the Telegram Application from starting, e.g. `InvalidToken`,
  and `RuntimeError` when it didn't start within the timeout. Before, these errors were only printed in the background
  thread and `spin()` raised `RuntimeError` after 30 seconds.
- `whitelist` is a new read-only property with the current whitelist.

## Changes in behaviour

No action is needed for these.

- The shutdown message to the active chat now says why the node stopped (`keyboard interrupt`, `ROS shutdown` or `the
  node stopped spinning`), like the reason rospy passed to the pre-shutdown hook before.
- A failed send to Telegram from a ROS callback is logged for every `TelegramError`, not only for `TimedOut`, so it
  can't stop the executor.
- Telegram updates without a new message, e.g. edited messages, are ignored. Before, they raised an `AttributeError`
  that the error handler logged.
- With `caption_as_frame_id`, a photo without a caption keeps an empty `frame_id`. Before, rospy rejected the `None`
  caption when publishing.

## Users in tue-robotics

These were not changed with the migration:

| Repository | Use | Change needed |
|---|---|---|
| [hmi_telegram](https://github.com/tue-robotics/hmi_telegram) | Publishes `telegram_ros.msg.Options`, depends on `telegram_ros`, starts `telegram_ros_bridge` in `launch/test_autocompletions.launch` | Import `telegram_ros_interfaces.msg.Options`, depend on `telegram_ros_interfaces`, port the launch file |
| [tue_robocup](https://github.com/tue-robotics/tue_robocup) | `challenge_final`'s `select_option_for_image.py` publishes `telegram_ros.msg.Options` | Import `telegram_ros_interfaces.msg.Options` |
| [robot_launch_files](https://github.com/tue-robotics/robot_launch_files) | `launch/interaction/telegram.launch.py` starts `telegram_ros_bridge` with `token` and `caption_as_frame_id` | None, it already matches |
| [tue_metapackages](https://github.com/tue-robotics/tue_metapackages) | `hero2` depends on `telegram_ros` | None |

## python-telegram-bot

`telegram_ros` needs python-telegram-bot 20 or newer, as on the `ros1` branch. It is tested with 20.8, the version
in Ubuntu 24.04 (`python3-python-telegram-bot`), and with the latest release from PyPI, which tue-env installs through
its `python3-telegram-bot` target.

## Documentation and CI

- The documentation is built with rosdoc2, which tue-env uses on ROS 2, configured by `telegram_ros/rosdoc2.yaml`.
  The `docs` submodule (`tue_documentation_python`) and `rosdoc.yaml` are removed: rosdoc2 ignores `rosdoc.yaml` and
  generates the Python API documentation itself.
- CI builds every modified package on Jazzy and Rolling. ruff, mypy and xmllint run as tests, which replaces the black
  workflow.
