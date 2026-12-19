# raspimouse_python_ros2

ROS 2 node for Raspberry Pi Mouse, built on [raspimouse_python_driver](https://github.com/YusukeKato/raspimouse_python_driver).

- `raspimouse_python_ros2`: the node (topics, service, actions)
- `raspimouse_python_msgs`: the action definitions

This is an unofficial package developed by volunteers.
Topic names and types follow the official [rt-net/raspimouse2](https://github.com/rt-net/raspimouse2).

## Requirements

- Raspberry Pi 4 with Ubuntu 24.04 and ROS 2 Jazzy
- The setup of [raspimouse_python_driver](https://github.com/YusukeKato/raspimouse_python_driver#setup) (config.txt, udev rule)

## Build

```bash
sudo apt install python3-vcstool python3-colcon-common-extensions python3-rosdep
```

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/YusukeKato/raspimouse_python_ros2.git
vcs import < raspimouse_python_ros2/raspimouse_python_ros2.repos
```

```bash
cd ~/ros2_ws
rosdep install --from-paths src -y --ignore-src
colcon build
```

## Run

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch raspimouse_python_ros2 raspimouse.launch.py
```

Turn on the motor power and drive forward at 0.15 m/s:

```bash
ros2 service call /motor_power std_srvs/srv/SetBool "{data: true}"
```

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/TwistStamped "{twist: {linear: {x: 0.15}}}"
```

The robot stops when `cmd_vel` stops for `cmd_vel_timeout` (0.5 s).

Drive 0.3 m forward at 0.15 m/s, then turn 90 degrees to the left, and stop at the targets:

```bash
ros2 action send_goal --feedback /drive_distance raspimouse_python_msgs/action/DriveDistance "{distance: 0.3, speed: 0.15}"
```

```bash
ros2 action send_goal --feedback /rotate raspimouse_python_msgs/action/Rotate "{angle: 1.5708, angular_speed: 3.14}"
```

Goals are rejected while the motor power is off or another goal runs; `cmd_vel` is ignored while a goal runs.

To try the node on a PC without the robot, add `use_mock_backend:=true` to the launch command.

## Interfaces

| Name | Type | |
|---|---|---|
| `cmd_vel` | geometry_msgs/TwistStamped (Twist with `use_stamped_cmd_vel: false`) | subscribed |
| `leds` | raspimouse_msgs/Leds | subscribed |
| `buzzer` | std_msgs/Int16 (Hz, 0 stops) | subscribed |
| `motor_power` | std_srvs/SetBool | service |
| `drive_distance` | raspimouse_python_msgs/DriveDistance (distance [m], speed [m/s]) | action |
| `rotate` | raspimouse_python_msgs/Rotate (angle [rad], angular_speed [rad/s]) | action |
| `odom` | nav_msgs/Odometry, and TF `odom` -> `base_footprint` | published |
| `light_sensors` | raspimouse_msgs/LightSensors | published |
| `switches` | raspimouse_msgs/Switches | published |
| `battery` | sensor_msgs/BatteryState (voltage only) | published |

Parameters and their defaults: [config/raspimouse.yaml](raspimouse_python_ros2/config/raspimouse.yaml).

### Wheel odometry uncertainty

Set `odom_pose_covariance` and `odom_twist_covariance` to six non-negative
floating-point variances each, ordered x, y, z, roll, pitch, yaw. These fill
the diagonal of each covariance matrix on `odom`. Off-diagonal entries stay zero.

Pose defaults to 0.01 m² for x and y and 0.04 rad² for yaw. Twist defaults to
0.01 (m/s)² for forward speed and 0.04 (rad/s)² for yaw rate. The remaining
axes default to 1,000,000 because the wheels do not measure them. These are
starting values. Tune them for your robot and surface before fusing with an IMU.

## Test

```bash
cd ~/ros2_ws
colcon test --packages-select raspimouse_python_ros2
colcon test-result --verbose
```

## License

[MIT](LICENSE)
