# FASTECH 4-Wheel Robot ROS 2 Package

This package is a four-wheel version of the previous FASTECH Plus-E style package.
It keeps the same main idea:

- `ros2_control` lifecycle hardware interface
- `configure -> activate -> read -> write` flow
- `diff_drive_controller` for vehicle control
- optional individual wheel controllers
- PyQt GUI for vehicle mode and individual wheel mode

## Robot assumption

The robot has four wheel joints:

| Position | Joint name | Default IP | FASTECH board ID | Direction |
|---|---|---:|---:|
| Front left | `front_left_wheel_joint` | `192.168.0.1` | `0` | `-1` |
| Front right | `front_right_wheel_joint` | `192.168.0.2` | `1` | `+1` |
| Rear left | `rear_left_wheel_joint` | `192.168.0.3` | `2` | `-1` |
| Rear right | `rear_right_wheel_joint` | `192.168.0.4` | `3` | `+1` |

Your current wheel-to-IP mapping is already set as the default in both the launch file and URDF/xacro:

```text
rear_right  = 192.168.0.4
rear_left   = 192.168.0.3
front_right = 192.168.0.2
front_left  = 192.168.0.1
```

Default wheel values are based on the earlier mobile robot setup:

| Parameter | Default |
|---|---:|
| Wheel radius | `0.085 m` |
| Wheel separation | `0.55 m` |
| Controller update rate | `50 Hz` |
| FASTECH port | `2001` |
| Pulses/radian | `795774.715` |

## Rear wheel behavior

The hardware interface supports three rear-wheel modes:

| Mode | Meaning | Use case |
|---|---|---|
| `mirror_front` | Rear-left copies front-left, rear-right copies front-right | Rear wheels are driven but should simply follow the front differential drive |
| `independent` | All four wheel commands are used directly | Full 4-motor control |
| `passive` | Rear wheel commands are forced to zero | Rear wheels are free/passive wheels |

Default is:

```bash
rear_drive_mode:=mirror_front
```

## Install

Copy the package into your workspace:

```bash
cd ~/amr_ws/src
unzip /path/to/fastech_4wd_hardware.zip
cd ~/amr_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select fastech_4wd_hardware
source install/setup.bash
```

## HOW to RUN

```bash
cd fwd_ws
```
 if some changes are made to the package first 
```bash
colcon build
```
then
```bash
source install/setup.bash
```
Use this first to verify URDF, controllers, topics, and GUI.

```bash
ros2 launch fastech_4wd_hardware four_wheel_bringup.launch.py 
```

Check controllers:

```bash
ros2 control list_controllers
ros2 control list_hardware_interfaces
```

Send a vehicle command:

```bash
ros2 topic pub /diff_drive_controller/cmd_vel geometry_msgs/msg/TwistStamped \
"{header: {frame_id: base_link}, twist: {linear: {x: 0.05}, angular: {z: 0.0}}}" -r 10
```

Stop:

```bash
ros2 topic pub /diff_drive_controller/cmd_vel geometry_msgs/msg/TwistStamped \
"{header: {frame_id: base_link}, twist: {linear: {x: 0.0}, angular: {z: 0.0}}}" -1
```

## Run GUI

Install PyQt5 if needed:

```bash
sudo apt install python3-pyqt5
```

Run:

```bash
ros2 run fastech_4wd_hardware four_wheel_teleop_gui.py
```

GUI units:

| GUI field | Internal ROS unit |
|---|---|
| Linear speed `cm/min` | converted to `m/s` |
| Angular speed `deg/min` | converted to `rad/s` |
| Individual wheel speed `deg/min` | converted to `rad/s` |



## Important tuning points

### Direction sign

If forward command makes one wheel rotate backward, change `direction` in:

```text
urdf/four_wheel_robot.urdf.xacro
```

For a normal differential robot, left and right signs are often opposite because the motors face opposite directions.

### Pulses per radian

Set this correctly for your motor encoder, gearbox, wheel pulley, and drive electronic gear ratio.

Formula:

```text
pulses_per_rad = pulses_per_wheel_revolution / (2*pi)
```

If the driver speed command expects rpm instead of pulse/s, adjust the conversion only in:

```text
src/fastech_ethernet_driver.cpp
```

### Controller conflict

`diff_drive_controller` and individual wheel controllers cannot be active at the same time because they claim the same velocity command interfaces.
The GUI switches controller mode using:

```text
/controller_manager/switch_controller
```

### idependent wheel control launch command
if you want to use the all wheel drive mode AWD in gui then just change the independent to the mirror_front in the launch file the following declare argument
```bash
DeclareLaunchArgument(
            "rear_drive_mode",
            default_value="independent",    # change independent to mirror_front when want to use AWD mode
            description="independent mode allows true individual wheel control"
        ),
```
