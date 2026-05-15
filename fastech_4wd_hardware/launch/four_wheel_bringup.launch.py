from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = FindPackageShare("fastech_4wd_hardware")

    use_mock = LaunchConfiguration("use_mock")
    rear_drive_mode = LaunchConfiguration("rear_drive_mode")
    controller_config = LaunchConfiguration("controller_config")
    launch_gui = LaunchConfiguration("launch_gui")

    robot_description_content = Command([
        "xacro ",
        PathJoinSubstitution([
            pkg_share,
            "urdf",
            "four_wheel_robot.urdf.xacro"
        ]),

        " use_mock:=", use_mock,
        " rear_drive_mode:=", rear_drive_mode,

        " front_left_ip:=", LaunchConfiguration("front_left_ip"),
        " front_right_ip:=", LaunchConfiguration("front_right_ip"),
        " rear_left_ip:=", LaunchConfiguration("rear_left_ip"),
        " rear_right_ip:=", LaunchConfiguration("rear_right_ip"),

        " front_left_axis_id:=", LaunchConfiguration("front_left_axis_id"),
        " front_right_axis_id:=", LaunchConfiguration("front_right_axis_id"),
        " rear_left_axis_id:=", LaunchConfiguration("rear_left_axis_id"),
        " rear_right_axis_id:=", LaunchConfiguration("rear_right_axis_id"),

        " default_port:=", LaunchConfiguration("default_port"),
        " pulses_per_wheel_rev:=", LaunchConfiguration("pulses_per_wheel_rev"),
        " pulses_per_rad:=", LaunchConfiguration("pulses_per_rad"),
    ])

    robot_description = {
        "robot_description": ParameterValue(
            robot_description_content,
            value_type=str
        )
    }

    return LaunchDescription([
        # ------------------------------------------------------------
        # Default launch settings
        # ------------------------------------------------------------
        DeclareLaunchArgument(
            "use_mock",
            default_value="false",
            description="false = real FASTECH hardware"
        ),

        # Normal robot mode:
        # front wheels controlled by diff_drive_controller
        # rear wheels mirror front wheels in hardware


        # DeclareLaunchArgument(
        #     "rear_drive_mode",
        #     default_value="mirror_front",
        #     description="mirror_front, independent, or passive"
        # ),

        DeclareLaunchArgument(
            "rear_drive_mode",
            default_value="independent",    # change independent to mirror_front when want to use AWD mode
            description="independent mode allows true individual wheel control"
        ),
        # Correct current IP mapping
        DeclareLaunchArgument("front_left_ip", default_value="192.168.0.1"),
        DeclareLaunchArgument("front_right_ip", default_value="192.168.0.2"),
        DeclareLaunchArgument("rear_left_ip", default_value="192.168.0.3"),
        DeclareLaunchArgument("rear_right_ip", default_value="192.168.0.4"),

        # FASTECH board IDs
        DeclareLaunchArgument("front_left_axis_id", default_value="0"),
        DeclareLaunchArgument("front_right_axis_id", default_value="1"),
        DeclareLaunchArgument("rear_left_axis_id", default_value="2"),
        DeclareLaunchArgument("rear_right_axis_id", default_value="3"),

        DeclareLaunchArgument("default_port", default_value="2001"),

        # Your gear ratio is 100:1.
        # 4000 pulse/rev motor × 100 = 400000 pulse/wheel-rev
        DeclareLaunchArgument(
            "pulses_per_wheel_rev",
            default_value="4500000",
            description="Effective pulses per wheel revolution"
        ),

        # Kept only for compatibility with older xacro files
        DeclareLaunchArgument("pulses_per_rad", default_value="795774.715"),

        DeclareLaunchArgument(
            "controller_config",
            default_value=PathJoinSubstitution([
                pkg_share,
                "config",
                "four_wheel_controllers.yaml"
            ])
        ),

        DeclareLaunchArgument(
            "launch_gui",
            default_value="true",
            description="Launch PyQt GUI automatically"
        ),

        # ------------------------------------------------------------
        # Robot state publisher
        # ------------------------------------------------------------
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            output="screen",
            parameters=[robot_description],
        ),

        # ------------------------------------------------------------
        # ros2_control
        # ------------------------------------------------------------
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[
                robot_description,
                controller_config
            ],
            output="screen",
        ),

        # ------------------------------------------------------------
        # Controllers
        # ------------------------------------------------------------
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "joint_state_broadcaster",
                "--controller-manager",
                "/controller_manager"
            ],
            output="screen",
        ),

        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "diff_drive_controller",
                "--controller-manager",
                "/controller_manager"
            ],
            output="screen",
        ),

        # Individual wheel controllers are loaded inactive.
        # The GUI can switch to them when needed.
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "front_left_wheel_controller",
                "--controller-manager",
                "/controller_manager",
                "--inactive"
            ],
            output="screen",
        ),

        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "front_right_wheel_controller",
                "--controller-manager",
                "/controller_manager",
                "--inactive"
            ],
            output="screen",
        ),

        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "rear_left_wheel_controller",
                "--controller-manager",
                "/controller_manager",
                "--inactive"
            ],
            output="screen",
        ),

        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "rear_right_wheel_controller",
                "--controller-manager",
                "/controller_manager",
                "--inactive"
            ],
            output="screen",
        ),

        # ------------------------------------------------------------
        # GUI
        # ------------------------------------------------------------
        TimerAction(
            period=3.0,
            actions=[
                Node(
                    condition=IfCondition(launch_gui),
                    package="fastech_4wd_hardware",
                    executable="four_wheel_teleop_gui.py",
                    name="four_wheel_teleop_gui",
                    output="screen",
                    parameters=[{
                        "cmd_topic": "/diff_drive_controller/cmd_vel",
                        "frame_id": "base_link",

                        "front_left_cmd_topic": "/front_left_wheel_controller/commands",
                        "front_right_cmd_topic": "/front_right_wheel_controller/commands",
                        "rear_left_cmd_topic": "/rear_left_wheel_controller/commands",
                        "rear_right_cmd_topic": "/rear_right_wheel_controller/commands",

                        "controller_manager": "/controller_manager",
                    }],
                )
            ]
        ),
    ])