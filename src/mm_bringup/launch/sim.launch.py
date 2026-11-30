import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile, ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Start the MuJoCo simulation together with ros2_control.

    Node order matters here:

    1. robot_state_publisher publishes robot_description, which the hardware interface reads.
    2. ros2_control_node from mujoco_ros2_control opens the MJCF scene, loads the hardware
       interface and the plugins from mujoco_plugins.yaml.
    3. The spawners activate the broadcasters and controllers.
    4. odometry_tf_broadcaster turns the base odometry into the odom -> base_link transform
       that the navigation stack needs.
    """
    bringup_share = FindPackageShare("mm_bringup")
    description_share = FindPackageShare("mm_description")

    xacro_file = PathJoinSubstitution([description_share, "urdf", "mm_robot.urdf.xacro"])
    controllers_file = PathJoinSubstitution([bringup_share, "config", "controllers.yaml"])
    plugins_file = PathJoinSubstitution([bringup_share, "config", "mujoco_plugins.yaml"])
    default_rviz = PathJoinSubstitution([description_share, "rviz", "robot.rviz"])

    headless = LaunchConfiguration("headless")
    mujoco_scene = LaunchConfiguration("mujoco_scene")
    use_rviz = LaunchConfiguration("rviz")
    rviz_config = LaunchConfiguration("rviz_config")

    robot_description = ParameterValue(
        Command(
            [
                "xacro ",
                xacro_file,
                " headless:=",
                headless,
                " mujoco_scene:=",
                mujoco_scene,
            ]
        ),
        value_type=str,
    )

    controllers = ["joint_state_broadcaster", "arm_controller", "gripper_controller"]

    spawners = [
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[name, "--controller-manager", "/controller_manager"],
            output="screen",
        )
        for name in controllers
    ]

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "headless",
                default_value="false",
                description="Run MuJoCo without the Simulate window",
            ),
            DeclareLaunchArgument(
                "mujoco_scene",
                default_value=PathJoinSubstitution(
                    [description_share, "mjcf", "warehouse_scene.xml"]
                ),
                description="MJCF scene loaded by the hardware interface",
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="false",
                description="Open RViz with the robot model",
            ),
            DeclareLaunchArgument(
                "rviz_config",
                default_value=default_rviz,
                description="RViz configuration file",
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                output="screen",
                parameters=[{"robot_description": robot_description}, {"use_sim_time": True}],
            ),
            Node(
                package="mujoco_ros2_control",
                executable="ros2_control_node",
                output="both",
                emulate_tty=True,
                parameters=[
                    {"use_sim_time": True},
                    ParameterFile(controllers_file),
                    ParameterFile(plugins_file),
                ],
                remappings=(
                    [("~/robot_description", "/robot_description")]
                    if os.environ.get("ROS_DISTRO") == "humble"
                    else []
                ),
                on_exit=Shutdown(),
            ),
            *spawners,
            Node(
                package="mm_bringup",
                executable="odometry_tf_broadcaster.py",
                output="screen",
                parameters=[
                    {"use_sim_time": True},
                    {"odom_topic": "/odom"},
                    {"odom_frame": "odom"},
                    {"base_frame": "base_link"},
                ],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                output="screen",
                arguments=["-d", rviz_config],
                parameters=[{"robot_description": robot_description}, {"use_sim_time": True}],
                condition=IfCondition(use_rviz),
            ),
        ]
    )
