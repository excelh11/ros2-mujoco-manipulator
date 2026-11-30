import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, SetParameter


def generate_launch_description():
    """Start the Nav2 servers for this robot.

    Two modes are supported:

    * without a map argument the servers run on the live costmap and the map -> odom transform
      comes from slam_toolbox, so this is the mode used while building a map;
    * with map:=<file.yaml> map_server and amcl are started as well, and amcl provides
      map -> odom from a previously saved map.

    The topic wiring follows the Nav2 default: controller_server and behavior_server publish
    cmd_vel_nav, velocity_smoother smooths it to cmd_vel_smoothed, and collision_monitor is the
    last stage before /cmd_vel reaches the base.
    """
    navigation_share = get_package_share_directory("mm_navigation")

    params_file = LaunchConfiguration("params_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")
    log_level = LaunchConfiguration("log_level")
    map_yaml = LaunchConfiguration("map")
    map_provided = PythonExpression(["'", map_yaml, "' != ''"])

    remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]

    navigation_nodes = [
        "controller_server",
        "smoother_server",
        "planner_server",
        "behavior_server",
        "bt_navigator",
        "waypoint_follower",
        "velocity_smoother",
        "collision_monitor",
    ]

    servers = [
        Node(
            package="nav2_controller",
            executable="controller_server",
            name="controller_server",
            output="screen",
            parameters=[params_file],
            arguments=["--ros-args", "--log-level", log_level],
            remappings=remappings + [("cmd_vel", "cmd_vel_nav")],
        ),
        Node(
            package="nav2_smoother",
            executable="smoother_server",
            name="smoother_server",
            output="screen",
            parameters=[params_file],
            arguments=["--ros-args", "--log-level", log_level],
            remappings=remappings,
        ),
        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            output="screen",
            parameters=[params_file],
            arguments=["--ros-args", "--log-level", log_level],
            remappings=remappings,
        ),
        Node(
            package="nav2_behaviors",
            executable="behavior_server",
            name="behavior_server",
            output="screen",
            parameters=[params_file],
            arguments=["--ros-args", "--log-level", log_level],
            remappings=remappings + [("cmd_vel", "cmd_vel_nav")],
        ),
        Node(
            package="nav2_bt_navigator",
            executable="bt_navigator",
            name="bt_navigator",
            output="screen",
            parameters=[params_file],
            arguments=["--ros-args", "--log-level", log_level],
            remappings=remappings,
        ),
        Node(
            package="nav2_waypoint_follower",
            executable="waypoint_follower",
            name="waypoint_follower",
            output="screen",
            parameters=[params_file],
            arguments=["--ros-args", "--log-level", log_level],
            remappings=remappings,
        ),
        Node(
            package="nav2_velocity_smoother",
            executable="velocity_smoother",
            name="velocity_smoother",
            output="screen",
            parameters=[params_file],
            arguments=["--ros-args", "--log-level", log_level],
            remappings=remappings + [("cmd_vel", "cmd_vel_nav")],
        ),
        Node(
            package="nav2_collision_monitor",
            executable="collision_monitor",
            name="collision_monitor",
            output="screen",
            parameters=[params_file],
            arguments=["--ros-args", "--log-level", log_level],
            remappings=remappings,
        ),
    ]

    localization = [
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            output="screen",
            parameters=[params_file, {"yaml_filename": map_yaml}],
            arguments=["--ros-args", "--log-level", log_level],
        ),
        Node(
            package="nav2_amcl",
            executable="amcl",
            name="amcl",
            output="screen",
            parameters=[params_file],
            arguments=["--ros-args", "--log-level", log_level],
            remappings=remappings,
            condition=IfCondition(map_provided),
        ),
    ]

    lifecycle_manager_with_map = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_navigation",
        output="screen",
        arguments=["--ros-args", "--log-level", log_level],
        parameters=[
            {"autostart": autostart},
            {"node_names": ["map_server", "amcl"] + navigation_nodes},
        ],
        condition=IfCondition(map_provided),
    )

    lifecycle_manager_without_map = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_navigation",
        output="screen",
        arguments=["--ros-args", "--log-level", log_level],
        parameters=[{"autostart": autostart}, {"node_names": navigation_nodes}],
        condition=UnlessCondition(map_provided),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                default_value=os.path.join(navigation_share, "config", "nav2_params.yaml"),
                description="Full path to the Nav2 parameter file",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                description="Use the /clock published by the simulation",
            ),
            DeclareLaunchArgument(
                "autostart",
                default_value="true",
                description="Automatically configure and activate the lifecycle nodes",
            ),
            DeclareLaunchArgument(
                "map",
                default_value="",
                description="Optional map yaml file, for localization against a saved map",
            ),
            DeclareLaunchArgument(
                "log_level", default_value="info", description="Log level for the servers"
            ),
            GroupAction(
                actions=[SetParameter("use_sim_time", use_sim_time), *servers]
            ),
            GroupAction(
                actions=[SetParameter("use_sim_time", use_sim_time), *localization],
                condition=IfCondition(map_provided),
            ),
            lifecycle_manager_with_map,
            lifecycle_manager_without_map,
        ]
    )
