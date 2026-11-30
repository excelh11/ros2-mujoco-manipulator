from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Start slam_toolbox in asynchronous online mode.

    slam_toolbox is a lifecycle node, so its own launch file also takes care of configuring and
    activating it. Passing slam_params_file keeps our frames and scan topic instead of the
    defaults that ship with the package.
    """
    navigation_share = FindPackageShare("mm_navigation")
    slam_launch_file = PathJoinSubstitution(
        [FindPackageShare("slam_toolbox"), "launch", "online_async_launch.py"]
    )

    slam_params_file = LaunchConfiguration("slam_params_file")
    use_sim_time = LaunchConfiguration("use_sim_time")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "slam_params_file",
                default_value=PathJoinSubstitution(
                    [navigation_share, "config", "slam_toolbox_params.yaml"]
                ),
                description="Parameter file for slam_toolbox",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                description="Use the /clock published by the simulation",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(slam_launch_file),
                launch_arguments={
                    "slam_params_file": slam_params_file,
                    "use_sim_time": use_sim_time,
                    "autostart": "true",
                }.items(),
            ),
        ]
    )
