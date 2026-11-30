import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    """Start the MoveIt 2 move_group node for this robot.

    MoveItConfigsBuilder collects the URDF, SRDF and the yaml files that describe planning and
    execution. The resulting dictionary is passed to move_group as node parameters, which is the
    same mechanism the MoveIt setup assistant produces.

    The simulation has to be running already: move_group reads joint states and the TF tree from
    the ros2_control stack that mm_bringup starts.
    """
    moveit_share = get_package_share_directory("mm_moveit_config")
    description_share = get_package_share_directory("mm_description")

    use_sim_time = LaunchConfiguration("use_sim_time")
    start_rviz = LaunchConfiguration("rviz")
    rviz_config = LaunchConfiguration("rviz_config")

    moveit_config = (
        MoveItConfigsBuilder("mm_robot", package_name="mm_moveit_config")
        .robot_description(
            file_path=os.path.join(description_share, "urdf", "mm_robot.urdf.xacro")
        )
        .robot_description_semantic(
            file_path=os.path.join(moveit_share, "config", "mm_robot.srdf")
        )
        .robot_description_kinematics(
            file_path=os.path.join(moveit_share, "config", "kinematics.yaml")
        )
        .joint_limits(file_path=os.path.join(moveit_share, "config", "joint_limits.yaml"))
        .trajectory_execution(
            file_path=os.path.join(moveit_share, "config", "moveit_controllers.yaml")
        )
        .planning_pipelines(pipelines=["ompl"], default_planning_pipeline="ompl")
        .planning_scene_monitor(
            publish_robot_description=True,
            publish_robot_description_semantic=True,
            publish_planning_scene=True,
        )
        .to_moveit_configs()
    )

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {"use_sim_time": ParameterValue(use_sim_time, value_type=bool)},
        ],
        arguments=["--ros-args", "--log-level", "info"],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        output="log",
        arguments=["-d", rviz_config],
        parameters=[moveit_config.to_dict()],
        condition=IfCondition(start_rviz),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                description="Use the /clock published by the simulation",
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="true",
                description="Open RViz with the MotionPlanning display",
            ),
            DeclareLaunchArgument(
                "rviz_config",
                default_value=os.path.join(moveit_share, "rviz", "moveit.rviz"),
                description="RViz configuration file",
            ),
            move_group_node,
            rviz_node,
        ]
    )
