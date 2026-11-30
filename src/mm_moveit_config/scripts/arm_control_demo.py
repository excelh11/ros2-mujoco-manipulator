#!/usr/bin/env python3
"""Command the arm and the gripper through the MoveIt 2 interfaces.

This script talks to move_group the same way an external program would, so every step it takes
is visible on the ROS graph:

* /compute_ik sends a GetPositionIK request and returns one joint solution.
* /move_action is the MoveGroup action: plan and, unless plan_only is set, execute.
* /compute_cartesian_path turns a list of tool poses into a straight-line trajectory, and
  /execute_trajectory plays it on the controllers.
* /gripper_controller/follow_joint_trajectory opens and closes the gripper.

Commands:
    ros2 run mm_moveit_config arm_control_demo.py ik --x 0.55 --y 0.0 --z 0.72 --rpy 3.14159 0 0
    ros2 run mm_moveit_config arm_control_demo.py joint --values 0 1.2 -1.0 0 0.8 0
    ros2 run mm_moveit_config arm_control_demo.py pose --x 0.55 --y 0.0 --z 0.72 --rpy 3.14159 0 0
    ros2 run mm_moveit_config arm_control_demo.py cartesian --x 0.55 --y -0.08 --z 0.80 --steps 8
    ros2 run mm_moveit_config arm_control_demo.py gripper --width 0.035
    ros2 run mm_moveit_config arm_control_demo.py demo
"""

import argparse
import math
import sys
import time

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose, PoseStamped, Quaternion, SolidPrimitive
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (
    Constraints,
    JointConstraint,
    MoveItErrorCodes,
    OrientationConstraint,
    PlanningOptions,
    PositionConstraint,
    RobotState,
)
from moveit_msgs.srv import GetCartesianPath, GetPositionFK, GetPositionIK
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

ARM_JOINTS = [f"arm_joint_{index}" for index in range(1, 7)]
GRIPPER_JOINT = "gripper_left_finger_joint"
PLANNING_GROUP = "arm"
TIP_LINK = "tool0"
PLANNING_FRAME = "base_link"


def quaternion_from_rpy(roll: float, pitch: float, yaw: float) -> Quaternion:
    """Convert roll-pitch-yaw (radians) into a quaternion message."""
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    quaternion = Quaternion()
    quaternion.w = cr * cp * cy + sr * sp * sy
    quaternion.x = sr * cp * cy - cr * sp * sy
    quaternion.y = cr * sp * cy + sr * cp * sy
    quaternion.z = cr * cp * sy - sr * sp * cy
    return quaternion


def pose_from_arguments(args) -> Pose:
    pose = Pose()
    pose.position.x = args.x
    pose.position.y = args.y
    pose.position.z = args.z
    pose.orientation = quaternion_from_rpy(*args.rpy)
    return pose


def interpolate(start: Pose, goal: Pose, ratio: float) -> Pose:
    """Linear interpolation of a pose, with a normalised quaternion blend for the rotation."""
    pose = Pose()
    pose.position.x = start.position.x + (goal.position.x - start.position.x) * ratio
    pose.position.y = start.position.y + (goal.position.y - start.position.y) * ratio
    pose.position.z = start.position.z + (goal.position.z - start.position.z) * ratio

    start_q = [start.orientation.x, start.orientation.y, start.orientation.z, start.orientation.w]
    goal_q = [goal.orientation.x, goal.orientation.y, goal.orientation.z, goal.orientation.w]
    dot = sum(a * b for a, b in zip(start_q, goal_q))
    if dot < 0.0:
        goal_q = [-value for value in goal_q]
    blended = [a + (b - a) * ratio for a, b in zip(start_q, goal_q)]
    norm = math.sqrt(sum(value * value for value in blended)) or 1.0
    pose.orientation.x = blended[0] / norm
    pose.orientation.y = blended[1] / norm
    pose.orientation.z = blended[2] / norm
    pose.orientation.w = blended[3] / norm
    return pose


class ArmCommander(Node):
    def __init__(self):
        super().__init__("arm_control_demo")

        self.ik_client = self.create_client(GetPositionIK, "/compute_ik")
        self.fk_client = self.create_client(GetPositionFK, "/compute_fk")
        self.cartesian_client = self.create_client(
            GetCartesianPath, "/compute_cartesian_path"
        )
        self.move_action = ActionClient(self, MoveGroup, "/move_action")
        self.execute_action = ActionClient(self, ExecuteTrajectory, "/execute_trajectory")
        self.gripper_action = ActionClient(
            self,
            FollowJointTrajectory,
            "/gripper_controller/follow_joint_trajectory",
        )

        self.current_joint_state = None
        self.create_subscription(JointState, "/joint_states", self.handle_joint_state, 10)

    def handle_joint_state(self, msg: JointState) -> None:
        self.current_joint_state = msg

    def wait_for_servers(self, timeout: float = 10.0) -> bool:
        checks = [
            ("compute_ik", self.ik_client.wait_for_service(timeout_sec=timeout)),
            ("compute_fk", self.fk_client.wait_for_service(timeout_sec=timeout)),
            ("compute_cartesian_path", self.cartesian_client.wait_for_service(timeout_sec=timeout)),
            ("move_action", self.move_action.wait_for_server(timeout_sec=timeout)),
            ("execute_trajectory", self.execute_action.wait_for_server(timeout_sec=timeout)),
            (
                "gripper_controller",
                self.gripper_action.wait_for_server(timeout_sec=timeout),
            ),
        ]
        ok = True
        for name, available in checks:
            if not available:
                self.get_logger().error(f"{name} is not available")
                ok = False
        return ok

    def wait_for_joint_state(self, timeout: float = 10.0) -> JointState:
        deadline = time.monotonic() + timeout
        while self.current_joint_state is None and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.current_joint_state is None:
            raise RuntimeError("no message received on /joint_states")
        return self.current_joint_state

    def robot_state(self) -> RobotState:
        state = RobotState()
        state.joint_state = self.wait_for_joint_state()
        return state

    # ------------------------------------------------------------------ inverse kinematics
    def compute_ik(self, link_name: str, pose: Pose):
        request = GetPositionIK.Request()
        request.ik_request.group_name = PLANNING_GROUP
        request.ik_request.ik_link_name = link_name
        request.ik_request.robot_state = self.robot_state()
        request.ik_request.avoid_collisions = True

        stamped = PoseStamped()
        stamped.header.frame_id = PLANNING_FRAME
        stamped.pose = pose
        request.ik_request.pose_stamped = stamped
        request.ik_request.timeout = Duration(sec=0, nanosec=200_000_000)

        future = self.ik_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)

        response = future.result()
        if response is None:
            self.get_logger().error("compute_ik returned no response")
            return None
        if response.error_code.val != MoveItErrorCodes.SUCCESS:
            self.get_logger().error(
                f"compute_ik failed with error code {response.error_code.val}"
            )
            return None

        positions = dict(
            zip(response.solution.joint_state.name, response.solution.joint_state.position)
        )
        solution = {name: positions[name] for name in ARM_JOINTS if name in positions}
        self.get_logger().info(
            "IK solution: "
            + ", ".join(f"{name}={value:.3f}" for name, value in solution.items())
        )
        return solution

    # ------------------------------------------------------------------ forward kinematics
    def compute_fk(self, link_name: str):
        request = GetPositionFK.Request()
        request.header.frame_id = PLANNING_FRAME
        request.fk_link_names = [link_name]
        request.robot_state = self.robot_state()

        future = self.fk_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)

        response = future.result()
        if response is None or response.error_code.val != MoveItErrorCodes.SUCCESS:
            self.get_logger().error("compute_fk failed")
            return None
        return response.pose_stamped[0].pose

    # ------------------------------------------------------------------ planning helpers
    def joint_goal_constraints(self, positions) -> Constraints:
        constraints = Constraints()
        for name, value in zip(ARM_JOINTS, positions):
            joint = JointConstraint()
            joint.joint_name = name
            joint.position = value
            joint.tolerance_above = 0.01
            joint.tolerance_below = 0.01
            joint.weight = 1.0
            constraints.joint_constraints.append(joint)
        return constraints

    def pose_goal_constraints(self, pose: Pose) -> Constraints:
        tolerance = 0.01

        position = PositionConstraint()
        position.header.frame_id = PLANNING_FRAME
        position.link_name = TIP_LINK
        position.target_point_offset.x = 0.0
        position.target_point_offset.y = 0.0
        position.target_point_offset.z = 0.0
        position.weight = 1.0

        sphere = SolidPrimitive()
        sphere.type = SolidPrimitive.SPHERE
        sphere.dimensions = [tolerance]
        position.constraint_region.primitives.append(sphere)
        position.constraint_region.primitive_poses.append(pose)

        orientation = OrientationConstraint()
        orientation.header.frame_id = PLANNING_FRAME
        orientation.link_name = TIP_LINK
        orientation.orientation = pose.orientation
        orientation.absolute_x_axis_tolerance = 0.1
        orientation.absolute_y_axis_tolerance = 0.1
        orientation.absolute_z_axis_tolerance = 0.1
        orientation.weight = 1.0

        constraints = Constraints()
        constraints.position_constraints.append(position)
        constraints.orientation_constraints.append(orientation)
        return constraints

    def plan_and_execute(self, constraints: Constraints, plan_only: bool = False) -> bool:
        goal = MoveGroup.Goal()
        goal.request.group_name = PLANNING_GROUP
        goal.request.num_planning_attempts = 5
        goal.request.allowed_planning_time = 5.0
        goal.request.max_velocity_scaling_factor = 0.3
        goal.request.max_acceleration_scaling_factor = 0.3
        goal.request.planner_id = "RRTConnectkConfigDefault"
        goal.request.start_state = self.robot_state()
        goal.request.goal_constraints.append(constraints)

        options = PlanningOptions()
        options.plan_only = plan_only
        options.look_around = False
        options.replan = False
        goal.planning_options = options

        future = self.move_action.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        goal_handle = future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("move_action goal was rejected")
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=60.0)
        wrapped = result_future.result()
        if wrapped is None:
            self.get_logger().error("move_action returned no result")
            return False

        error_code = wrapped.result.error_code.val
        if error_code != MoveItErrorCodes.SUCCESS:
            self.get_logger().error(f"move_action failed with error code {error_code}")
            return False

        self.get_logger().info(
            f"move_action finished, planning took {wrapped.result.planning_time:.2f} s"
        )
        return True

    # ------------------------------------------------------------------ cartesian paths
    def plan_cartesian(self, waypoints, max_step: float = 0.01):
        request = GetCartesianPath.Request()
        request.header.frame_id = PLANNING_FRAME
        request.group_name = PLANNING_GROUP
        request.link_name = TIP_LINK
        request.start_state = self.robot_state()
        request.waypoints = waypoints
        request.max_step = max_step
        request.jump_threshold = 0.0
        request.avoid_collisions = True

        future = self.cartesian_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)

        response = future.result()
        if response is None:
            self.get_logger().error("compute_cartesian_path returned no response")
            return None
        if response.error_code.val != MoveItErrorCodes.SUCCESS:
            self.get_logger().error(
                f"compute_cartesian_path failed with error code {response.error_code.val}"
            )
            return None

        self.get_logger().info(f"cartesian path covers {response.fraction * 100.0:.1f} % of the request")
        if response.fraction < 0.99:
            self.get_logger().warn("the path was truncated, some waypoints are unreachable")
        return response.solution

    def execute_trajectory(self, trajectory) -> bool:
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = trajectory

        future = self.execute_action.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        goal_handle = future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("execute_trajectory goal was rejected")
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=60.0)
        wrapped = result_future.result()
        if wrapped is None:
            self.get_logger().error("execute_trajectory returned no result")
            return False
        if wrapped.result.error_code.val != MoveItErrorCodes.SUCCESS:
            self.get_logger().error(
                f"execute_trajectory failed with error code {wrapped.result.error_code.val}"
            )
            return False
        return True

    # ------------------------------------------------------------------ gripper
    def set_gripper(self, width: float) -> bool:
        trajectory = JointTrajectory()
        trajectory.joint_names = [GRIPPER_JOINT]

        point = JointTrajectoryPoint()
        point.positions = [width]
        point.time_from_start = Duration(sec=1, nanosec=0)
        trajectory.points.append(point)

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = trajectory

        future = self.gripper_action.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        goal_handle = future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("gripper goal was rejected")
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=10.0)
        wrapped = result_future.result()
        if wrapped is None:
            self.get_logger().error("gripper goal returned no result")
            return False
        self.get_logger().info(f"gripper moved to {width:.3f} m")
        return True


def run_demo(commander: ArmCommander) -> int:
    """A short pick-like sequence that exercises every interface of this script."""
    gripper_open_width = 0.035

    commander.get_logger().info("step 1: open the gripper")
    if not commander.set_gripper(gripper_open_width):
        return 1

    commander.get_logger().info("step 2: move to the ready joint configuration")
    if not commander.plan_and_execute(commander.joint_goal_constraints([0.0, 1.2, -1.0, 0.0, 0.8, 0.0])):
        return 1

    commander.get_logger().info("step 3: solve IK for a pose in front of the base")
    above_table = Pose()
    above_table.position.x = 0.55
    above_table.position.y = 0.0
    above_table.position.z = 0.80
    above_table.orientation = quaternion_from_rpy(math.pi, 0.0, 0.0)
    solution = commander.compute_ik(TIP_LINK, above_table)
    if solution is None:
        return 1

    commander.get_logger().info("step 4: plan and execute to the IK solution")
    joint_values = [solution[name] for name in ARM_JOINTS]
    if not commander.plan_and_execute(commander.joint_goal_constraints(joint_values)):
        return 1

    commander.get_logger().info("step 5: move 10 cm down with a Cartesian path")
    start = above_table
    waypoint = Pose()
    waypoint.position.x = start.position.x
    waypoint.position.y = start.position.y
    waypoint.position.z = start.position.z - 0.10
    waypoint.orientation = start.orientation
    trajectory = commander.plan_cartesian([waypoint])
    if trajectory is None:
        return 1
    if not commander.execute_trajectory(trajectory):
        return 1

    commander.get_logger().info("step 6: close the gripper and lift")
    if not commander.set_gripper(0.0):
        return 1
    lifted = Pose()
    lifted.position.x = waypoint.position.x
    lifted.position.y = waypoint.position.y
    lifted.position.z = waypoint.position.z + 0.15
    lifted.orientation = waypoint.orientation
    trajectory = commander.plan_cartesian([lifted])
    if trajectory is None:
        return 1
    if not commander.execute_trajectory(trajectory):
        return 1

    commander.get_logger().info("demo finished")
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest="command", required=True)

    ik_parser = subparsers.add_parser("ik", help="solve inverse kinematics for a pose")
    ik_parser.add_argument("--x", type=float, required=True)
    ik_parser.add_argument("--y", type=float, required=True)
    ik_parser.add_argument("--z", type=float, required=True)
    ik_parser.add_argument("--rpy", type=float, nargs=3, default=[math.pi, 0.0, 0.0])

    joint_parser = subparsers.add_parser("joint", help="plan and execute a joint target")
    joint_parser.add_argument("--values", type=float, nargs=6, required=True)

    pose_parser = subparsers.add_parser("pose", help="plan and execute a tool pose")
    pose_parser.add_argument("--x", type=float, required=True)
    pose_parser.add_argument("--y", type=float, required=True)
    pose_parser.add_argument("--z", type=float, required=True)
    pose_parser.add_argument("--rpy", type=float, nargs=3, default=[math.pi, 0.0, 0.0])

    cartesian_parser = subparsers.add_parser(
        "cartesian", help="plan a straight line from the current pose"
    )
    cartesian_parser.add_argument("--x", type=float, required=True)
    cartesian_parser.add_argument("--y", type=float, required=True)
    cartesian_parser.add_argument("--z", type=float, required=True)
    cartesian_parser.add_argument("--steps", type=int, default=8)
    cartesian_parser.add_argument("--rpy", type=float, nargs=3, default=[math.pi, 0.0, 0.0])

    gripper_parser = subparsers.add_parser("gripper", help="open or close the gripper")
    gripper_parser.add_argument("--width", type=float, required=True)

    subparsers.add_parser("demo", help="run the full demonstration sequence")

    args, ros_args = parser.parse_known_args(argv)

    rclpy.init(args=ros_args)
    commander = ArmCommander()
    exit_code = 1
    try:
        if not commander.wait_for_servers():
            return 1

        if args.command == "ik":
            solution = commander.compute_ik(TIP_LINK, pose_from_arguments(args))
            exit_code = 0 if solution else 1
        elif args.command == "joint":
            exit_code = 0 if commander.plan_and_execute(commander.joint_goal_constraints(args.values)) else 1
        elif args.command == "pose":
            exit_code = 0 if commander.plan_and_execute(commander.pose_goal_constraints(pose_from_arguments(args))) else 1
        elif args.command == "cartesian":
            target = pose_from_arguments(args)
            current = commander.compute_fk(TIP_LINK)
            if current is None:
                exit_code = 1
            else:
                waypoints = [
                    interpolate(current, target, step / args.steps)
                    for step in range(1, args.steps + 1)
                ]
                trajectory = commander.plan_cartesian(waypoints)
                exit_code = 0 if trajectory and commander.execute_trajectory(trajectory) else 1
        elif args.command == "gripper":
            exit_code = 0 if commander.set_gripper(args.width) else 1
        elif args.command == "demo":
            exit_code = run_demo(commander)
    except RuntimeError as error:
        commander.get_logger().error(str(error))
        exit_code = 1
    finally:
        commander.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    return exit_code


if __name__ == "__main__":
    sys.exit(main())
