"""Pick and place behaviour for the mobile manipulator.

The node ties three subsystems together:

* Nav2 moves the base to a named stand-off pose in front of a table.
* The detector finds a box, either from an ArUco marker seen by the RGB-D camera or from the
  ground truth that the MuJoCo free joint plugin publishes.
* MoveIt 2 plans the arm motion, and the gripper controller opens and closes the fingers.

Two services trigger the behaviour, and the same information is published on a status topic so
that the web dashboard can show what the robot is doing.
"""

import math
import os
import threading

import cv2
import numpy as np
import rclpy
import yaml
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PointStamped, Pose, Quaternion, SolidPrimitive
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (
    Constraints,
    JointConstraint,
    MoveItErrorCodes,
    OrientationConstraint,
    PlanningOptions,
    PositionConstraint,
)
from moveit_msgs.srv import GetCartesianPath
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration as RosDuration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

try:  # the message package comes with ros-jazzy-mujoco-ros2-control
    from mujoco_ros2_control_msgs.msg import FreeJointStateArray

    HAVE_FREE_JOINT_STATES = True
except ImportError:  # pragma: no cover - depends on the installed ROS packages
    FreeJointStateArray = None
    HAVE_FREE_JOINT_STATES = False


ARM_JOINTS = [f"arm_joint_{index}" for index in range(1, 7)]
GRIPPER_JOINT = "gripper_left_finger_joint"
PLANNING_GROUP = "arm"
TIP_LINK = "tool0"
PLANNING_FRAME = "base_link"


def downwards_orientation() -> Quaternion:
    """Gripper looking straight down: tool z becomes world -z."""
    quaternion = Quaternion()
    quaternion.x = 1.0
    quaternion.w = 0.0
    return quaternion


class PickPlaceNode(Node):
    def __init__(self):
        super().__init__("pick_place_node")

        self.declare_parameter("locations_file", default_locations_file())
        self.declare_parameter("detector", "ground_truth")  # ground_truth or aruco
        self.declare_parameter("aruco_dictionary", "DICT_4X4_50")
        self.declare_parameter("aruco_marker_size", 0.08)
        self.declare_parameter("gripper_open_width", 0.035)
        self.declare_parameter("gripper_closed_width", 0.0)
        self.declare_parameter("velocity_scaling", 0.3)

        self.callback_group = ReentrantCallbackGroup()

        locations_file = resolve_locations_file(self.get_parameter("locations_file").value)
        with open(locations_file, "r", encoding="utf-8") as handle:
            data = yaml.safe_load(handle)
        self.locations = data["locations"]
        self.grasp = data["grasp"]

        self.detector_kind = self.get_parameter("detector").value
        self.gripper_open_width = self.get_parameter("gripper_open_width").value
        self.gripper_closed_width = self.get_parameter("gripper_closed_width").value
        self.velocity_scaling = self.get_parameter("velocity_scaling").value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_listener  # keep the listener alive

        self.move_action = ActionClient(
            self, MoveGroup, "/move_action", callback_group=self.callback_group
        )
        self.execute_action = ActionClient(
            self, ExecuteTrajectory, "/execute_trajectory", callback_group=self.callback_group
        )
        self.cartesian_client = self.create_client(
            GetCartesianPath, "/compute_cartesian_path", callback_group=self.callback_group
        )
        self.gripper_action = ActionClient(
            self,
            FollowJointTrajectory,
            "/gripper_controller/follow_joint_trajectory",
            callback_group=self.callback_group,
        )
        self.nav_client = ActionClient(
            self, NavigateToPose, "/navigate_to_pose", callback_group=self.callback_group
        )

        self.joint_state = None
        self.odometry = None
        self.color_image = None
        self.depth_image = None
        self.camera_info = None
        self.free_joint_states = None

        self.create_subscription(JointState, "/joint_states", self.handle_joint_state, 10)
        self.create_subscription(Odometry, "/odom", self.handle_odometry, 10)
        self.create_subscription(Image, "/camera/color/image_raw", self.handle_color, 5)
        self.create_subscription(Image, "/camera/depth/image_raw", self.handle_depth, 5)
        self.create_subscription(CameraInfo, "/camera/color/camera_info", self.handle_camera_info, 5)
        if HAVE_FREE_JOINT_STATES:
            self.create_subscription(
                FreeJointStateArray, "/free_joint_states", self.handle_free_joint_states, 10
            )

        self.create_service(Trigger, "/pick_place/pick", self.handle_pick, callback_group=self.callback_group)
        self.create_service(Trigger, "/pick_place/place", self.handle_place, callback_group=self.callback_group)
        self.create_service(
            Trigger, "/pick_place/open_gripper", self.handle_open_gripper, callback_group=self.callback_group
        )
        self.create_service(
            Trigger, "/pick_place/close_gripper", self.handle_close_gripper, callback_group=self.callback_group
        )

        self.status_publisher = self.create_publisher(String, "/task_manager/status", 10)
        self.status = "idle"
        self.busy = threading.Lock()

        self.get_logger().info(f"pick_place_node ready with detector '{self.detector_kind}'")

    # ------------------------------------------------------------------ subscriptions
    def handle_joint_state(self, msg: JointState) -> None:
        self.joint_state = msg

    def handle_odometry(self, msg: Odometry) -> None:
        self.odometry = msg

    def handle_color(self, msg: Image) -> None:
        self.color_image = msg

    def handle_depth(self, msg: Image) -> None:
        self.depth_image = msg

    def handle_camera_info(self, msg: CameraInfo) -> None:
        self.camera_info = msg

    def handle_free_joint_states(self, msg) -> None:
        self.free_joint_states = msg

    # ------------------------------------------------------------------ helpers
    def publish_status(self, text: str) -> None:
        self.status = text
        self.status_publisher.publish(String(data=text))
        self.get_logger().info(text)

    def spin_until(self, future, timeout_sec: float = 30.0):
        """Wait for a future while the executor keeps servicing callbacks."""
        event = threading.Event()
        future.add_done_callback(lambda _: event.set())
        if not event.wait(timeout_sec):
            return None
        return future.result()

    def robot_state(self):
        from moveit_msgs.msg import RobotState

        state = RobotState()
        if self.joint_state is not None:
            state.joint_state = self.joint_state
        return state

    def wait_for_interfaces(self, timeout_sec: float = 30.0) -> bool:
        checks = {
            "/move_action": self.move_action.wait_for_server(
                timeout_sec=timeout_sec
            ),
            "/execute_trajectory": self.execute_action.wait_for_server(
                timeout_sec=timeout_sec
            ),
            "/compute_cartesian_path": self.cartesian_client.wait_for_service(
                timeout_sec=timeout_sec
            ),
            "gripper_controller": self.gripper_action.wait_for_server(
                timeout_sec=timeout_sec
            ),
            "/navigate_to_pose": self.nav_client.wait_for_server(
                timeout_sec=timeout_sec
            ),
        }
        for name, available in checks.items():
            if not available:
                self.get_logger().error(f"{name} is not available")
        return all(checks.values())

    # ------------------------------------------------------------------ navigation
    def navigate_to(self, location_name: str) -> bool:
        if location_name not in self.locations:
            self.get_logger().error(f"unknown location '{location_name}'")
            return False

        location = self.locations[location_name]
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(location["x"])
        goal.pose.pose.position.y = float(location["y"])
        goal.pose.pose.position.z = 0.0
        yaw = float(location["yaw"])
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        self.publish_status(f"navigating to {location_name}")
        send_future = self.nav_client.send_goal_async(goal)
        if self.spin_until(send_future, 10.0) is None:
            self.get_logger().error("navigation goal was not accepted in time")
            return False
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("navigation goal was rejected")
            return False

        result_future = goal_handle.get_result_async()
        wrapped = self.spin_until(result_future, 180.0)
        if wrapped is None:
            self.get_logger().error("navigation did not finish in time")
            goal_handle.cancel_goal_async()
            return False
        if wrapped.status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().error(f"navigation finished with status {wrapped.status}")
            return False

        self.publish_status(f"arrived at {location_name}")
        return True

    # ------------------------------------------------------------------ detection
    def detect_box(self) -> Pose:
        if self.detector_kind == "aruco":
            return self.detect_box_with_aruco()
        return self.detect_box_from_free_joints()

    def detect_box_from_free_joints(self) -> Pose:
        if not HAVE_FREE_JOINT_STATES:
            raise RuntimeError(
                "mujoco_ros2_control_msgs is not available, use detector:=aruco instead"
            )
        deadline = self.get_clock().now() + RosDuration(seconds=5.0)
        while self.free_joint_states is None:
            if self.get_clock().now() > deadline:
                raise RuntimeError("no message on /free_joint_states")
            threading.Event().wait(0.1)

        transform = self.tf_buffer.lookup_transform(
            PLANNING_FRAME,
            "odom",
            Time(),
            timeout=RosDuration(seconds=2.0),
        )

        best = None
        for entry in self.free_joint_states.free_joints:
            point = PointStamped()
            point.header = entry.pose.header
            if not point.header.frame_id:
                # the plugin publishes in the MuJoCo world frame, which the odometry bridge
                # also reports as odom
                point.header.frame_id = "odom"
            point.point = entry.pose.pose.position
            in_base = do_transform_point(point, transform)
            distance = math.hypot(in_base.point.x, in_base.point.y)
            if best is None or distance < best[0]:
                best = (distance, in_base.point)

        if best is None:
            raise RuntimeError("no free joint bodies were published")

        pose = Pose()
        pose.position = best[1]
        pose.orientation = downwards_orientation()
        self.get_logger().info(
            f"closest box at x={pose.position.x:.3f} y={pose.position.y:.3f} "
            f"z={pose.position.z:.3f} in {PLANNING_FRAME}"
        )
        return pose

    def detect_box_with_aruco(self) -> Pose:
        if self.color_image is None or self.depth_image is None or self.camera_info is None:
            raise RuntimeError("camera messages are not arriving yet")

        image = self.bridge_image(self.color_image)
        depth = self.bridge_depth(self.depth_image)
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

        dictionary_name = self.get_parameter("aruco_dictionary").value
        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary_name))
        if hasattr(cv2.aruco, "ArucoDetector"):
            detector = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())
            corners, ids, _ = detector.detectMarkers(gray)
        else:  # older OpenCV
            corners, ids, _ = cv2.aruco.detectMarkers(gray, dictionary)

        if ids is None or len(ids) == 0:
            raise RuntimeError("no ArUco marker was detected")

        marker_corners = corners[0].reshape((4, 2))
        center_u = float(np.mean(marker_corners[:, 0]))
        center_v = float(np.mean(marker_corners[:, 1]))
        marker_depth = self.median_depth(depth, marker_corners)
        if marker_depth is None:
            raise RuntimeError("no valid depth reading at the marker")

        info = self.camera_info
        fx, fy = info.k[0], info.k[4]
        cx, cy = info.k[2], info.k[5]

        point_camera = PointStamped()
        point_camera.header = self.color_image.header
        point_camera.point.x = (center_u - cx) * marker_depth / fx
        point_camera.point.y = (center_v - cy) * marker_depth / fy
        point_camera.point.z = marker_depth

        target_frame = self.color_image.header.frame_id or "camera_color_optical_frame"
        transform = self.tf_buffer.lookup_transform(
            PLANNING_FRAME,
            target_frame,
            Time(),
            timeout=RosDuration(seconds=2.0),
        )
        point_base = do_transform_point(point_camera, transform)

        pose = Pose()
        pose.position = point_base.point
        pose.orientation = downwards_orientation()
        self.get_logger().info(
            f"marker {int(ids[0][0])} at x={pose.position.x:.3f} "
            f"y={pose.position.y:.3f} z={pose.position.z:.3f} in {PLANNING_FRAME}"
        )
        return pose

    def bridge_image(self, msg: Image):
        """Convert a color image message into a BGR array."""
        if msg.encoding in ("rgb8", "bgr8"):
            image = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
            if msg.encoding == "rgb8":
                image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
            return image
        if msg.encoding == "mono8":
            gray = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width)
            return cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        raise RuntimeError(f"unsupported color encoding '{msg.encoding}'")

    def bridge_depth(self, msg: Image):
        """Convert a depth image message into a float array in metres."""
        if msg.encoding in ("32FC1", "64FC1"):
            dtype = np.float32 if msg.encoding == "32FC1" else np.float64
            return np.frombuffer(msg.data, dtype=dtype).reshape(msg.height, msg.width).astype(np.float32)
        if msg.encoding == "16UC1":
            raw = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.width)
            return raw.astype(np.float32) / 1000.0
        raise RuntimeError(f"unsupported depth encoding '{msg.encoding}'")

    def median_depth(self, depth, corners):
        mask = np.zeros(depth.shape, dtype=np.uint8)
        cv2.fillConvexPoly(mask, corners.astype(np.int32), 255)
        values = depth[mask > 0].astype(np.float32)
        if values.size == 0:
            return None
        values = values[values > 0.0]
        if values.size == 0:
            return None
        return float(np.median(values))

    # ------------------------------------------------------------------ arm and gripper
    def move_arm(self, constraints: Constraints) -> bool:
        goal = MoveGroup.Goal()
        goal.request.group_name = PLANNING_GROUP
        goal.request.num_planning_attempts = 5
        goal.request.allowed_planning_time = 5.0
        goal.request.max_velocity_scaling_factor = self.velocity_scaling
        goal.request.max_acceleration_scaling_factor = self.velocity_scaling
        goal.request.planner_id = "RRTConnectkConfigDefault"
        goal.request.start_state = self.robot_state()
        goal.request.goal_constraints.append(constraints)

        options = PlanningOptions()
        options.plan_only = False
        options.look_around = False
        options.replan = False
        goal.planning_options = options

        send_future = self.move_action.send_goal_async(goal)
        if self.spin_until(send_future, 10.0) is None:
            return False
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("arm goal was rejected")
            return False

        wrapped = self.spin_until(goal_handle.get_result_async(), 60.0)
        if wrapped is None:
            self.get_logger().error("arm motion did not finish in time")
            return False
        if wrapped.result.error_code.val != MoveItErrorCodes.SUCCESS:
            self.get_logger().error(
                f"arm motion failed with error code {wrapped.result.error_code.val}"
            )
            return False
        return True

    def move_arm_to_pose(self, pose: Pose) -> bool:
        position = PositionConstraint()
        position.header.frame_id = PLANNING_FRAME
        position.link_name = TIP_LINK
        position.weight = 1.0
        sphere = SolidPrimitive()
        sphere.type = SolidPrimitive.SPHERE
        sphere.dimensions = [0.01]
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
        return self.move_arm(constraints)

    def move_arm_to_joints(self, positions) -> bool:
        constraints = Constraints()
        for name, value in zip(ARM_JOINTS, positions):
            joint = JointConstraint()
            joint.joint_name = name
            joint.position = float(value)
            joint.tolerance_above = 0.01
            joint.tolerance_below = 0.01
            joint.weight = 1.0
            constraints.joint_constraints.append(joint)
        return self.move_arm(constraints)

    def move_linear(self, goal_pose: Pose) -> bool:
        request = GetCartesianPath.Request()
        request.header.frame_id = PLANNING_FRAME
        request.group_name = PLANNING_GROUP
        request.link_name = TIP_LINK
        request.start_state = self.robot_state()
        request.waypoints = [goal_pose]
        request.max_step = 0.005
        request.jump_threshold = 0.0
        request.avoid_collisions = True

        future = self.cartesian_client.call_async(request)
        response = self.spin_until(future, 20.0)
        if response is None:
            self.get_logger().error("compute_cartesian_path did not answer")
            return False
        if response.error_code.val != MoveItErrorCodes.SUCCESS or response.fraction < 0.9:
            self.get_logger().error(
                f"cartesian path failed: error {response.error_code.val}, "
                f"fraction {response.fraction:.2f}"
            )
            return False

        goal = ExecuteTrajectory.Goal()
        goal.trajectory = response.solution
        send_future = self.execute_action.send_goal_async(goal)
        if self.spin_until(send_future, 10.0) is None:
            return False
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("trajectory execution was rejected")
            return False
        wrapped = self.spin_until(goal_handle.get_result_async(), 60.0)
        if wrapped is None:
            self.get_logger().error("trajectory execution did not finish in time")
            return False
        return wrapped.result.error_code.val == MoveItErrorCodes.SUCCESS

    def set_gripper(self, width: float) -> bool:
        trajectory = JointTrajectory()
        trajectory.joint_names = [GRIPPER_JOINT]
        point = JointTrajectoryPoint()
        point.positions = [float(width)]
        point.time_from_start = Duration(sec=1, nanosec=0)
        trajectory.points.append(point)

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = trajectory

        send_future = self.gripper_action.send_goal_async(goal)
        if self.spin_until(send_future, 10.0) is None:
            return False
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("gripper goal was rejected")
            return False
        wrapped = self.spin_until(goal_handle.get_result_async(), 10.0)
        if wrapped is None:
            self.get_logger().error("gripper did not finish in time")
            return False
        return True

    # ------------------------------------------------------------------ behaviour
    def pick(self) -> str:
        if not self.wait_for_interfaces():
            return "interfaces are not available"

        if not self.navigate_to("pickup_standoff"):
            return "navigation to the pickup table failed"

        self.publish_status("detecting a box")
        try:
            box = self.detect_box()
        except RuntimeError as error:
            return f"detection failed: {error}"

        if abs(box.position.y) > self.grasp["max_xy_offset"]:
            return (
                "the box is too far to the side of the base, adjust the stand-off pose"
            )

        above = Pose()
        above.position.x = box.position.x
        above.position.y = box.position.y
        above.position.z = self.grasp["target_z"] + self.grasp["approach_height"]
        above.orientation = downwards_orientation()

        grasp = Pose()
        grasp.position.x = box.position.x
        grasp.position.y = box.position.y
        grasp.position.z = self.grasp["target_z"]
        grasp.orientation = downwards_orientation()

        self.publish_status("opening the gripper")
        if not self.set_gripper(self.gripper_open_width):
            return "the gripper did not open"

        self.publish_status("moving above the box")
        if not self.move_arm_to_pose(above):
            return "the arm could not reach the pre-grasp pose"

        self.publish_status("descending to the box")
        if not self.move_linear(grasp):
            return "the arm could not descend to the box"

        self.publish_status("closing the gripper")
        if not self.set_gripper(self.gripper_closed_width):
            return "the gripper did not close"

        self.publish_status("lifting the box")
        if not self.move_linear(above):
            return "the arm could not lift the box"

        return "pick finished"

    def place(self) -> str:
        if not self.wait_for_interfaces():
            return "interfaces are not available"

        if not self.navigate_to("drop_standoff"):
            return "navigation to the drop table failed"

        target_x = 0.60
        target_y = 0.0
        above = Pose()
        above.position.x = target_x
        above.position.y = target_y
        above.position.z = self.grasp["target_z"] + self.grasp["approach_height"]
        above.orientation = downwards_orientation()

        release = Pose()
        release.position.x = target_x
        release.position.y = target_y
        release.position.z = self.grasp["target_z"] + 0.04
        release.orientation = downwards_orientation()

        self.publish_status("moving above the drop table")
        if not self.move_arm_to_pose(above):
            return "the arm could not reach the drop pose"

        self.publish_status("lowering the box")
        if not self.move_linear(release):
            return "the arm could not lower the box"

        self.publish_status("opening the gripper")
        if not self.set_gripper(self.gripper_open_width):
            return "the gripper did not open"

        self.publish_status("retreating")
        if not self.move_linear(above):
            return "the arm could not retreat"

        return "place finished"

    # ------------------------------------------------------------------ services
    def handle_pick(self, request, response):
        if not self.busy.acquire(blocking=False):
            response.success = False
            response.message = "another task is running"
            return response
        try:
            message = self.pick()
            response.success = message == "pick finished"
            response.message = message
        except Exception as error:  # keep the service alive on unexpected failures
            response.success = False
            response.message = f"pick raised {type(error).__name__}: {error}"
        finally:
            self.publish_status("idle")
            self.busy.release()
        return response

    def handle_place(self, request, response):
        if not self.busy.acquire(blocking=False):
            response.success = False
            response.message = "another task is running"
            return response
        try:
            message = self.place()
            response.success = message == "place finished"
            response.message = message
        except Exception as error:
            response.success = False
            response.message = f"place raised {type(error).__name__}: {error}"
        finally:
            self.publish_status("idle")
            self.busy.release()
        return response


    def handle_open_gripper(self, request, response):
        response.success = self.set_gripper(self.gripper_open_width)
        response.message = "gripper opened" if response.success else "the gripper did not open"
        return response

    def handle_close_gripper(self, request, response):
        response.success = self.set_gripper(self.gripper_closed_width)
        response.message = "gripper closed" if response.success else "the gripper did not close"
        return response


def default_locations_file() -> str:
    """Path of the installed locations.yaml, or the source path during development."""
    try:
        from ament_index_python.packages import get_package_share_directory

        return os.path.join(get_package_share_directory("mm_task_planner"), "config", "locations.yaml")
    except Exception:
        return os.path.join(os.path.dirname(os.path.dirname(__file__)), "config", "locations.yaml")


def resolve_locations_file(path: str) -> str:
    if path and os.path.isfile(path):
        return path
    return default_locations_file()


def main(args=None):
    rclpy.init(args=args)
    node = PickPlaceNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
