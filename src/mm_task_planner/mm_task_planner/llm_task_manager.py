"""Natural language task manager for the mobile manipulator.

The manager turns a sentence into a validated robot plan with OpenAI Structured Outputs, then
executes the plan on top of Nav2, MoveIt 2 and the pick and place services.

Two entry points are supported:

* the command line, which is the quickest way to try an instruction;
* the /task_manager/instruction topic, which is what the web dashboard publishes to.

Structured Outputs are used instead of asking the model for JSON in a prompt: the Pydantic
schema below is sent as the response format, so the model follows it, and the SDK validates the
answer before the plan ever reaches the robot. Every location and every action is checked again
in this file, because a schema can describe the shape of a plan but not what is safe to run.
"""

import argparse
import math
import os
import sys
import threading
import time
from typing import List, Literal, Optional

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from pydantic import BaseModel, Field
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

ACTION_TYPES = Literal[
    "navigate",
    "pick",
    "place",
    "open_gripper",
    "close_gripper",
    "home",
    "wait",
]


class RobotStep(BaseModel):
    """One executable step of a robot plan."""

    action: ACTION_TYPES = Field(description="Kind of motion or manipulation to perform.")
    location: Optional[str] = Field(
        default=None,
        description="Named location for navigate steps, for example pickup_standoff.",
    )
    seconds: Optional[float] = Field(
        default=None, description="Duration for wait steps, in seconds."
    )
    reason: str = Field(description="Why this step is needed, in one short sentence.")


class RobotPlan(BaseModel):
    """A complete plan that answers one instruction."""

    summary: str = Field(description="One sentence that describes the whole plan.")
    steps: List[RobotStep] = Field(description="Ordered list of steps, at most six.")
    needs_clarification: bool = Field(
        description="True when the instruction is ambiguous and no safe plan can be built."
    )
    clarification_question: Optional[str] = Field(
        default=None,
        description="Question for the operator when needs_clarification is true.",
    )


SYSTEM_PROMPT = """You plan motions for a wheeled mobile manipulator in a warehouse.

The robot has a differential base driven through Nav2 and a six-axis arm with a parallel gripper
driven through MoveIt 2.

Available actions:
- navigate: drive to a named location. Requires the location field.
- pick: grasp the nearest box on the pickup table. The robot first has to be at pickup_standoff.
- place: put the carried box on the drop table. The robot first has to be at drop_standoff.
- open_gripper, close_gripper: open or close the fingers.
- home: return the base to home and tuck the arm.
- wait: pause for the given number of seconds.

Rules:
- Use only the locations that are listed in the request.
- Always navigate before pick or place, and never plan more than six steps.
- If the instruction cannot be turned into a safe sequence, set needs_clarification to true and
  ask one short question instead of guessing.
- Keep reasons short and concrete."""


def plan_instruction(instruction: str, locations, model: str) -> RobotPlan:
    """Ask the language model for a plan that follows the RobotPlan schema."""
    from openai import OpenAI

    client = OpenAI()
    location_text = ", ".join(sorted(locations))
    prompt = (
        f"Instruction: {instruction}\n"
        f"Known locations: {location_text}\n"
        "Return the plan for this instruction."
    )

    response = client.responses.parse(
        model=model,
        instructions=SYSTEM_PROMPT,
        input=prompt,
        text_format=RobotPlan,
    )
    plan = response.output_parsed
    if plan is None:
        raise RuntimeError("the model did not return a parsable plan")
    return plan


def insert_required_navigation(plan: RobotPlan) -> RobotPlan:
    """Insert the stand-off navigation that pick and place need if the plan left it out."""
    steps = []
    current_location = None
    for step in plan.steps:
        if step.action in ("pick", "place"):
            required = "pickup_standoff" if step.action == "pick" else "drop_standoff"
            if current_location != required:
                steps.append(
                    RobotStep(
                        action="navigate",
                        location=required,
                        reason=f"{step.action} needs the robot at {required}",
                    )
                )
                current_location = required
        if step.action == "navigate":
            current_location = step.location
        steps.append(step)
    plan.steps = steps
    return plan


class TaskManager(Node):
    def __init__(self, locations):
        super().__init__("llm_task_manager")
        self.locations = locations
        self.callback_group = ReentrantCallbackGroup()

        self.nav_client = ActionClient(
            self, NavigateToPose, "/navigate_to_pose", callback_group=self.callback_group
        )
        self.pick_client = self.create_client(
            Trigger, "/pick_place/pick", callback_group=self.callback_group
        )
        self.place_client = self.create_client(
            Trigger, "/pick_place/place", callback_group=self.callback_group
        )
        self.open_gripper_client = self.create_client(
            Trigger, "/pick_place/open_gripper", callback_group=self.callback_group
        )
        self.close_gripper_client = self.create_client(
            Trigger, "/pick_place/close_gripper", callback_group=self.callback_group
        )

        self.status_publisher = self.create_publisher(String, "/task_manager/status", 10)
        self.create_subscription(
            String,
            "/task_manager/instruction",
            self.handle_instruction,
            callback_group=self.callback_group,
        )

        self.busy = threading.Lock()

    # ------------------------------------------------------------------ plumbing
    def publish_status(self, text: str) -> None:
        self.status_publisher.publish(String(data=text))
        self.get_logger().info(text)

    def spin_until(self, future, timeout_sec: float):
        event = threading.Event()
        future.add_done_callback(lambda _: event.set())
        if not event.wait(timeout_sec):
            return None
        return future.result()

    def wait_for_interfaces(self, timeout_sec: float = 30.0) -> bool:
        available = [
            self.nav_client.wait_for_server(timeout_sec=timeout_sec),
            self.pick_client.wait_for_service(timeout_sec=timeout_sec),
            self.place_client.wait_for_service(timeout_sec=timeout_sec),
            self.open_gripper_client.wait_for_service(timeout_sec=timeout_sec),
            self.close_gripper_client.wait_for_service(timeout_sec=timeout_sec),
        ]
        return all(available)

    # ------------------------------------------------------------------ steps
    def navigate(self, location_name: str) -> bool:
        location = self.locations.get(location_name)
        if location is None:
            self.get_logger().error(f"unknown location '{location_name}'")
            return False

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(location["x"])
        goal.pose.pose.position.y = float(location["y"])
        yaw = float(location["yaw"])
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        send_future = self.nav_client.send_goal_async(goal)
        if self.spin_until(send_future, 10.0) is None:
            return False
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("navigation goal was rejected")
            return False

        wrapped = self.spin_until(goal_handle.get_result_async(), 180.0)
        if wrapped is None:
            self.get_logger().error("navigation did not finish in time")
            goal_handle.cancel_goal_async()
            return False
        return wrapped.status == GoalStatus.STATUS_SUCCEEDED

    def call_trigger(self, client, name: str) -> bool:
        future = client.call_async(Trigger.Request())
        response = self.spin_until(future, 300.0)
        if response is None:
            self.get_logger().error(f"{name} did not answer in time")
            return False
        if not response.success:
            self.get_logger().error(f"{name} failed: {response.message}")
        return response.success

    def execute_step(self, step: RobotStep) -> bool:
        if step.action == "navigate":
            return self.navigate(step.location or "")
        if step.action == "pick":
            return self.call_trigger(self.pick_client, "pick")
        if step.action == "place":
            return self.call_trigger(self.place_client, "place")
        if step.action == "open_gripper":
            return self.call_trigger(self.open_gripper_client, "open_gripper")
        if step.action == "close_gripper":
            return self.call_trigger(self.close_gripper_client, "close_gripper")
        if step.action == "home":
            return self.navigate("home")
        if step.action == "wait":
            duration = step.seconds if step.seconds is not None else 1.0
            time.sleep(min(duration, 10.0))
            return True
        self.get_logger().error(f"unsupported action '{step.action}'")
        return False

    def add_required_navigation(self, plan: RobotPlan) -> RobotPlan:
        return insert_required_navigation(plan)

    def validate(self, plan: RobotPlan) -> Optional[str]:
        """Reject plans that name unknown locations or ask for too many steps."""
        if plan.needs_clarification:
            return plan.clarification_question or "the instruction needs a clarification"
        if not plan.steps:
            return "the plan is empty"
        if len(plan.steps) > 6:
            return "the plan has more than six steps"
        for step in plan.steps:
            if step.action == "navigate" and step.location not in self.locations:
                return f"unknown location '{step.location}'"
        return None

    # ------------------------------------------------------------------ execution
    def execute_plan(self, plan: RobotPlan, retries: int = 1) -> bool:
        self.publish_status(f"plan: {plan.summary}")
        for index, step in enumerate(plan.steps, start=1):
            description = f"step {index}/{len(plan.steps)}: {step.action}"
            if step.location:
                description += f" {step.location}"
            self.publish_status(description)

            for attempt in range(retries + 1):
                if self.execute_step(step):
                    break
                if attempt < retries:
                    self.publish_status(f"{description} failed, retrying")
                else:
                    self.publish_status(f"{description} failed")
                    return False
        self.publish_status("task finished")
        return True

    def handle_instruction(self, msg: String) -> None:
        instruction = msg.data.strip()
        if not instruction:
            return
        if not self.busy.acquire(blocking=False):
            self.publish_status("another task is already running")
            return

        try:
            model = os.environ.get("OPENAI_MODEL", "gpt-4.1-mini")
            self.publish_status(f"planning: {instruction}")
            plan = plan_instruction(instruction, self.locations, model)
            plan = self.add_required_navigation(plan)
            problem = self.validate(plan)
            if problem:
                self.publish_status(f"plan rejected: {problem}")
                return
            self.execute_plan(plan)
        except Exception as error:
            self.publish_status(f"task manager error: {type(error).__name__}: {error}")
        finally:
            self.busy.release()


def load_locations(path: Optional[str] = None) -> dict:
    import yaml

    if path is None:
        try:
            from ament_index_python.packages import get_package_share_directory

            path = os.path.join(
                get_package_share_directory("mm_task_planner"), "config", "locations.yaml"
            )
        except Exception:
            path = os.path.join(
                os.path.dirname(os.path.dirname(__file__)), "config", "locations.yaml"
            )
    with open(path, "r", encoding="utf-8") as handle:
        return yaml.safe_load(handle)["locations"]


def print_plan(plan: RobotPlan) -> None:
    print(f"summary: {plan.summary}")
    for index, step in enumerate(plan.steps, start=1):
        location = f" {step.location}" if step.location else ""
        print(f"  {index}. {step.action}{location} - {step.reason}")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("instruction", nargs="?", help="Instruction in natural language")
    parser.add_argument("--locations", default=None, help="Path of locations.yaml")
    parser.add_argument("--model", default=os.environ.get("OPENAI_MODEL", "gpt-4.1-mini"))
    parser.add_argument("--dry-run", action="store_true", help="Only print the plan")
    parser.add_argument("--yes", action="store_true", help="Run the plan without confirmation")
    parser.add_argument(
        "--listen",
        action="store_true",
        help="Run as a node and wait for instructions on /task_manager/instruction",
    )
    args, ros_args = parser.parse_known_args(argv)

    locations = load_locations(args.locations)

    if args.instruction and not args.listen:
        if not os.environ.get("OPENAI_API_KEY"):
            print("OPENAI_API_KEY is not set", file=sys.stderr)
            return 1
        plan = plan_instruction(args.instruction, locations, args.model)
        if not plan.needs_clarification:
            plan = insert_required_navigation(plan)
        print_plan(plan)
        if plan.needs_clarification:
            print(f"clarification needed: {plan.clarification_question}")
            return 1
        if args.dry_run:
            return 0

        if not args.yes:
            answer = input("run this plan? [y/N] ").strip().lower()
            if answer not in ("y", "yes"):
                print("cancelled")
                return 1

        rclpy.init(args=ros_args)
        node = TaskManager(locations)
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()
        try:
            if not node.wait_for_interfaces():
                print("navigation or pick and place services are not available", file=sys.stderr)
                return 1
            ok = node.execute_plan(plan)
        finally:
            executor.shutdown()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        return 0 if ok else 1

    rclpy.init(args=ros_args)
    node = TaskManager(locations)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        node.publish_status("task manager listening")
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
