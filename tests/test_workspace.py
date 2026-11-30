"""Tests for the part1_ws workspace.

The tests reuse the checks in scripts/verify_workspace.py and add a few targeted assertions for
the parts that are easy to break when the project is edited: joint names shared between URDF and
MCJF, the plugin parameter names, and the plan schema of the language model.

    python3 -m unittest discover -s tests -v
"""

import ast
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

import verify_workspace as verifier  # noqa: E402


class WorkspaceTest(unittest.TestCase):
    def test_static_verification_passes(self):
        problems, _ = verifier.run_checks()
        self.assertEqual(problems, [], "\n".join(problems))

    def test_all_packages_are_present(self):
        packages = sorted(directory.name for directory in (ROOT / "src").iterdir() if directory.is_dir())
        self.assertEqual(packages, verifier.EXPECTED_PACKAGES)

    def test_urdf_expands_into_a_single_tree(self):
        root = verifier.expand_urdf()
        self.assertIsNotNone(root, "xacro did not produce a URDF")

        links = {link.get("name") for link in root.findall("link")}
        joints = {joint.get("name"): joint for joint in root.findall("joint")}
        children = {joint.find("child").get("link") for joint in joints.values()}

        self.assertEqual(len(links - children), 1, "the URDF must have exactly one root link")
        self.assertIn("base_link", links)
        for index in range(1, 7):
            self.assertIn(f"arm_joint_{index}", joints)
        self.assertIn("gripper_left_finger_joint", joints)

        mimic = joints["gripper_right_finger_joint"].find("mimic")
        self.assertIsNotNone(mimic)
        self.assertEqual(mimic.get("joint"), "gripper_left_finger_joint")
        self.assertEqual(float(mimic.get("multiplier")), -1.0)

    def test_ros2_control_declares_the_expected_joints(self):
        root = verifier.expand_urdf()
        block = root.find("ros2_control")
        self.assertIsNotNone(block)
        self.assertEqual(
            block.findtext("hardware/plugin"),
            "mujoco_ros2_control/MujocoSystemInterface",
        )

        joints = {
            joint.get("name"): joint
            for joint in block.findall("joint")
        }
        self.assertEqual(
            sorted(joints),
            sorted(
                [f"arm_joint_{index}" for index in range(1, 7)]
                + ["gripper_left_finger_joint", "gripper_right_finger_joint"]
            ),
        )
        for index in range(1, 7):
            commands = joints[f"arm_joint_{index}"].findall("command_interface")
            self.assertEqual([element.get("name") for element in commands], ["position"])

        right = joints["gripper_right_finger_joint"]
        self.assertEqual(right.findall("command_interface"), [])

    def test_mjcf_joint_ranges_match_the_urdf(self):
        urdf = verifier.expand_urdf()
        urdf_joints = {
            joint.get("name"): joint
            for joint in urdf.findall("joint")
            if joint.get("name")
        }
        scene = verifier.load_mjcf(ROOT / "src" / "mm_description" / "mjcf" / "warehouse_scene.xml")
        mjcf_joints = {
            joint.get("name"): joint
            for joint in scene.iter("joint")
            if joint.get("name")
        }

        for name, joint in urdf_joints.items():
            if not name.startswith("arm_joint_"):
                continue
            limit = joint.find("limit")
            lower = float(limit.get("lower"))
            upper = float(limit.get("upper"))
            rng = [float(value) for value in mjcf_joints[name].get("range").split()]
            self.assertAlmostEqual(rng[0], lower, places=6, msg=name)
            self.assertAlmostEqual(rng[1], upper, places=6, msg=name)

    def test_mujoco_plugin_parameters(self):
        data = verifier.load_yaml(ROOT / "src" / "mm_bringup" / "config" / "mujoco_plugins.yaml")
        plugins = data["/**"]["ros__parameters"]["mujoco_plugins"]

        base = plugins["base_velocity_plugin"]
        self.assertEqual(base["type"], "mujoco_ros2_control_plugins/BaseVelocityPlugin")
        self.assertEqual(base["body"], "base_link")
        self.assertEqual(base["cmd_vel_topic"], "/cmd_vel")
        for key in ("max_linear_velocity", "max_yaw_rate", "cmd_timeout"):
            self.assertIn(key, base)

        camera = plugins["camera_plugin"]
        self.assertEqual(camera["type"], "mujoco_ros2_control_plugins/CameraPlugin")
        for key in ("frame_name", "info_topic", "image_topic", "depth_topic"):
            self.assertIn(key, camera["camera"])
        self.assertEqual(camera["camera"]["image_topic"], "/camera/color/image_raw")

        lidar = plugins["lidar_plugin"]
        self.assertEqual(lidar["type"], "mujoco_ros2_control_plugins/Mujoco3dLidarPlugin")
        entries = [value for value in lidar.values() if isinstance(value, dict)]
        self.assertEqual(entries[0]["topic"], "/scan")
        self.assertEqual(entries[0]["frame_name"], "lidar_sensor_frame")

    def test_nav2_configuration(self):
        data = verifier.load_yaml(ROOT / "src" / "mm_navigation" / "config" / "nav2_params.yaml")
        for node in (
            "bt_navigator",
            "controller_server",
            "planner_server",
            "behavior_server",
            "velocity_smoother",
            "collision_monitor",
        ):
            self.assertIn(node, data)

        self.assertEqual(data["bt_navigator"]["ros__parameters"]["global_frame"], "map")
        controller = data["controller_server"]["ros__parameters"]
        self.assertIn("FollowPath", controller["controller_plugins"])
        self.assertEqual(controller["FollowPath"]["motion_model"], "DiffDrive")

        local = data["local_costmap"]["local_costmap"]["ros__parameters"]
        self.assertEqual(local["global_frame"], "odom")
        self.assertTrue(local["rolling_window"])

        collision = data["collision_monitor"]["ros__parameters"]
        self.assertEqual(collision["cmd_vel_out_topic"], "cmd_vel")

    def test_locations_are_free_cells(self):
        data = verifier.load_yaml(ROOT / "src" / "mm_task_planner" / "config" / "locations.yaml")
        map_yaml = verifier.load_yaml(ROOT / "src" / "mm_navigation" / "maps" / "warehouse_map.yaml")
        width, height, pixels = verifier.read_pgm(
            ROOT / "src" / "mm_navigation" / "maps" / map_yaml["image"]
        )
        self.assertGreater(width, 0)

        resolution = map_yaml["resolution"]
        origin_x, origin_y = map_yaml["origin"][0], map_yaml["origin"][1]
        for name, location in data["locations"].items():
            column = int((location["x"] - origin_x) / resolution)
            row = height - 1 - int((location["y"] - origin_y) / resolution)
            self.assertTrue(0 <= column < width and 0 <= row < height, name)
            value = pixels[row * width + column]
            self.assertGreater(value, 50, f"{name} is inside an obstacle")

    def test_plan_schema(self):
        source = (
            ROOT / "src" / "mm_task_planner" / "mm_task_planner" / "llm_task_manager.py"
        ).read_text(encoding="utf-8")
        tree = ast.parse(source)

        classes = {node.name: node for node in tree.body if isinstance(node, ast.ClassDef)}
        self.assertIn("RobotPlan", classes)
        self.assertIn("RobotStep", classes)

        plan_fields = {
            node.target.id
            for node in classes["RobotPlan"].body
            if isinstance(node, ast.AnnAssign)
        }
        self.assertEqual(
            plan_fields,
            {"summary", "steps", "needs_clarification", "clarification_question"},
        )

        step_fields = {
            node.target.id
            for node in classes["RobotStep"].body
            if isinstance(node, ast.AnnAssign)
        }
        self.assertEqual(step_fields, {"action", "location", "seconds", "reason"})

        actions = None
        for node in tree.body:
            if isinstance(node, ast.Assign) and getattr(node.targets[0], "id", "") == "ACTION_TYPES":
                actions = [
                    element.value
                    for element in node.value.slice.elts
                ]
        self.assertEqual(
            actions,
            [
                "navigate",
                "pick",
                "place",
                "open_gripper",
                "close_gripper",
                "home",
                "wait",
            ],
        )

    def test_entry_points_exist(self):
        modules = {
            "pick_place_node": "main",
            "llm_task_manager": "main",
            "web_dashboard": "main",
        }
        package = ROOT / "src" / "mm_task_planner" / "mm_task_planner"
        for module, function in modules.items():
            path = package / f"{module}.py"
            self.assertTrue(path.is_file(), module)
            tree = ast.parse(path.read_text(encoding="utf-8"))
            names = {
                node.name
                for node in tree.body
                if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef))
            }
            self.assertIn(function, names, f"{module}.{function} is missing")

    @unittest.skipUnless(
        __import__("importlib").util.find_spec("mujoco") is not None,
        "the mujoco python package is not installed",
    )
    def test_mjcf_compiles_in_mujoco(self):
        sys.path.insert(0, str(ROOT / "scripts"))
        import check_mjcf_physics

        self.assertEqual(check_mjcf_physics.main(), 0)


if __name__ == "__main__":
    unittest.main()
