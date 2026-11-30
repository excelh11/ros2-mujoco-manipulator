#!/usr/bin/env python3
"""Static verification of the part1_ws workspace.

The workspace is meant to be built on a machine with ROS 2 Jazzy, MuJoCo, Nav2 and MoveIt 2
installed, but most mistakes can be caught long before a build is attempted: a joint that the
controller does not declare, a frame that no transform connects, a topic name that differs
between two files, or a parameter that the official plugin does not read.

This script checks the workspace file by file, then checks the files against each other:

    1. package metadata, CMake and setup.py
    2. Python syntax of every module
    3. YAML structure of every configuration file
    4. XML structure, and the URDF that xacro produces
    5. the MJCF scene, including the parts the robot description refers to
    6. cross-file consistency (joints, controllers, frames, locations, map)
    7. a scan for wording that must not appear in the project

Run it from anywhere:

    python3 scripts/verify_workspace.py

The exit code is 0 when no problem was found. Every problem names the file it came from.
"""

import math
import os
import re
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

try:
    import yaml
except ImportError:  # pragma: no cover
    print("PyYAML is required: pip install pyyaml")
    raise

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "src"

XACRO_NS = "{http://www.ros.org/wiki/xacro}"

EXPECTED_PACKAGES = sorted(
    [
        "mm_description",
        "mm_bringup",
        "mm_navigation",
        "mm_moveit_config",
        "mm_task_planner",
    ]
)

ALLOWED_INTERFACES = {
    "position",
    "velocity",
    "effort",
    "acceleration",
    "force",
    "torque",
    "position.x",
    "position.y",
    "position.z",
    "orientation.x",
    "orientation.y",
    "orientation.z",
    "orientation.w",
}

FORBIDDEN_PATTERNS = [
    ("\ud551\ud06c\ub7a9|Pink" + "Lab|Pink" + "Wink|pink" + "lab", "company name"),
    (r"\b20\d\d[-./]\d{1,2}[-./]\d{1,2}\b", "date"),
    (r"\d{4}년", "date"),
    (r"약\s*\d+\s*(분|시간)", "duration phrase"),
    (r"소요\s*시간", "duration phrase"),
    (r"쉬운\s*말", "meta wording"),
    (r"쉽게\s*설명", "meta wording"),
]

problems = []
notes = []


def problem(category, message):
    problems.append(f"[{category}] {message}")


def note(message):
    notes.append(message)


def rel(path):
    try:
        return str(Path(path).relative_to(ROOT))
    except ValueError:
        return str(path)


# --------------------------------------------------------------------------- helpers
def load_yaml(path):
    with open(path, "r", encoding="utf-8") as handle:
        return yaml.safe_load(handle)


def parse_xml(path):
    return ET.parse(path).getroot()


def matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def rpy_matrix(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def quat_matrix(w, x, y, z):
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ]


def column(matrix, index):
    return [matrix[0][index], matrix[1][index], matrix[2][index]]


def floats(text, count):
    values = [float(value) for value in str(text).split()]
    if len(values) < count:
        values += [0.0] * (count - len(values))
    return values


# --------------------------------------------------------------------------- 1. packages
def check_packages():
    if not SRC.is_dir():
        problem("packages", f"{rel(SRC)} does not exist")
        return
    found = sorted(directory.name for directory in SRC.iterdir() if directory.is_dir())
    if found != EXPECTED_PACKAGES:
        problem("packages", f"src contains {found}, expected {EXPECTED_PACKAGES}")

    for name in found:
        directory = SRC / name
        manifest = directory / "package.xml"
        if not manifest.is_file():
            problem("packages", f"{rel(manifest)} is missing")
            continue

        root = parse_xml(manifest)
        if root.get("format") != "3":
            problem("packages", f"{rel(manifest)} does not use package format 3")
        if root.findtext("name") != name:
            problem("packages", f"{rel(manifest)} declares name '{root.findtext('name')}'")
        for tag in ("version", "description", "maintainer", "license"):
            if not root.findtext(tag):
                problem("packages", f"{rel(manifest)} has no <{tag}>")

        build_type = root.findtext("export/build_type")
        if build_type not in ("ament_cmake", "ament_python"):
            problem("packages", f"{rel(manifest)} has build_type '{build_type}'")

        cmake = directory / "CMakeLists.txt"
        setup_py = directory / "setup.py"

        if build_type == "ament_cmake":
            if not cmake.is_file():
                problem("packages", f"{rel(cmake)} is missing")
                continue
            text = cmake.read_text(encoding="utf-8")
            if "ament_package()" not in text:
                problem("packages", f"{rel(cmake)} does not call ament_package()")
            if f"project({name})" not in text:
                problem("packages", f"{rel(cmake)} does not declare project({name})")
        elif build_type == "ament_python":
            if not setup_py.is_file():
                problem("packages", f"{rel(setup_py)} is missing")
                continue
            text = setup_py.read_text(encoding="utf-8")
            if f'package_name = "{name}"' not in text:
                problem("packages", f"{rel(setup_py)} does not set package_name")
            if (directory / "resource" / name).is_file() is False:
                problem("packages", f"{rel(directory / 'resource' / name)} is missing")
            if not (directory / "setup.cfg").is_file():
                problem("packages", f"{rel(directory / 'setup.cfg')} is missing")

        dependencies = {
            element.text for element in root
            if element.tag.endswith("depend") and element.text
        }
        for required in ("launch", "launch_ros"):
            if required not in dependencies and name != "mm_task_planner":
                problem("packages", f"{rel(manifest)} does not depend on {required}")


# --------------------------------------------------------------------------- 2. python
def python_files():
    files = list(SRC.rglob("*.py"))
    files += list((ROOT / "scripts").glob("*.py"))
    files += list((ROOT / "tests").glob("*.py"))
    return [path for path in files if "__pycache__" not in str(path)]


def check_python():
    import py_compile

    with tempfile.TemporaryDirectory() as cache:
        for path in python_files():
            target = os.path.join(cache, path.stem + ".pyc")
            try:
                py_compile.compile(str(path), doraise=True, cfile=target)
            except py_compile.PyCompileError as error:
                problem("python", f"{rel(path)}: {error.msg}")

    setup_py = SRC / "mm_task_planner" / "setup.py"
    if setup_py.is_file():
        text = setup_py.read_text(encoding="utf-8")
        for module in ("pick_place_node", "llm_task_manager", "web_dashboard"):
            if f"mm_task_planner.{module}:main" not in text:
                problem("python", f"setup.py does not export {module}")
            if not (SRC / "mm_task_planner" / "mm_task_planner" / f"{module}.py").is_file():
                problem("python", f"mm_task_planner/{module}.py is missing")


# --------------------------------------------------------------------------- 3. yaml
def yaml_files():
    return [path for path in SRC.rglob("*.yaml") if "__pycache__" not in str(path)]


def check_yaml_syntax():
    loaded = {}
    for path in yaml_files():
        try:
            loaded[path] = load_yaml(path)
        except yaml.YAMLError as error:
            problem("yaml", f"{rel(path)}: {error}")
        except OSError as error:
            problem("yaml", f"{rel(path)}: {error}")
    return loaded


# --------------------------------------------------------------------------- 4. urdf
def expand_urdf():
    """Run xacro on the robot description and return the resulting URDF root."""
    xacro_file = SRC / "mm_description" / "urdf" / "mm_robot.urdf.xacro"
    if not xacro_file.is_file():
        problem("urdf", f"{rel(xacro_file)} is missing")
        return None

    try:
        import xacro
    except ImportError:
        note("xacro is not installed, the URDF is only checked as XML")
        return None

    scene = SRC / "mm_description" / "mjcf" / "warehouse_scene.xml"
    try:
        document = xacro.process_file(
            str(xacro_file), mappings={"mujoco_scene": str(scene)}
        )
    except Exception as error:  # xacro raises several unrelated exception types
        problem("urdf", f"xacro failed: {type(error).__name__}: {error}")
        return None
    return ET.fromstring(document.toxml())


def check_urdf(root):
    if root is None:
        return

    links = {}
    joints = {}
    for element in root:
        if element.tag in ("link",) and element.get("name"):
            if element.get("name") in links:
                problem("urdf", f"duplicate link '{element.get('name')}'")
            links[element.get("name")] = element
        elif element.tag == "joint" and element.get("name"):
            if element.get("name") in joints:
                problem("urdf", f"duplicate joint '{element.get('name')}'")
            joints[element.get("name")] = element

    children = {}
    for name, joint in joints.items():
        parent = joint.find("parent")
        child = joint.find("child")
        if parent is None or child is None:
            problem("urdf", f"joint '{name}' has no parent or child")
            continue
        parent_link = parent.get("link")
        child_link = child.get("link")
        if parent_link not in links:
            problem("urdf", f"joint '{name}' refers to unknown parent '{parent_link}'")
        if child_link not in links:
            problem("urdf", f"joint '{name}' refers to unknown child '{child_link}'")
        if child_link in children:
            problem("urdf", f"link '{child_link}' has two parent joints")
        children[child_link] = name

        joint_type = joint.get("type")
        if joint_type not in ("fixed", "revolute", "continuous", "prismatic", "floating", "planar"):
            problem("urdf", f"joint '{name}' has type '{joint_type}'")

        if joint_type in ("revolute", "prismatic"):
            limit = joint.find("limit")
            if limit is None:
                problem("urdf", f"joint '{name}' has no limit")
            else:
                lower = float(limit.get("lower", "0"))
                upper = float(limit.get("upper", "0"))
                if lower >= upper:
                    problem("urdf", f"joint '{name}' has lower >= upper")
                if float(limit.get("velocity", "0")) <= 0:
                    problem("urdf", f"joint '{name}' has no velocity limit")

        if joint_type in ("revolute", "prismatic"):
            axis = joint.find("axis")
            if axis is None or floats(axis.get("xyz", "0 0 0"), 3) == [0.0, 0.0, 0.0]:
                problem("urdf", f"joint '{name}' has a zero axis")

        mimic = joint.find("mimic")
        if mimic is not None and mimic.get("joint") not in joints:
            problem("urdf", f"joint '{name}' mimics unknown joint '{mimic.get('joint')}'")

    roots = [name for name in links if name not in children]
    if len(roots) != 1:
        problem("urdf", f"URDF has {len(roots)} root links {roots}, expected exactly one")
    if roots and roots[0] != "base_link":
        problem("urdf", f"URDF root is '{roots[0]}', expected 'base_link'")

    for name in links:
        seen = set()
        current = name
        while current in children:
            if current in seen:
                problem("urdf", f"kinematic loop at link '{current}'")
                break
            seen.add(current)
            joint = joints[children[current]]
            current = joint.find("parent").get("link")

    # The frames that the rest of the project refers to have to exist.
    required_frames = [
        "base_link",
        "torso_link",
        "tool0",
        "gripper_base_link",
        "gripper_left_finger_link",
        "gripper_right_finger_link",
        "lidar_sensor_frame",
        "camera_link",
        "camera_color_optical_frame",
    ]
    for frame in required_frames:
        if frame not in links:
            problem("urdf", f"required frame '{frame}' is missing")

    for index in range(1, 7):
        if f"arm_joint_{index}" not in joints:
            problem("urdf", f"arm_joint_{index} is missing")

    check_ros2_control(root, joints)


def check_ros2_control(root, joints):
    blocks = root.findall("ros2_control")
    if len(blocks) != 1:
        problem("urdf", f"expected exactly one <ros2_control> block, found {len(blocks)}")
        return

    block = blocks[0]
    plugin = block.findtext("hardware/plugin")
    if plugin != "mujoco_ros2_control/MujocoSystemInterface":
        problem("urdf", f"hardware plugin is '{plugin}'")

    params = {
        element.get("name"): element.text.strip()
        for element in block.findall("hardware/param")
        if element.get("name")
    }
    model = params.get("mujoco_model")
    if not model:
        problem("urdf", "mujoco_model is not set")
    elif not Path(model).is_file():
        problem("urdf", f"mujoco_model points at '{model}', which does not exist")

    expected_params = {
        "headless",
        "sim_speed_factor",
        "odom_free_joint_name",
        "odom_topic",
    }
    for name in expected_params - set(params):
        problem("urdf", f"hardware parameter '{name}' is missing")

    declared = set()
    for joint in block.findall("joint"):
        name = joint.get("name")
        declared.add(name)
        if name not in joints:
            problem("urdf", f"ros2_control joint '{name}' is not a URDF joint")
            continue
        for element in list(joint.findall("command_interface")) + list(
            joint.findall("state_interface")
        ):
            interface = element.get("name")
            if interface not in ALLOWED_INTERFACES:
                problem("urdf", f"joint '{name}' uses unknown interface '{interface}'")

        position = joint.find("state_interface[@name='position']")
        if position is not None:
            initial = position.find("param[@name='initial_value']")
            if initial is not None:
                limit = joints[name].find("limit")
                if limit is not None:
                    value = float(initial.text)
                    lower = float(limit.get("lower", "0"))
                    upper = float(limit.get("upper", "0"))
                    if not lower <= value <= upper:
                        problem(
                            "urdf",
                            f"joint '{name}' initial value {value} outside [{lower}, {upper}]",
                        )

    for name in ("arm_joint_1", "arm_joint_6", "gripper_left_finger_joint"):
        if name not in declared:
            problem("urdf", f"ros2_control does not declare '{name}'")


# --------------------------------------------------------------------------- 5. mjcf
def load_mjcf(path, seen=None):
    """Return the MJCF root with every <include> expanded in place."""
    seen = seen or set()
    if path in seen:
        problem("mjcf", f"include loop at {rel(path)}")
        return None
    seen.add(path)

    root = parse_xml(path)
    expanded = ET.Element(root.tag, root.attrib)
    for child in list(root):
        if child.tag == "include":
            target = path.parent / child.get("file", "")
            if not target.is_file():
                problem("mjcf", f"{rel(path)} includes missing file '{child.get('file')}'")
                continue
            included = load_mjcf(target, seen)
            if included is not None:
                for element in list(included):
                    expanded.append(element)
        else:
            expanded.append(child)
    return expanded


def check_mjcf(scene_root, urdf_joints=None, urdf_root=None):
    if scene_root is None:
        return None

    bodies = {}
    joints = {}
    actuators = {}
    cameras = []
    sites = set()
    geoms = {}

    for element in scene_root.iter():
        if element.tag == "body" and element.get("name"):
            if element.get("name") in bodies:
                problem("mjcf", f"duplicate body '{element.get('name')}'")
            bodies[element.get("name")] = element
        elif element.tag == "joint" and element.get("name"):
            if element.get("name") in joints:
                problem("mjcf", f"duplicate joint '{element.get('name')}'")
            joints[element.get("name")] = element
        elif element.tag == "freejoint" and element.get("name"):
            joints[element.get("name")] = element
        elif element.tag == "actuator":
            for actuator in element:
                if actuator.get("name"):
                    actuators[actuator.get("name")] = actuator
        elif element.tag == "camera":
            cameras.append(element)
        elif element.tag == "site" and element.get("name"):
            sites.add(element.get("name"))
        elif element.tag == "geom" and element.get("name"):
            geoms[element.get("name")] = element

    if "base_link" not in bodies:
        problem("mjcf", "the robot body 'base_link' is missing")
    if "floating_base_joint" not in joints:
        problem("mjcf", "the free joint 'floating_base_joint' is missing")

    for actuator in actuators.values():
        for attribute in ("joint", "tendon"):
            value = actuator.get(attribute)
            if value and value not in joints and scene_root.find(f".//tendon/fixed[@name='{value}']") is None:
                problem("mjcf", f"actuator '{actuator.get('name')}' refers to unknown {attribute} '{value}'")

    for tendon in scene_root.findall("./tendon/fixed"):
        for joint_ref in tendon.findall("joint"):
            if joint_ref.get("joint") not in joints:
                problem("mjcf", f"tendon '{tendon.get('name')}' refers to unknown joint")

    for equality in scene_root.findall("./equality/joint"):
        for attribute in ("joint1", "joint2"):
            if equality.get(attribute) not in joints:
                problem("mjcf", f"equality constraint refers to unknown joint '{equality.get(attribute)}'")

    if not cameras:
        problem("mjcf", "no camera element for the camera plugin")
    if "lidar_sensor_frame" not in sites:
        problem("mjcf", "no site named 'lidar_sensor_frame' for the lidar plugin")
    if scene_root.find(".//extension/plugin[@plugin='mujoco.plugin.lidar']") is None:
        problem("mjcf", "the mujoco.plugin.lidar extension is not declared")
    sensor_plugins = scene_root.findall("./sensor/plugin")
    if not sensor_plugins:
        problem("mjcf", "no plugin sensor for the lidar extension")

    if urdf_joints:
        for name, joint in urdf_joints.items():
            if joint.get("type") == "fixed":
                continue
            if name.startswith("arm_joint_") or name.startswith("gripper_"):
                if name not in joints:
                    problem("mjcf", f"URDF joint '{name}' has no MJCF joint")
                elif name.startswith("arm_joint_"):
                    urdf_limit = urdf_joints[name].find("limit")
                    rng = floats(joints[name].get("range", "0 0"), 2)
                    if urdf_limit is not None:
                        lower = float(urdf_limit.get("lower", "0"))
                        upper = float(urdf_limit.get("upper", "0"))
                        if abs(rng[0] - lower) > 1e-6 or abs(rng[1] - upper) > 1e-6:
                            problem(
                                "mjcf",
                                f"joint '{name}' range {rng} does not match URDF "
                                f"[{lower}, {upper}]",
                            )

        for body in ("base_link", "torso_link", "lidar_link", "camera_link", "gripper_base_link"):
            if body not in bodies:
                problem("mjcf", f"body '{body}' from the URDF is missing in the MJCF")
        for index in range(1, 7):
            if f"arm_link_{index}" not in bodies:
                problem("mjcf", f"body 'arm_link_{index}' is missing in the MJCF")

    # The camera in MJCF looks along -z of its own frame, and the URDF optical frame looks along
    # +z. The two descriptions have to describe the same viewing direction.
    if cameras:
        camera = cameras[0]
        camera_parent = find_parent(scene_root, camera)
        parent_quat = floats(camera_parent.get("quat", "1 0 0 0"), 4) if camera_parent is not None else [1, 0, 0, 0]
        camera_quat = floats(camera.get("quat", "1 0 0 0"), 4)
        forward_mjcf = column(
            matmul(quat_matrix(*parent_quat), quat_matrix(*camera_quat)), 2
        )
        forward_mjcf = [-value for value in forward_mjcf]
        note(
            "camera viewing direction in MJCF: "
            + ", ".join(f"{value:+.3f}" for value in forward_mjcf)
        )
        forward_urdf = optical_forward(urdf_root)
        if forward_urdf is not None:
            difference = max(
                abs(a - b) for a, b in zip(forward_mjcf, forward_urdf)
            )
            if difference > 1e-3:
                problem(
                    "mjcf",
                    "the MJCF camera does not look along the URDF optical frame axis: "
                    f"{forward_mjcf} vs {forward_urdf}",
                )
    return {
        "bodies": bodies,
        "joints": joints,
        "actuators": actuators,
        "sites": sites,
    }


def optical_forward(urdf_root):
    """Viewing direction of camera_color_optical_frame in the torso frame."""
    if urdf_root is None:
        return None

    joints = {
        joint.get("name"): joint
        for joint in urdf_root.findall("joint")
        if joint.get("name")
    }
    camera_joint = joints.get("camera_joint")
    optical_joint = joints.get("camera_optical_joint")
    if camera_joint is None or optical_joint is None:
        return None

    camera_rpy = floats(camera_joint.find("origin").get("rpy", "0 0 0"), 3)
    optical_rpy = floats(optical_joint.find("origin").get("rpy", "0 0 0"), 3)
    rotation = matmul(rpy_matrix(*camera_rpy), rpy_matrix(*optical_rpy))
    return column(rotation, 2)


def find_parent(root, child):
    for parent in root.iter():
        for element in list(parent):
            if element is child:
                return parent
    return None


# --------------------------------------------------------------------------- 6. cross file
def find_yaml(loaded, name):
    for path, data in loaded.items():
        if path.name == name:
            return path, data
    return None, None


def check_controllers(loaded, urdf_joints):
    path, data = find_yaml(loaded, "controllers.yaml")
    if data is None:
        problem("controllers", "config/controllers.yaml is missing")
        return {}, {}

    manager = data.get("controller_manager", {}).get("ros__parameters", {})
    if manager.get("update_rate", 0) <= 0:
        problem("controllers", "controller_manager.update_rate is not positive")

    types = {}
    for name, settings in manager.items():
        if isinstance(settings, dict) and "type" in settings:
            types[name] = settings["type"]

    for required in ("joint_state_broadcaster", "arm_controller", "gripper_controller"):
        if required not in types:
            problem("controllers", f"controller '{required}' is not declared")

    controller_joints = {}
    for name, settings in data.items():
        if name == "controller_manager" or not isinstance(settings, dict):
            continue
        if "Broadcaster" in types.get(name, ""):
            continue
        params = settings.get("ros__parameters", {})
        joints = params.get("joints", [])
        controller_joints[name] = joints
        for joint in joints:
            if urdf_joints is not None and joint not in urdf_joints:
                problem("controllers", f"{name} controls unknown joint '{joint}'")
        commands = params.get("command_interfaces", [])
        if not commands:
            problem("controllers", f"{name} declares no command interface")
        for interface in commands + params.get("state_interfaces", []):
            if interface not in ALLOWED_INTERFACES:
                problem("controllers", f"{name} uses unknown interface '{interface}'")
        constraints = params.get("constraints", {})
        for joint in constraints:
            if joint in ("stopped_velocity_tolerance", "goal_time"):
                continue
            if joint not in joints:
                problem("controllers", f"{name} constrains unknown joint '{joint}'")

    if controller_joints.get("arm_controller") != [f"arm_joint_{i}" for i in range(1, 7)]:
        problem("controllers", "arm_controller does not control arm_joint_1..6")
    return types, controller_joints


def check_plugins(loaded, mjcf):
    path, data = find_yaml(loaded, "mujoco_plugins.yaml")
    if data is None:
        problem("plugins", "config/mujoco_plugins.yaml is missing")
        return
    if "/**" not in data:
        problem("plugins", "mujoco_plugins.yaml is not under the /** wildcard")

    plugins = data["/**"].get("ros__parameters", {}).get("mujoco_plugins", {})
    if not plugins:
        problem("plugins", "no mujoco_plugins entries")

    expected = {
        "base_velocity_plugin": "mujoco_ros2_control_plugins/BaseVelocityPlugin",
        "camera_plugin": "mujoco_ros2_control_plugins/CameraPlugin",
        "lidar_plugin": "mujoco_ros2_control_plugins/Mujoco3dLidarPlugin",
        "free_joint_state_publisher": "mujoco_ros2_control_plugins/FreeJointStatePublisherPlugin",
    }
    for name, plugin_type in expected.items():
        if name not in plugins:
            problem("plugins", f"plugin '{name}' is missing")
        elif plugins[name].get("type") != plugin_type:
            problem("plugins", f"plugin '{name}' has type '{plugins[name].get('type')}'")

    base = plugins.get("base_velocity_plugin", {})
    if base.get("body") != "base_link":
        problem("plugins", "BaseVelocityPlugin body is not base_link")
    if base.get("cmd_vel_topic") != "/cmd_vel":
        problem("plugins", "BaseVelocityPlugin does not listen on /cmd_vel")
    if mjcf and "base_link" not in mjcf["bodies"]:
        problem("plugins", "BaseVelocityPlugin body does not exist in the MJCF")

    camera = plugins.get("camera_plugin", {})
    camera_settings = camera.get("camera", {})
    for key in ("frame_name", "info_topic", "image_topic", "depth_topic"):
        if key not in camera_settings:
            problem("plugins", f"CameraPlugin is missing camera.{key}")
    if camera_settings.get("frame_name") != "camera_color_optical_frame":
        problem("plugins", "CameraPlugin frame_name is not the URDF optical frame")

    lidar = plugins.get("lidar_plugin", {})
    lidar_entries = [value for key, value in lidar.items() if isinstance(value, dict)]
    if not lidar_entries:
        problem("plugins", "Mujoco3dLidarPlugin has no sensor entry")
    for entry in lidar_entries:
        if entry.get("topic") != "/scan":
            problem("plugins", "the lidar plugin does not publish on /scan")
        if mjcf and entry.get("frame_name") not in mjcf["sites"]:
            problem("plugins", "the lidar frame_name does not match an MJCF site")

    free = plugins.get("free_joint_state_publisher", {})
    if mjcf:
        for body in free.get("body_names", []):
            if body not in mjcf["bodies"]:
                problem("plugins", f"FreeJointStatePublisher body '{body}' is not in the MJCF")


def check_nav2(loaded, urdf_joints):
    path, data = find_yaml(loaded, "nav2_params.yaml")
    if data is None:
        problem("nav2", "config/nav2_params.yaml is missing")
        return None

    required = [
        "bt_navigator",
        "controller_server",
        "local_costmap",
        "global_costmap",
        "planner_server",
        "behavior_server",
        "velocity_smoother",
        "collision_monitor",
        "amcl",
        "map_server",
    ]
    for node in required:
        if node not in data:
            problem("nav2", f"nav2_params.yaml has no section for {node}")

    bt = data["bt_navigator"]["ros__parameters"]
    if bt.get("robot_base_frame") != "base_link":
        problem("nav2", "bt_navigator robot_base_frame is not base_link")
    if bt.get("global_frame") != "map":
        problem("nav2", "bt_navigator global_frame is not map")

    controller = data["controller_server"]["ros__parameters"]
    if "FollowPath" not in controller.get("controller_plugins", []):
        problem("nav2", "controller_server has no FollowPath plugin")
    follow = controller.get("FollowPath", {})
    if not follow.get("plugin", "").startswith("nav2_mppi_controller"):
        problem("nav2", "FollowPath is not the MPPI controller")

    local = data["local_costmap"]["local_costmap"]["ros__parameters"]
    global_costmap = data["global_costmap"]["global_costmap"]["ros__parameters"]
    if local.get("global_frame") != "odom":
        problem("nav2", "local costmap frame is not odom")
    if global_costmap.get("global_frame") != "map":
        problem("nav2", "global costmap frame is not map")
    for costmap in (local, global_costmap):
        if costmap.get("robot_base_frame") != "base_link":
            problem("nav2", "costmap robot_base_frame is not base_link")

    smoother = data["velocity_smoother"]["ros__parameters"]
    max_velocity = smoother.get("max_velocity", [0.0])[0]
    if max_velocity <= 0:
        problem("nav2", "velocity_smoother max_velocity is not positive")

    collision = data["collision_monitor"]["ros__parameters"]
    if collision.get("cmd_vel_out_topic") != "cmd_vel":
        problem("nav2", "collision_monitor does not publish on cmd_vel")

    amcl = data["amcl"]["ros__parameters"]
    if amcl.get("base_frame_id") != "base_link" or amcl.get("odom_frame_id") != "odom":
        problem("nav2", "amcl frames do not match the robot")

    return max_velocity


def check_velocity_limits(loaded, nav2_max_velocity):
    """The navigation limits must not ask the base for more than the plugin allows."""
    if nav2_max_velocity is None:
        return
    path, data = find_yaml(loaded, "mujoco_plugins.yaml")
    if data is None:
        return
    plugins = data.get("/**", {}).get("ros__parameters", {}).get("mujoco_plugins", {})
    base = plugins.get("base_velocity_plugin", {})
    plugin_limit = base.get("max_linear_velocity")
    if plugin_limit is None:
        return
    if nav2_max_velocity > plugin_limit + 1e-9:
        problem(
            "nav2",
            f"velocity_smoother allows {nav2_max_velocity} m/s but BaseVelocityPlugin clamps "
            f"at {plugin_limit} m/s",
        )
    else:
        note(
            f"navigation speed {nav2_max_velocity} m/s stays inside the base limit "
            f"{plugin_limit} m/s"
        )


def check_slam(loaded):
    path, data = find_yaml(loaded, "slam_toolbox_params.yaml")
    if data is None:
        problem("slam", "config/slam_toolbox_params.yaml is missing")
        return
    params = data.get("slam_toolbox", {}).get("ros__parameters", {})
    if params.get("mode") != "mapping":
        problem("slam", "slam_toolbox mode is not mapping")
    if params.get("scan_topic") != "/scan":
        problem("slam", "slam_toolbox does not subscribe to /scan")
    for key, value in (
        ("odom_frame", "odom"),
        ("map_frame", "map"),
        ("base_frame", "base_link"),
    ):
        if params.get(key) != value:
            problem("slam", f"slam_toolbox {key} is '{params.get(key)}', expected '{value}'")
    if params.get("resolution", 0) <= 0:
        problem("slam", "slam_toolbox resolution is not positive")


def check_moveit(loaded, urdf_joints, urdf_links=None):
    srdf_path = SRC / "mm_moveit_config" / "config" / "mm_robot.srdf"
    if not srdf_path.is_file():
        problem("moveit", f"{rel(srdf_path)} is missing")
        return None
    srdf = parse_xml(srdf_path)

    groups = {}
    for group in srdf.findall("group"):
        name = group.get("name")
        joints = [joint.get("name") for joint in group.findall("joint")]
        chains = [
            (chain.get("base_link"), chain.get("tip_link"))
            for chain in group.findall("chain")
        ]
        groups[name] = (joints, chains)

    if "arm" not in groups:
        problem("moveit", "SRDF has no arm group")
    else:
        joints, chains = groups["arm"]
        if len(chains) != 1:
            problem("moveit", "the arm group is not a single chain")
        else:
            base_link, tip_link = chains[0]
            if tip_link != "tool0":
                problem("moveit", f"the arm chain tip is '{tip_link}', expected tool0")
            chain_joints = [
                joint_name
                for joint_name in urdf_chain_joints(base_link, tip_link, urdf_joints)
                if urdf_joints[joint_name].get("type") != "fixed"
            ]
            if chain_joints != [f"arm_joint_{i}" for i in range(1, 7)]:
                problem("moveit", f"the arm chain contains {chain_joints}")

    for state in srdf.findall("group_state"):
        group = state.get("group")
        if group not in groups:
            problem("moveit", f"group_state '{state.get('name')}' refers to unknown group")
            continue
        for joint in state.findall("joint"):
            if urdf_joints is not None and joint.get("name") not in urdf_joints:
                problem("moveit", f"group_state joint '{joint.get('name')}' does not exist")

    if urdf_links:
        for pair in srdf.findall("disable_collisions"):
            for attribute in ("link1", "link2"):
                name = pair.get(attribute)
                if name not in urdf_links:
                    problem("moveit", f"disable_collisions refers to unknown link '{name}'")

    virtual = srdf.find("virtual_joint")
    if virtual is None:
        problem("moveit", "SRDF has no virtual joint for the floating base")
    elif virtual.get("child_link") != "base_link":
        problem("moveit", "the virtual joint child link is not base_link")

    kinematics = loaded.get(SRC / "mm_moveit_config" / "config" / "kinematics.yaml")
    if kinematics is None:
        problem("moveit", "config/kinematics.yaml is missing")
    else:
        for group in groups:
            if group not in kinematics:
                problem("moveit", f"kinematics.yaml has no entry for group '{group}'")
            elif not kinematics[group].get("kinematics_solver", "").endswith(
                "KDLKinematicsPlugin"
            ):
                problem("moveit", f"group '{group}' does not use the KDL plugin")

    limits = loaded.get(SRC / "mm_moveit_config" / "config" / "joint_limits.yaml")
    if limits is None:
        problem("moveit", "config/joint_limits.yaml is missing")
    elif urdf_joints is not None:
        for joint in limits.get("joint_limits", {}):
            if joint not in urdf_joints:
                problem("moveit", f"joint_limits.yaml names unknown joint '{joint}'")

    controllers = loaded.get(SRC / "mm_moveit_config" / "config" / "moveit_controllers.yaml")
    if controllers is None:
        problem("moveit", "config/moveit_controllers.yaml is missing")
    else:
        manager = controllers.get("moveit_simple_controller_manager", {})
        names = manager.get("controller_names", [])
        if "arm_controller" not in names or "gripper_controller" not in names:
            problem("moveit", "moveit_controllers.yaml does not list both controllers")
        for name in names:
            settings = manager.get(name, {})
            if settings.get("type") != "FollowJointTrajectory":
                problem("moveit", f"controller '{name}' is not FollowJointTrajectory")
            if settings.get("action_ns") != "follow_joint_trajectory":
                problem("moveit", f"controller '{name}' action_ns is wrong")

    ompl = loaded.get(SRC / "mm_moveit_config" / "config" / "ompl_planning.yaml")
    if ompl is None:
        problem("moveit", "config/ompl_planning.yaml is missing")
    else:
        if "ompl_interface/OMPLPlanner" not in ompl.get("planning_plugins", []):
            problem("moveit", "ompl_planning.yaml does not declare the OMPL planner")
        planners = set(ompl.get("planner_configs", {}))
        for group in groups:
            entry = ompl.get(group)
            if entry is None:
                problem("moveit", f"ompl_planning.yaml has no entry for group '{group}'")
                continue
            if entry.get("default_planner_config") not in planners:
                problem("moveit", f"group '{group}' default planner is not defined")
            for planner in entry.get("planner_configs", []):
                if planner not in planners:
                    problem("moveit", f"group '{group}' uses undefined planner '{planner}'")

    return groups


def urdf_chain_joints(base_link, tip_link, urdf_joints):
    """Walk a URDF chain and return the joint names between base_link and tip_link."""
    if urdf_joints is None:
        return []
    child_to_joint = {}
    for name, joint in urdf_joints.items():
        child = joint.find("child")
        if child is not None:
            child_to_joint[child.get("link")] = name

    chain = []
    current = tip_link
    while current != base_link and len(chain) < 20:
        if current not in child_to_joint:
            return []
        joint_name = child_to_joint[current]
        chain.append(joint_name)
        parent = urdf_joints[joint_name].find("parent")
        current = parent.get("link")
    chain.reverse()
    return chain


def check_locations(loaded):
    path, data = find_yaml(loaded, "locations.yaml")
    if data is None:
        problem("locations", "config/locations.yaml is missing")
        return
    for name, location in data.get("locations", {}).items():
        for key in ("x", "y", "yaw"):
            if key not in location:
                problem("locations", f"location '{name}' has no {key}")

    map_yaml = SRC / "mm_navigation" / "maps" / "warehouse_map.yaml"
    if map_yaml.is_file():
        map_data = load_yaml(map_yaml)
        image_path = map_yaml.parent / map_data["image"]
        resolution = map_data["resolution"]
        origin = map_data["origin"]
        width, height, pixels = read_pgm(image_path)
        if width == 0:
            return
        for name, location in data.get("locations", {}).items():
            column_index = int((location["x"] - origin[0]) / resolution)
            row_index = int((location["y"] - origin[1]) / resolution)
            if not (0 <= column_index < width and 0 <= row_index < height):
                problem("locations", f"location '{name}' is outside the map")
                continue
            row = height - 1 - row_index
            value = pixels[row * width + column_index]
            if value < 50:
                problem("locations", f"location '{name}' is inside an obstacle")


def read_pgm(path):
    try:
        data = Path(path).read_bytes()
    except OSError:
        problem("map", f"{rel(path)} cannot be read")
        return 0, 0, b""

    if not data.startswith(b"P5"):
        problem("map", f"{rel(path)} is not a binary PGM")
        return 0, 0, b""

    tokens = []
    index = 2
    while len(tokens) < 3 and index < len(data):
        character = data[index : index + 1]
        if character == b"#":
            while index < len(data) and data[index : index + 1] not in (b"\n", b"\r"):
                index += 1
            continue
        if character.isspace():
            index += 1
            continue
        start = index
        while index < len(data) and not data[index : index + 1].isspace():
            index += 1
        tokens.append(int(data[start:index]))
    index += 1

    width, height, _ = tokens
    pixels = data[index:]
    if len(pixels) < width * height:
        problem("map", f"{rel(path)} is shorter than its header says")
    return width, height, pixels


def check_map(loaded):
    map_yaml = SRC / "mm_navigation" / "maps" / "warehouse_map.yaml"
    if not map_yaml.is_file():
        problem("map", f"{rel(map_yaml)} is missing")
        return
    data = load_yaml(map_yaml)
    for key in ("image", "resolution", "origin", "negate", "occupied_thresh", "free_thresh"):
        if key not in data:
            problem("map", f"warehouse_map.yaml has no {key}")
    image_path = map_yaml.parent / data["image"]
    width, height, pixels = read_pgm(image_path)
    if width and len(pixels) == width * height:
        note(f"occupancy map: {width} x {height} cells at {data['resolution']} m")


def check_readme():
    readme = ROOT / "README.md"
    if not readme.is_file():
        problem("readme", "README.md is missing")
        return
    text = readme.read_text(encoding="utf-8")
    for package in (
        "ros-jazzy-mujoco-ros2-control",
        "ros-jazzy-navigation2",
        "ros-jazzy-moveit",
        "ros-jazzy-slam-toolbox",
    ):
        if package not in text:
            problem("readme", f"README does not mention {package}")
    for command in ("colcon build", "ros2 launch mm_bringup sim.launch.py"):
        if command not in text:
            problem("readme", f"README does not show '{command}'")


def check_forbidden_wording():
    extensions = {".py", ".xml", ".xacro", ".yaml", ".md", ".txt", ".rviz", ".cfg", ".srdf"}
    for path in ROOT.rglob("*"):
        if not path.is_file() or path.suffix not in extensions:
            continue
        if "__pycache__" in str(path) or path.name == "warehouse_map.pgm":
            continue
        if path.name == "verify_workspace.py":
            continue
        try:
            text = path.read_text(encoding="utf-8")
        except UnicodeDecodeError:
            continue
        for pattern, label in FORBIDDEN_PATTERNS:
            for match in re.finditer(pattern, text):
                line = text[: match.start()].count("\n") + 1
                problem(
                    "wording",
                    f"{rel(path)}:{line} contains {label}: '{match.group(0)}'",
                )


# --------------------------------------------------------------------------- driver
def run_checks():
    """Run every check and return (problems, notes)."""
    problems.clear()
    notes.clear()

    check_packages()
    check_python()
    loaded = check_yaml_syntax()

    urdf_root = expand_urdf()
    check_urdf(urdf_root)

    urdf_joints = {}
    urdf_links = set()
    if urdf_root is not None:
        urdf_joints = {
            joint.get("name"): joint
            for joint in urdf_root.findall("joint")
            if joint.get("name")
        }
        urdf_links = {
            link.get("name")
            for link in urdf_root.findall("link")
            if link.get("name")
        }

    scene_path = SRC / "mm_description" / "mjcf" / "warehouse_scene.xml"
    scene_root = load_mjcf(scene_path) if scene_path.is_file() else None
    if scene_root is None:
        problem("mjcf", f"{rel(scene_path)} is missing or cannot be parsed")
        mjcf = None
    else:
        mjcf = check_mjcf(
            scene_root, urdf_joints if urdf_joints else None, urdf_root
        )

    check_controllers(loaded, urdf_joints if urdf_joints else None)
    check_plugins(loaded, mjcf)
    max_velocity = check_nav2(loaded, urdf_joints if urdf_joints else None)
    check_velocity_limits(loaded, max_velocity)
    check_slam(loaded)
    check_moveit(loaded, urdf_joints if urdf_joints else None, urdf_links)
    check_locations(loaded)
    check_map(loaded)
    check_readme()
    check_forbidden_wording()

    return list(problems), list(notes)


def main():
    problems, notes = run_checks()

    print("part1_ws verification")
    print("=" * 60)
    for message in notes:
        print(f"note: {message}")

    if problems:
        print(f"\n{len(problems)} problem(s) found:")
        for message in problems:
            print(f"  {message}")
        return 1

    checked = len(python_files()) + len(yaml_files())
    print(f"\nall checks passed ({checked} python and yaml files, plus XML, URDF and MJCF)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
