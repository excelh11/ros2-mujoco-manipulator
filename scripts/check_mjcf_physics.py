#!/usr/bin/env python3
"""Check the MuJoCo model itself: compile it, simulate it, and compare it with the URDF.

This script needs the MuJoCo Python package (`pip install mujoco`). The lidar extension is
shipped with mujoco_ros2_control as a compiled plugin, so when it is not installed this script
removes the extension and the plugin sensor from a temporary copy of the scene. Everything else,
including the camera, the tendons and the actuators, is checked exactly as it ships.

    python3 scripts/check_mjcf_physics.py
"""

import math
import re
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DESCRIPTION = ROOT / "src" / "mm_description"
SCENE = DESCRIPTION / "mjcf" / "warehouse_scene.xml"
MODEL = DESCRIPTION / "mjcf" / "mobile_manipulator.xml"

failures = []


def check(condition, message):
    if condition:
        print(f"  ok   {message}")
    else:
        print(f"  FAIL {message}")
        failures.append(message)


def strip_lidar_plugin(text):
    text = re.sub(r"<extension>.*?</extension>", "", text, flags=re.S)
    return re.sub(r"<sensor>\s*<plugin[^>]*/>\s*</sensor>", "", text, flags=re.S)


def fk_position(model, data, body_name):
    import mujoco

    body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, body_name)
    return data.xpos[body].copy()


def main():
    try:
        import mujoco
        import numpy as np
    except ImportError:
        print("the mujoco python package is not installed: pip install mujoco")
        return 0

    print("MuJoCo model check")
    print("=" * 60)

    with tempfile.TemporaryDirectory() as temporary:
        temporary_path = Path(temporary)
        (temporary_path / "mobile_manipulator.xml").write_text(
            strip_lidar_plugin(MODEL.read_text(encoding="utf-8")), encoding="utf-8"
        )
        scene_copy = temporary_path / "scene.xml"
        scene_copy.write_text(
            strip_lidar_plugin(SCENE.read_text(encoding="utf-8")), encoding="utf-8"
        )

        try:
            model = mujoco.MjModel.from_xml_path(str(scene_copy))
        except Exception as error:
            print(f"  FAIL the scene does not compile: {error}")
            return 1
        data = mujoco.MjData(model)
        print(
            f"  ok   scene compiles: {model.nbody} bodies, {model.njnt} joints, "
            f"{model.nu} actuators, {model.ncam} cameras"
        )

        # 1. The robot settles on its wheels at the expected height.
        for _ in range(3000):
            mujoco.mj_step(model, data)
        base_height = float(data.qpos[2])
        check(
            0.09 < base_height < 0.13,
            f"the base settles at z = {base_height:.4f} m",
        )
        check(
            float((data.qvel ** 2).sum()) < 1e-6,
            "the base is at rest after settling",
        )

        # 2. The two fingers move symmetrically, driven by one actuator on a tendon.
        left = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "gripper_left_finger_joint")
        right = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "gripper_right_finger_joint")
        gripper_actuator = mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_ACTUATOR, "gripper_left_finger_joint"
        )
        left_qpos = model.jnt_qposadr[left]
        right_qpos = model.jnt_qposadr[right]

        data.ctrl[gripper_actuator] = 0.0
        for _ in range(2000):
            mujoco.mj_step(model, data)
        closed_left = float(data.qpos[left_qpos])
        closed_right = float(data.qpos[right_qpos])
        check(
            abs(closed_left) < 0.002 and abs(closed_right) < 0.002,
            f"the gripper closes: left {closed_left:.4f}, right {closed_right:.4f}",
        )

        data.ctrl[gripper_actuator] = 0.035
        for _ in range(2000):
            mujoco.mj_step(model, data)
        open_left = float(data.qpos[left_qpos])
        open_right = float(data.qpos[right_qpos])
        check(
            abs(open_left - 0.035) < 0.003,
            f"the gripper opens: left {open_left:.4f}",
        )
        check(
            abs(open_left + open_right) < 1e-3,
            f"the fingers stay symmetric: {open_left:.4f} and {open_right:.4f}",
        )

        # 3. Every arm actuator follows its command.
        for index in range(1, 7):
            actuator = mujoco.mj_name2id(
                model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"arm_joint_{index}"
            )
            data.ctrl[actuator] = 0.0
        for _ in range(3000):
            mujoco.mj_step(model, data)

        command = [0.2, 0.6, -0.4, 0.3, 0.2, -0.3]
        for index, value in enumerate(command, start=1):
            actuator = mujoco.mj_name2id(
                model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"arm_joint_{index}"
            )
            data.ctrl[actuator] = value
        for _ in range(4000):
            mujoco.mj_step(model, data)

        tracking = []
        for index in range(1, 7):
            joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"arm_joint_{index}")
            tracking.append(abs(float(data.qpos[model.jnt_qposadr[joint]]) - command[index - 1]))
        check(
            max(tracking) < 0.02,
            "the arm actuators follow their commands (max error "
            f"{max(tracking):.4f} rad)",
        )

        # 4. The camera looks along the same direction as the URDF optical frame.
        mujoco.mj_forward(model, data)
        camera_matrix = data.cam_xmat[0].reshape(3, 3)
        base = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "base_link")
        base_rotation = data.xmat[base].reshape(3, 3)
        forward_world = -camera_matrix[:, 2]
        # express the camera direction in the base frame, so a small yaw drift does not matter
        forward = base_rotation.T @ forward_world

        forward_urdf = urdf_camera_forward()
        check(
            forward_urdf is not None
            and max(abs(a - b) for a, b in zip(forward, forward_urdf)) < 1e-3,
            "the camera looks along the URDF optical axis "
            f"({forward[0]:+.3f}, {forward[1]:+.3f}, {forward[2]:+.3f})",
        )

        # 5. A grasp pose over the pickup table is inside the workspace of the arm.
        box = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "box_1")
        box_position = data.xpos[box].copy()
        check(
            abs(box_position[2] - 0.66) < 0.03,
            f"box_1 rests on the pickup table at z = {box_position[2]:.3f} m",
        )

        # Put the base at the stand-off pose that the task planner navigates to.
        standoff = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "floating_base_joint")
        base_qpos = model.jnt_qposadr[standoff]
        data.qpos[base_qpos : base_qpos + 3] = [1.78, -1.66, 0.11]
        data.qpos[base_qpos + 3 : base_qpos + 7] = [1.0, 0.0, 0.0, 0.0]
        mujoco.mj_kinematics(model, data)
        box_position = data.xpos[box].copy()

        grasp_target = np.array([box_position[0], box_position[1], box_position[2] + 0.06])
        reachable = sample_reachability(model, data, grasp_target)
        check(
            reachable is not None and reachable < 0.03,
            "a grasp pose above box_1 is reachable "
            f"(best error {reachable:.3f} m)" if reachable is not None else "reachability failed",
        )

        # 6. The arm presets in the SRDF do not collide with the robot itself.
        for name, positions in srdf_states():
            data.qpos[addresses_of(model)] = positions
            mujoco.mj_forward(model, data)
            collisions = []
            for index in range(data.ncon):
                contact = data.contact[index]
                first = mujoco.mj_id2name(
                    model, mujoco.mjtObj.mjOBJ_BODY, model.geom_bodyid[contact.geom1]
                )
                second = mujoco.mj_id2name(
                    model, mujoco.mjtObj.mjOBJ_BODY, model.geom_bodyid[contact.geom2]
                )
                names = {first or "world", second or "world"}
                if "world" in names or any(str(item).startswith("box") for item in names):
                    continue
                collisions.append(sorted(names))
            check(not collisions, f"SRDF pose '{name}' is free of self collisions {collisions if collisions else ''}")

    print()
    if failures:
        print(f"{len(failures)} check(s) failed")
        return 1
    print("all MuJoCo checks passed")
    return 0


def addresses_of(model):
    import mujoco

    return [
        model.jnt_qposadr[
            mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"arm_joint_{index}")
        ]
        for index in range(1, 7)
    ]


def srdf_states():
    """Arm presets from the SRDF, as ordered joint values."""
    srdf = ET.parse(ROOT / "src" / "mm_moveit_config" / "config" / "mm_robot.srdf")
    states = []
    for state in srdf.getroot().findall("group_state"):
        if state.get("group") != "arm":
            continue
        values = {joint.get("name"): float(joint.get("value")) for joint in state.findall("joint")}
        ordered = [values.get(f"arm_joint_{index}", 0.0) for index in range(1, 7)]
        states.append((state.get("name"), ordered))
    return states


def urdf_camera_forward():
    """Viewing direction of the camera optical frame in the torso frame, from the URDF."""
    try:
        import xacro
    except ImportError:
        return None

    scene = DESCRIPTION / "mjcf" / "warehouse_scene.xml"
    document = xacro.process_file(
        str(DESCRIPTION / "urdf" / "mm_robot.urdf.xacro"),
        mappings={"mujoco_scene": str(scene)},
    )
    root = ET.fromstring(document.toxml())
    joints = {
        joint.get("name"): joint
        for joint in root.findall("joint")
        if joint.get("name")
    }
    camera = joints.get("camera_joint")
    optical = joints.get("camera_optical_joint")
    if camera is None or optical is None:
        return None

    def rpy_matrix(rpy):
        roll, pitch, yaw = rpy
        cr, sr = math.cos(roll), math.sin(roll)
        cp, sp = math.cos(pitch), math.sin(pitch)
        cy, sy = math.cos(yaw), math.sin(yaw)
        return [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]

    def values(element):
        return [float(value) for value in (element.get("rpy") or "0 0 0").split()]

    def multiply(a, b):
        return [
            [sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)]
            for i in range(3)
        ]

    rotation = multiply(
        rpy_matrix(values(camera.find("origin"))),
        rpy_matrix(values(optical.find("origin"))),
    )
    return [rotation[0][2], rotation[1][2], rotation[2][2]]


def sample_reachability(model, data, target, samples=120000, seed=7):
    """Distance from the target to the closest tool pose found by sampling arm configurations."""
    import mujoco
    import numpy as np

    body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "gripper_base_link")
    addresses = [
        model.jnt_qposadr[
            mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"arm_joint_{index}")
        ]
        for index in range(1, 7)
    ]
    lower = np.array([-2.9, -1.8, -2.5, -3.0, -2.1, -3.0])
    upper = np.array([2.9, 1.8, 2.5, 3.0, 2.1, 3.0])
    generator = np.random.default_rng(seed)

    best = None
    for _ in range(samples // 1000):
        samples_q = generator.uniform(lower, upper, size=(1000, 6))
        for q in samples_q:
            data.qpos[addresses] = q
            mujoco.mj_kinematics(model, data)
            error = float(np.linalg.norm(data.xpos[body] - target))
            if best is None or error < best:
                best = error
    return best


if __name__ == "__main__":
    sys.exit(main())
