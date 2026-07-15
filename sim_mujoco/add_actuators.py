#!/usr/bin/env python3
"""Build the floating-base MuJoCo scene from the canonical URDF import.

MuJoCo's URDF importer anchors the root link to ``worldbody``.  That is useful
for inspecting a URDF, but unsuitable for a legged robot: root-fixed link
inertias are discarded and there is no free joint.  This script restores the
fixed base subtree as one composite rigid body, adds a floating base, a floor,
and torque motors for every non-base joint.
"""

from __future__ import annotations

from pathlib import Path
import math
import xml.etree.ElementTree as ET

import numpy as np


REPO_ROOT = Path(__file__).resolve().parents[1]
RAW_MODEL = REPO_ROOT / "sim_mujoco/models/b2_z1_raw.xml"
URDF = REPO_ROOT / "robots/b2_z1_description/urdf/b2_z1_p.urdf"
SCENE_MODEL = REPO_ROOT / "sim_mujoco/models/b2_z1_scene.xml"

BASE_LINK = "base_link"
BASE_INITIAL_POS = (0.0, 0.0, 0.55)
PHYSICS_TIMESTEP = 0.001
MESH_PREFIX = "../../robots/b2_z1_description/meshes/"
# This matches B2_Z1(..., arm_joints=4) in utils/robot.py.  Pinocchio locks
# IDs 18..20, which are joint5, joint6, and the gripper joint.
OPTIMIZED_ARM_JOINTS = ("joint1", "joint2", "joint3", "joint4")
LOCKED_JOINTS = ("joint5", "joint6", "jointGripper")
STANDING_JOINT_POSITIONS = {
    "FL_hip_joint": 0.0,
    "FL_thigh_joint": 0.7,
    "FL_calf_joint": -1.5,
    "FR_hip_joint": 0.0,
    "FR_thigh_joint": 0.7,
    "FR_calf_joint": -1.5,
    "RL_hip_joint": 0.0,
    "RL_thigh_joint": 0.7,
    "RL_calf_joint": -1.5,
    "RR_hip_joint": 0.0,
    "RR_thigh_joint": 0.7,
    "RR_calf_joint": -1.5,
    "joint1": 0.0,
    "joint2": 1.0,
    "joint3": -0.6,
    "joint4": 0.0,
    "joint5": 0.0,
    "joint6": 0.0,
    "jointGripper": 0.0,
}
INERTIA_KEYS = ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")


def vector(text: str | None, size: int = 3) -> np.ndarray:
    if text is None:
        return np.zeros(size)
    values = np.fromstring(text, sep=" ")
    if values.size != size:
        raise ValueError(f"Expected {size} values, got {text!r}")
    return values


def rpy_matrix(rpy: np.ndarray) -> np.ndarray:
    """URDF fixed-axis roll-pitch-yaw rotation matrix."""
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def origin_transform(element: ET.Element | None) -> tuple[np.ndarray, np.ndarray]:
    if element is None:
        return np.zeros(3), np.eye(3)
    return vector(element.get("xyz")), rpy_matrix(vector(element.get("rpy")))


def inertia_matrix(element: ET.Element) -> np.ndarray:
    values = {key: float(element.attrib[key]) for key in INERTIA_KEYS}
    return np.array(
        [
            [values["ixx"], values["ixy"], values["ixz"]],
            [values["ixy"], values["iyy"], values["iyz"]],
            [values["ixz"], values["iyz"], values["izz"]],
        ]
    )


def fixed_base_composite_inertia(urdf_path: Path) -> tuple[float, np.ndarray, np.ndarray]:
    """Return mass, COM and central inertia of base_link's fixed subtree."""
    root = ET.parse(urdf_path).getroot()
    links = {link.attrib["name"]: link for link in root.findall("link")}
    fixed_children: dict[str, list[ET.Element]] = {}
    for joint in root.findall("joint"):
        if joint.attrib.get("type") != "fixed":
            continue
        parent = joint.find("parent")
        child = joint.find("child")
        if parent is None or child is None:
            raise ValueError(f"Fixed joint {joint.attrib.get('name')} lacks a parent or child")
        fixed_children.setdefault(parent.attrib["link"], []).append(joint)

    mass = 0.0
    first_moment = np.zeros(3)
    inertia_about_base = np.zeros((3, 3))

    def visit(link_name: str, position: np.ndarray, rotation: np.ndarray) -> None:
        nonlocal mass, first_moment, inertia_about_base
        link = links[link_name]
        inertial = link.find("inertial")
        if inertial is not None:
            mass_element = inertial.find("mass")
            inertia_element = inertial.find("inertia")
            if mass_element is None or inertia_element is None:
                raise ValueError(f"Malformed inertial block on {link_name}")
            link_mass = float(mass_element.attrib["value"])
            if link_mass > 0.0:
                local_position, local_rotation = origin_transform(inertial.find("origin"))
                com = position + rotation @ local_position
                local_inertia = local_rotation @ inertia_matrix(inertia_element) @ local_rotation.T
                world_inertia = rotation @ local_inertia @ rotation.T
                inertia_about_base += world_inertia + link_mass * (
                    np.dot(com, com) * np.eye(3) - np.outer(com, com)
                )
                mass += link_mass
                first_moment += link_mass * com

        for joint in fixed_children.get(link_name, []):
            joint_position, joint_rotation = origin_transform(joint.find("origin"))
            child = joint.find("child")
            assert child is not None
            visit(
                child.attrib["link"],
                position + rotation @ joint_position,
                rotation @ joint_rotation,
            )

    visit(BASE_LINK, np.zeros(3), np.eye(3))
    if mass <= 0.0:
        raise ValueError("The fixed base subtree has no positive mass")
    com = first_moment / mass
    central_inertia = inertia_about_base - mass * (
        np.dot(com, com) * np.eye(3) - np.outer(com, com)
    )
    return mass, com, 0.5 * (central_inertia + central_inertia.T)


def add_floating_base(root: ET.Element, mass: float, com: np.ndarray, inertia: np.ndarray) -> None:
    worldbody = root.find("worldbody")
    if worldbody is None:
        raise ValueError("Input MJCF has no <worldbody>")

    # The canonical URDF import contains only robot geometry and bodies at the
    # world level.  Reparent all of them under the new free base body.
    base = ET.Element(
        "body",
        {"name": BASE_LINK, "pos": " ".join(f"{value:.12g}" for value in BASE_INITIAL_POS)},
    )
    ET.SubElement(
        base,
        "inertial",
        {
            "pos": " ".join(f"{value:.12g}" for value in com),
            "mass": f"{mass:.12g}",
            "fullinertia": " ".join(
                f"{inertia[row, column]:.12g}"
                # MuJoCo orders full inertia as Ixx Iyy Izz Ixy Ixz Iyz.
                for row, column in ((0, 0), (1, 1), (2, 2), (0, 1), (0, 2), (1, 2))
            ),
        },
    )
    # Match Pinocchio's free-flyer name in B2_Z1.
    ET.SubElement(base, "freejoint", {"name": "root_joint"})

    for child in list(worldbody):
        worldbody.remove(child)
        base.append(child)

    ET.SubElement(
        worldbody,
        "geom",
        {
            "name": "floor",
            "type": "plane",
            "size": "0 0 0.1",
            "material": "groundplane",
            "friction": "0.8 0.01 0.001",
        },
    )
    ET.SubElement(
        worldbody,
        "light",
        {
            "pos": "0 0 2.5",
            "dir": "0 0 -1",
            "directional": "true",
            "diffuse": "0.8 0.8 0.8",
            "castshadow": "false",
        },
    )
    worldbody.append(base)


def configure_simulation(root: ET.Element) -> None:
    option = root.find("option")
    if option is None:
        option = ET.Element("option")
        compiler = root.find("compiler")
        root.insert(1 if compiler is not None else 0, option)
    option.set("timestep", f"{PHYSICS_TIMESTEP:.12g}")


def configure_rendering(root: ET.Element) -> None:
    """Add Unitree-style lighting and separate visual meshes from collisions."""
    root.insert(2, ET.Element("statistic", {"center": "0 0 0.3", "extent": "1.4"}))

    visual = ET.Element("visual")
    ET.SubElement(
        visual,
        "headlight",
        {
            "diffuse": "0.7 0.7 0.7",
            "ambient": "0.35 0.35 0.35",
            "specular": "0.1 0.1 0.1",
        },
    )
    ET.SubElement(visual, "rgba", {"haze": "0.15 0.25 0.35 1"})
    ET.SubElement(visual, "global", {"azimuth": "-130", "elevation": "-20"})
    root.insert(3, visual)

    asset = root.find("asset")
    if asset is None:
        asset = ET.Element("asset")
        root.insert(4, asset)
    ET.SubElement(
        asset,
        "texture",
        {
            "type": "skybox",
            "builtin": "gradient",
            "rgb1": "0.3 0.5 0.7",
            "rgb2": "0.05 0.08 0.12",
            "width": "512",
            "height": "3072",
        },
    )
    ET.SubElement(
        asset,
        "texture",
        {
            "type": "2d",
            "name": "groundplane",
            "builtin": "checker",
            "mark": "edge",
            "rgb1": "0.25 0.35 0.45",
            "rgb2": "0.12 0.2 0.28",
            "markrgb": "0.8 0.8 0.8",
            "width": "300",
            "height": "300",
        },
    )
    ET.SubElement(
        asset,
        "material",
        {
            "name": "groundplane",
            "texture": "groundplane",
            "texuniform": "true",
            "texrepeat": "5 5",
            # Reflections of foot meshes can flicker on the first viewer frame.
            "reflectance": "0",
        },
    )

    for mesh in asset.findall("mesh"):
        filename = mesh.get("file", "")
        if filename.startswith("../meshes/"):
            mesh.set("file", MESH_PREFIX + filename.removeprefix("../meshes/"))

    for geom in root.findall(".//geom"):
        if geom.get("type") == "mesh":
            mesh_name = geom.get("mesh", "")
            geom.set("group", "1")
            geom.set("contype", "0")
            geom.set("conaffinity", "0")
            geom.set("density", "0")
            if "foot" in mesh_name.lower():
                geom.set("rgba", "0.15 0.15 0.15 1")
            elif mesh_name.startswith("z1_"):
                geom.set("rgba", "0.22 0.25 0.28 1")
            else:
                geom.set("rgba", "0.7 0.72 0.75 1")
        elif geom.get("contype") != "0" or geom.get("conaffinity") != "0":
            geom.set("group", "3")
            geom.set("rgba", "0.45 0.5 0.55 0.35")


def actuator_limits(joint: ET.Element) -> tuple[float, float]:
    values = vector(joint.get("actuatorfrcrange"), size=2)
    if values[0] >= values[1]:
        raise ValueError(f"Joint {joint.attrib['name']} has an invalid actuatorfrcrange")
    return float(values[0]), float(values[1])


def lock_unoptimized_joints(root: ET.Element) -> None:
    """Fuse the non-optimized arm joints at their zero/reference posture."""
    parent_map = {child: parent for parent in root.iter() for child in parent}
    found: set[str] = set()
    for joint in root.findall(".//joint"):
        name = joint.attrib.get("name")
        if name in LOCKED_JOINTS:
            parent_map[joint].remove(joint)
            found.add(name)
    missing = set(LOCKED_JOINTS) - found
    if missing:
        raise ValueError(f"Locked joints missing from raw MJCF: {sorted(missing)}")


def add_motors(root: ET.Element) -> list[str]:
    old_actuator = root.find("actuator")
    if old_actuator is not None:
        root.remove(old_actuator)
    actuator = ET.SubElement(root, "actuator")

    names: list[str] = []
    for joint in root.findall(".//joint"):
        name = joint.attrib.get("name")
        if not name:
            continue
        lower, upper = actuator_limits(joint)
        ET.SubElement(
            actuator,
            "motor",
            {
                "name": f"motor_{name}",
                "joint": name,
                "gear": "1",
                "ctrllimited": "true",
                "ctrlrange": f"{lower:.12g} {upper:.12g}",
                "forcelimited": "true",
                "forcerange": f"{lower:.12g} {upper:.12g}",
            },
        )
        names.append(name)

    expected_names = [
        "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
        "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
        "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
        "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
        *OPTIMIZED_ARM_JOINTS,
    ]
    if names != expected_names:
        raise ValueError(
            "Actuated-joint order does not match B2_Z1(arm_joints=4): "
            f"{names}"
        )
    return names


def add_standing_keyframe(root: ET.Element, joint_names: list[str]) -> None:
    old_keyframe = root.find("keyframe")
    if old_keyframe is not None:
        root.remove(old_keyframe)
    missing = [name for name in joint_names if name not in STANDING_JOINT_POSITIONS]
    if missing:
        raise ValueError(f"Missing standing pose values for {missing}")

    qpos = [*BASE_INITIAL_POS, 1.0, 0.0, 0.0, 0.0]
    qpos.extend(STANDING_JOINT_POSITIONS[name] for name in joint_names)
    keyframe = ET.SubElement(root, "keyframe")
    ET.SubElement(
        keyframe,
        "key",
        {
            "name": "standing_with_arm_up",
            "qpos": " ".join(f"{value:.12g}" for value in qpos),
        },
    )


def build_scene(input_xml: Path = RAW_MODEL, output_xml: Path = SCENE_MODEL) -> None:
    mass, com, inertia = fixed_base_composite_inertia(URDF)
    tree = ET.parse(input_xml)
    root = tree.getroot()
    configure_simulation(root)
    configure_rendering(root)
    add_floating_base(root, mass, com, inertia)
    lock_unoptimized_joints(root)
    joint_names = add_motors(root)
    add_standing_keyframe(root, joint_names)

    ET.indent(tree, space="  ")
    output_xml.parent.mkdir(parents=True, exist_ok=True)
    tree.write(output_xml, encoding="utf-8", xml_declaration=True)
    print(
        f"Wrote {output_xml}\n"
        f"  floating base mass={mass:.6f} kg, COM={com}\n"
        f"  locked: {', '.join(LOCKED_JOINTS)}\n"
        f"  motors ({len(joint_names)}): {', '.join(joint_names)}"
    )


if __name__ == "__main__":
    build_scene()
