#!/usr/bin/env python3
"""
Patch and validate wb-mpc-locoman's B2+Z1 URDF.

Changes relative to v1:
- fixes the non-physical base_inertia tensor;
- recognizes zero-mass, zero-inertia links attached through fixed joints as
  dummy frames;
- removes the explicit zero <inertial> block from those fixed dummy links,
  allowing MuJoCo's URDF fusestatic pass to weld them into their parent;
- still rejects massless links attached through revolute/prismatic/etc. joints.
"""

from __future__ import annotations

import argparse
import re
import shutil
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np


OFFICIAL_B2 = {
    "origin_xyz": "0.000458 0.005261 0.000665",
    "mass": "35.86",
    "inertia": {
        "ixx": 0.27466,
        "ixy": -0.000622,
        "ixz": 0.00315,
        "iyy": 1.0618,
        "iyz": -0.00139,
        "izz": 1.1825,
    },
}

INERTIA_KEYS = ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")
# CAD exporters commonly encode dummy fixed links with a tiny nonzero mass
# instead of exactly zero.  MuJoCo still rejects their near-zero inertia, so
# identify them by a conservative physical threshold rather than text equality.
ZERO_MASS_TOL = 1e-9
ZERO_INERTIA_TOL = 1e-18

# ``arm_base`` is a 0.205 x 0.110 x 0.015 m mounting plate.  The source URDF
# assigns it mass but an all-zero inertia tensor, which is invalid in MuJoCo.
ARM_BASE_BOX_SIZE = (0.205, 0.110, 0.015)


def inertia_matrix(attrs: dict[str, str | float]) -> np.ndarray:
    return np.array(
        [
            [float(attrs["ixx"]), float(attrs["ixy"]), float(attrs["ixz"])],
            [float(attrs["ixy"]), float(attrs["iyy"]), float(attrs["iyz"])],
            [float(attrs["ixz"]), float(attrs["iyz"]), float(attrs["izz"])],
        ],
        dtype=float,
    )


def matrix_to_attrs(matrix: np.ndarray) -> dict[str, float]:
    matrix = 0.5 * (matrix + matrix.T)
    return {
        "ixx": float(matrix[0, 0]),
        "ixy": float(matrix[0, 1]),
        "ixz": float(matrix[0, 2]),
        "iyy": float(matrix[1, 1]),
        "iyz": float(matrix[1, 2]),
        "izz": float(matrix[2, 2]),
    }


def physical_status(matrix: np.ndarray) -> tuple[np.ndarray, bool, str]:
    symmetric = 0.5 * (matrix + matrix.T)
    eig = np.linalg.eigvalsh(symmetric)
    scale = max(float(np.max(np.abs(eig))), 1e-30)
    tol = max(1e-15, 1e-10 * scale)

    if eig[0] <= 0.0:
        return eig, False, "not positive definite"

    if eig[0] + eig[1] < eig[2] - tol:
        deficit = eig[2] - eig[0] - eig[1]
        return eig, False, f"triangle inequality violated by {deficit:.12g}"

    return eig, True, "valid"


def project_inertia_minimally(
    matrix: np.ndarray,
    relative_margin: float = 1e-6,
) -> np.ndarray:
    matrix = 0.5 * (matrix + matrix.T)
    eig, vec = np.linalg.eigh(matrix)

    if np.any(eig <= 0.0):
        raise ValueError(
            "The inertia is not positive definite; triangle projection is "
            "insufficient."
        )

    scale = max(float(np.max(eig)), 1.0)
    margin = relative_margin * scale
    violation = eig[2] - eig[0] - eig[1] + margin

    if violation <= 0.0:
        return matrix.copy()

    delta = violation / 3.0
    corrected = eig + np.array([delta, delta, -delta], dtype=float)
    result = vec @ np.diag(corrected) @ vec.T
    return 0.5 * (result + result.T)


def attr_value(tag_text: str, name: str) -> str:
    match = re.search(
        rf'\b{re.escape(name)}\s*=\s*["\']([^"\']+)["\']',
        tag_text,
    )
    if not match:
        raise ValueError(f"Attribute {name!r} not found in tag:\n{tag_text}")
    return match.group(1)


def set_attr(tag_text: str, name: str, value: str) -> str:
    pattern = re.compile(
        rf'(\b{re.escape(name)}\s*=\s*["\'])([^"\']+)(["\'])'
    )
    if not pattern.search(tag_text):
        raise ValueError(f"Attribute {name!r} not found in tag:\n{tag_text}")
    return pattern.sub(
        lambda match: match.group(1) + value + match.group(3),
        tag_text,
        count=1,
    )


def first_tag(block: str, tag_name: str) -> tuple[re.Match[str], str]:
    match = re.search(
        rf"<{re.escape(tag_name)}\b[^>]*?/?>",
        block,
        flags=re.DOTALL,
    )
    if not match:
        raise ValueError(f"<{tag_name}> tag not found in base_inertia block")
    return match, match.group(0)


def find_base_inertia_block(text: str) -> tuple[re.Match[str], str]:
    pattern = re.compile(
        r'<link\s+name\s*=\s*["\']base_inertia["\'][^>]*>'
        r'.*?'
        r'</link>',
        flags=re.DOTALL,
    )
    match = pattern.search(text)
    if not match:
        raise ValueError('Could not find <link name="base_inertia">...</link>')
    return match, match.group(0)


def read_base_inertia(block: str) -> tuple[str, str, dict[str, float]]:
    _, origin = first_tag(block, "origin")
    _, mass = first_tag(block, "mass")
    _, inertia = first_tag(block, "inertia")

    origin_xyz = attr_value(origin, "xyz")
    mass_value = attr_value(mass, "value")
    attrs = {key: float(attr_value(inertia, key)) for key in INERTIA_KEYS}
    return origin_xyz, mass_value, attrs


def patch_base_block(block: str, mode: str) -> tuple[str, dict[str, object]]:
    origin_xyz, mass_value, attrs = read_base_inertia(block)
    original_matrix = inertia_matrix(attrs)
    original_eig, _, original_reason = physical_status(original_matrix)

    if mode == "paper-minimal":
        corrected_matrix = project_inertia_minimally(original_matrix)
        corrected_attrs = matrix_to_attrs(corrected_matrix)
        new_origin_xyz = origin_xyz
        new_mass_value = mass_value
    elif mode == "unitree-official-base":
        corrected_attrs = dict(OFFICIAL_B2["inertia"])
        corrected_matrix = inertia_matrix(corrected_attrs)
        new_origin_xyz = str(OFFICIAL_B2["origin_xyz"])
        new_mass_value = str(OFFICIAL_B2["mass"])
    else:
        raise ValueError(f"Unsupported mode: {mode}")

    corrected_eig, corrected_valid, corrected_reason = physical_status(
        corrected_matrix
    )
    if not corrected_valid:
        raise RuntimeError(
            f"Internal error: corrected inertia invalid: {corrected_reason}"
        )

    origin_match, origin_tag = first_tag(block, "origin")
    origin_tag = set_attr(origin_tag, "xyz", new_origin_xyz)
    block = block[:origin_match.start()] + origin_tag + block[origin_match.end():]

    mass_match, mass_tag = first_tag(block, "mass")
    mass_tag = set_attr(mass_tag, "value", new_mass_value)
    block = block[:mass_match.start()] + mass_tag + block[mass_match.end():]

    inertia_match, inertia_tag = first_tag(block, "inertia")
    for key in INERTIA_KEYS:
        inertia_tag = set_attr(inertia_tag, key, f"{corrected_attrs[key]:.12g}")
    block = (
        block[:inertia_match.start()]
        + inertia_tag
        + block[inertia_match.end():]
    )

    return block, {
        "mode": mode,
        "old_origin": origin_xyz,
        "new_origin": new_origin_xyz,
        "old_mass": mass_value,
        "new_mass": new_mass_value,
        "old_eigenvalues": original_eig,
        "new_eigenvalues": corrected_eig,
        "old_reason": original_reason,
    }


def parse_tree(path: Path) -> ET.ElementTree:
    parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    return ET.parse(path, parser=parser)


def parent_joint_types(root: ET.Element) -> dict[str, str]:
    result: dict[str, str] = {}
    for joint in root.findall("joint"):
        child = joint.find("child")
        if child is None:
            continue
        child_name = child.attrib.get("link")
        if child_name:
            result[child_name] = joint.attrib.get("type", "")
    return result


def inertial_values(
    inertial: ET.Element,
) -> tuple[float, np.ndarray]:
    mass_element = inertial.find("mass")
    inertia_element = inertial.find("inertia")

    if mass_element is None or inertia_element is None:
        raise ValueError("inertial block is missing <mass> or <inertia>")

    mass = float(mass_element.attrib["value"])
    attrs = {key: inertia_element.attrib[key] for key in INERTIA_KEYS}
    return mass, inertia_matrix(attrs)


def strip_zero_inertials_from_fixed_links(path: Path) -> list[str]:
    """
    Remove explicit zero inertials only from links welded to their parent.

    A massless moving link is never silently modified.
    """
    tree = parse_tree(path)
    root = tree.getroot()
    parent_types = parent_joint_types(root)

    stripped: list[str] = []
    forbidden: list[tuple[str, str]] = []

    for link in root.findall("link"):
        inertial = link.find("inertial")
        if inertial is None:
            continue

        link_name = link.attrib.get("name", "<unnamed>")

        try:
            mass, matrix = inertial_values(inertial)
        except (KeyError, ValueError):
            continue

        zero_mass = abs(mass) <= ZERO_MASS_TOL
        zero_inertia = bool(np.max(np.abs(matrix)) <= ZERO_INERTIA_TOL)

        if not (zero_mass and zero_inertia):
            continue

        joint_type = parent_types.get(link_name)

        if joint_type == "fixed":
            link.remove(inertial)
            stripped.append(link_name)
        else:
            forbidden.append((link_name, joint_type or "<root/no-parent-joint>"))

    if forbidden:
        details = ", ".join(
            f"{name} via {joint_type}" for name, joint_type in forbidden
        )
        raise ValueError(
            "Found zero-mass links that are not attached through fixed joints: "
            + details
        )

    if stripped:
        try:
            ET.indent(tree, space="  ")
        except AttributeError:
            pass
        tree.write(path, encoding="utf-8", xml_declaration=True)

    return stripped


def repair_arm_base_inertia(path: Path) -> bool:
    """Fill in the missing inertia of the B2-to-Z1 mounting plate.

    Only an all-zero tensor is replaced.  This preserves a valid inertia if a
    future source URDF supplies one from CAD.
    """
    tree = parse_tree(path)
    root = tree.getroot()
    link = next((item for item in root.findall("link") if item.attrib.get("name") == "arm_base"), None)
    if link is None:
        return False

    inertial = link.find("inertial")
    if inertial is None:
        raise ValueError("arm_base is missing its inertial block")
    mass, matrix = inertial_values(inertial)
    if np.max(np.abs(matrix)) > ZERO_INERTIA_TOL:
        return False
    if mass <= 0.0:
        raise ValueError("arm_base has a non-positive mass")

    x, y, z = ARM_BASE_BOX_SIZE
    values = {
        "ixx": mass * (y * y + z * z) / 12.0,
        "ixy": 0.0,
        "ixz": 0.0,
        "iyy": mass * (x * x + z * z) / 12.0,
        "iyz": 0.0,
        "izz": mass * (x * x + y * y) / 12.0,
    }
    inertia = inertial.find("inertia")
    if inertia is None:
        raise ValueError("arm_base inertial block is missing <inertia>")
    for key, value in values.items():
        inertia.set(key, f"{value:.12g}")

    try:
        ET.indent(tree, space="  ")
    except AttributeError:
        pass
    tree.write(path, encoding="utf-8", xml_declaration=True)
    return True


def validate_all_inertias(path: Path) -> list[dict[str, object]]:
    tree = parse_tree(path)
    root = tree.getroot()
    parent_types = parent_joint_types(root)

    results: list[dict[str, object]] = []

    for link in root.findall("link"):
        link_name = link.attrib.get("name", "<unnamed>")
        inertial = link.find("inertial")

        if inertial is None:
            results.append(
                {
                    "link": link_name,
                    "valid": True,
                    "reason": "no explicit inertial (fixed/dummy or inferred)",
                    "eigenvalues": np.array([]),
                }
            )
            continue

        try:
            mass, matrix = inertial_values(inertial)
            eig, valid, reason = physical_status(matrix)

            if mass <= 0.0:
                valid = False
                reason = (
                    f"non-positive mass {mass}; "
                    f"parent joint={parent_types.get(link_name, '<none>')}"
                )
        except (KeyError, ValueError) as exc:
            valid = False
            reason = f"parse error: {exc}"
            eig = np.array([np.nan, np.nan, np.nan])

        results.append(
            {
                "link": link_name,
                "valid": valid,
                "reason": reason,
                "eigenvalues": eig,
            }
        )

    return results


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Patch and validate wb-mpc-locoman's B2+Z1 URDF."
    )
    parser.add_argument("source", type=Path, help="Source b2_z1.urdf")
    parser.add_argument("output", type=Path, help="Corrected output URDF")
    parser.add_argument(
        "--mode",
        choices=("paper-minimal", "unitree-official-base"),
        default="paper-minimal",
    )
    parser.add_argument(
        "--keep-zero-fixed-inertials",
        action="store_true",
        help=(
            "Do not remove zero inertial blocks from massless links connected "
            "through fixed joints. Not recommended for MuJoCo import."
        ),
    )
    parser.add_argument(
        "--backup",
        action="store_true",
        help="Create SOURCE.bak if source and output are the same file.",
    )
    args = parser.parse_args()

    source = args.source.expanduser().resolve()
    output = args.output.expanduser().resolve()

    if not source.is_file():
        print(f"ERROR: source file does not exist: {source}", file=sys.stderr)
        return 2

    if source == output and args.backup:
        backup = source.with_suffix(source.suffix + ".bak")
        shutil.copy2(source, backup)
        print(f"Backup written: {backup}")

    text = source.read_text(encoding="utf-8")
    block_match, old_block = find_base_inertia_block(text)
    new_block, report = patch_base_block(old_block, args.mode)

    patched = text[:block_match.start()] + new_block + text[block_match.end():]
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(patched, encoding="utf-8")

    ET.parse(output)

    arm_base_repaired = repair_arm_base_inertia(output)

    stripped: list[str] = []
    if not args.keep_zero_fixed_inertials:
        stripped = strip_zero_inertials_from_fixed_links(output)

    print(f"Mode:          {report['mode']}")
    print(f"Source:        {source}")
    print(f"Output:        {output}")
    print(f"Base origin:   {report['old_origin']} -> {report['new_origin']}")
    print(f"Base mass:     {report['old_mass']} -> {report['new_mass']}")
    print(f"Old moments:   {np.asarray(report['old_eigenvalues'])}")
    print(f"Old status:    {report['old_reason']}")
    print(f"New moments:   {np.asarray(report['new_eigenvalues'])}")
    print("New status:    valid")

    if stripped:
        print("\nRemoved zero inertial blocks from fixed dummy links:")
        for name in stripped:
            print(f"  {name}")

    if arm_base_repaired:
        print(
            "\nRepaired arm_base inertia from its 0.205 x 0.110 x 0.015 m "
            "mounting-plate geometry."
        )

    invalid = [
        result
        for result in validate_all_inertias(output)
        if not bool(result["valid"])
    ]

    if invalid:
        print("\nInvalid or unparsable dynamic inertias remain:")
        for result in invalid:
            print(
                f"  {result['link']}: {result['reason']}; "
                f"moments={result['eigenvalues']}"
            )
        return 1

    print("\nAll explicit dynamic-link inertia tensors pass the checks.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
