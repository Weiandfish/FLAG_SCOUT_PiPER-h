"""Offline SCOUT MINI + PiPER-H primitive models. No SDK or hardware access."""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
from math import cos, isfinite, pi, radians, sin
from pathlib import Path
import xml.etree.ElementTree as ET


MODEL = "scout_mini_piper_h"
FIDELITY = "approximate_for_sim_not_cad"
WHEELS = ("mecanum", "standard")
RADIUS = 0.105
MOUNT_X = 0.16
LIMITS_DEG = ((-154, 154), (0, 195), (-175, 0), (-127, 127), (-90, 90), (-170, 170))
ZERO = (0, 0, 0)
AXLE_RPY = (-pi / 2, 0, 0)
COLORS = {
    "shell": "0.11 0.17 0.23 1",
    "rubber": "0.05 0.06 0.07 1",
    "aluminum": "0.68 0.72 0.76 1",
    "arm": "0.86 0.88 0.91 1",
    "trim": "0.95 0.40 0.09 1",
}


@dataclass(frozen=True)
class Link:
    name: str
    parent: str
    joint: str
    kind: str
    xyz: tuple
    mass: float
    size: tuple  # Full box dimensions or (radius, full cylinder length).
    color: str
    center: tuple = ZERO
    rpy: tuple = ZERO
    axis: tuple = (0, 0, 1)
    limits: tuple = ()
    effort: float = 0
    velocity: float = 0

    @property
    def shape_rpy(self):
        return AXLE_RPY if self.kind == "continuous" else ZERO

    def inertia(self):
        """Principal moments at the center of the uniform collision solid."""
        if len(self.size) == 2:
            r, length = self.size
            transverse = self.mass * (3 * r**2 + length**2) / 12
            return transverse, transverse, self.mass * r**2 / 2
        x, y, z = self.size
        return tuple(self.mass * s / 12 for s in (y*y + z*z, x*x + z*z, x*x + y*y))


def _links(wheels, gripper_mass_kg):
    if wheels not in WHEELS:
        raise ValueError(f"wheels must be one of {WHEELS}")
    if not isfinite(gripper_mass_kg) or gripper_mass_kg <= 0:
        raise ValueError("gripper_mass_kg must be finite and positive")

    # base_link sits at axle height. The bracket frame is on its top surface.
    yield Link("base_link", "", "", "free", (0, 0, RADIUS), 16.0,
               (0.55, 0.336, 0.14), "shell", (0, 0, 0.035))
    for end, x in (("front", 0.16), ("rear", -0.16)):
        for side, y in (("left", 0.235), ("right", -0.235)):
            name = f"wheel_{end}_{side}"
            width = 0.082 if wheels == "mecanum" else 0.10
            yield Link(name + "_link", "base_link", name, "continuous", (x, y, 0),
                       1.0, (RADIUS, width), "rubber", axis=(0, 1, 0), effort=12, velocity=25)
    yield Link("mount_link", "base_link", "mount_joint", "fixed", (MOUNT_X, 0, 0.185),
               1.2, (0.19, 0.26, 0.08), "aluminum", (0, 0, -0.04))

    # Equivalent to robot_studio/kinematics.py modified DH, with origins shifted
    # along J1, J4 and J6 axes to put each frame at the start of its solid.
    # Rx(-90) Rz(-172) = Rz(180) Ry(-8) Rx(90) in fixed-axis URDF RPY.
    # xyz, rpy, mass, size, center, material
    arm = (
        (ZERO, ZERO, 1.1, (0.048, 0.123), (0, 0, 0.0615), "shell"),
        ((0, 0, 0.123), (pi/2, radians(-8), pi), 1.0,
         (0.285, 0.043, 0.038), (0.1425, 0, -0.03), "arm"),
        ((0.285, 0, 0), (0, 0, radians(-103)), 0.7,
         (0.036, 0.108), (-0.011, 0, 0), "trim"),
        ((-0.022, 0, 0), (pi/2, 0, 0), 0.85,
         (0.04, 0.036, 0.25), (0, 0.022, 0.125), "arm"),
        ((0, 0, 0.25), (-pi/2, 0, 0), 0.55, (0.026, 0.08), ZERO, "shell"),
        (ZERO, (pi/2, 0, 0), 0.8 * gripper_mass_kg,
         (0.042, 0.122, 0.025), (0, 0, 0.0385), "trim"),
    )
    parent = "mount_link"
    for i, (xyz, rpy, mass, size, center, color) in enumerate(arm, 1):
        name = f"piper_link{i}"
        yield Link(name, parent, f"piper_j{i}", "revolute", xyz, mass, size, color,
                   center, rpy, limits=tuple(map(radians, LIMITS_DEG[i-1])),
                   effort=20 if i <= 3 else 6, velocity=radians((180, 195, 180, 225, 225, 225)[i-1]))
        parent = name
    for side, sign in (("left", 1), ("right", -1)):
        name = f"gripper_{side}"
        yield Link(name + "_link", parent, name, "prismatic", (0, sign * 0.005, 0.051),
                   0.1 * gripper_mass_kg, (0.026, 0.010, 0.04), "rubber", (0, 0, 0.02),
                   axis=(0, sign, 0), limits=(0, 0.05), effort=30, velocity=0.1)


def _visuals(link, wheels):
    if link.kind != "continuous" or wheels == "standard":
        yield link.size, link.center, link.shape_rpy, link.color
        return
    # Alternate roller handedness across the two diagonals. Contact uses
    # the smooth outer envelope, without additional passive roller joints.
    yield (0.075, 0.07), ZERO, AXLE_RPY, "aluminum"
    x, y, _ = link.xyz
    tilt = pi / 4 if x * y > 0 else -pi / 4
    for i in range(12):
        angle = i * pi / 6
        pos = (0.088 * sin(angle), 0, 0.088 * cos(angle))
        yield (0.017, 0.08), pos, (tilt, angle + pi/2, 0), "rubber"


def _vec(values):
    return " ".join(map(str, values))


def _xml(root):
    ET.indent(root)
    return ET.tostring(root, encoding="unicode") + "\n"


def _urdf_shape(link, tag, size, xyz, rpy, color=None):
    element = ET.SubElement(link, tag)
    ET.SubElement(element, "origin", xyz=_vec(xyz), rpy=_vec(rpy))
    geometry = ET.SubElement(element, "geometry")
    if len(size) == 2:
        ET.SubElement(geometry, "cylinder", radius=str(size[0]), length=str(size[1]))
    else:
        ET.SubElement(geometry, "box", size=_vec(size))
    if color:
        ET.SubElement(element, "material", name=color)


def generate_urdf(*, wheels="mecanum", gripper_mass_kg=0.60) -> str:
    """Build a standalone URDF rooted at base_link."""
    root = ET.Element("robot", name=f"{MODEL}_{wheels}")
    root.append(ET.Comment(FIDELITY))
    for name, rgba in COLORS.items():
        ET.SubElement(ET.SubElement(root, "material", name=name), "color", rgba=rgba)
    for part in _links(wheels, gripper_mass_kg):
        link = ET.SubElement(root, "link", name=part.name)
        inertia = ET.SubElement(link, "inertial")
        ET.SubElement(inertia, "origin", xyz=_vec(part.center), rpy=_vec(part.shape_rpy))
        ET.SubElement(inertia, "mass", value=str(part.mass))
        xx, yy, zz = map(str, part.inertia())
        ET.SubElement(inertia, "inertia", ixx=xx, iyy=yy, izz=zz, ixy="0", ixz="0", iyz="0")
        for visual in _visuals(part, wheels):
            _urdf_shape(link, "visual", *visual)
        _urdf_shape(link, "collision", part.size, part.center, part.shape_rpy)
        if not part.parent:
            continue
        joint = ET.SubElement(root, "joint", name=part.joint, type=part.kind)
        ET.SubElement(joint, "parent", link=part.parent)
        ET.SubElement(joint, "child", link=part.name)
        ET.SubElement(joint, "origin", xyz=_vec(part.xyz), rpy=_vec(part.rpy))
        if part.kind != "fixed":
            ET.SubElement(joint, "axis", xyz=_vec(part.axis))
            limit = ET.SubElement(joint, "limit", effort=str(part.effort), velocity=str(part.velocity))
            if part.limits:
                limit.set("lower", str(part.limits[0]))
                limit.set("upper", str(part.limits[1]))
    return _xml(root)


def _mj_geom(body, size, pos, rpy, color=None, **attrs):
    cylinder = len(size) == 2
    half = (size[0], size[1]/2) if cylinder else tuple(v/2 for v in size)
    ET.SubElement(body, "geom", type="cylinder" if cylinder else "box", size=_vec(half),
                  pos=_vec(pos), euler=_vec(rpy), rgba=COLORS[color] if color else "0 0 0 0", **attrs)


def _mj_drive(body, actuators, part):
    slide = part.kind == "prismatic"
    joint = ET.SubElement(body, "joint", name=part.joint, type="slide" if slide else "hinge",
                          axis=_vec(part.axis), armature="0.01")
    drive = dict(name=part.joint + "_drive", joint=part.joint, ctrllimited="true",
                 forcelimited="true", forcerange=_vec((-part.effort, part.effort)))
    if part.kind == "continuous":
        joint.set("limited", "false")
        ET.SubElement(actuators, "velocity", kv="2",
                      ctrlrange=_vec((-part.velocity, part.velocity)), **drive)
    else:
        bounds = _vec(part.limits)
        joint.set("limited", "true")
        joint.set("range", bounds)
        joint.set("damping", "12" if slide else "4")
        ET.SubElement(actuators, "position", kp="1000" if slide else "120",
                      ctrlrange=bounds, **drive)


def generate_mjcf(*, wheels="mecanum", gripper_mass_kg=0.60) -> str:
    """Build an MJCF scene with a floating base and twelve drives."""
    root = ET.Element("mujoco", model=f"{MODEL}_{wheels}")
    root.append(ET.Comment(FIDELITY))
    ET.SubElement(root, "compiler", angle="radian", eulerseq="XYZ", inertiafromgeom="false")
    world = ET.SubElement(root, "worldbody")
    ET.SubElement(world, "light", pos="0 -1 3", dir="0 0.3 -1")
    ET.SubElement(world, "geom", name="ground", type="plane", size="4 4 0.1",
                  rgba="0.38 0.43 0.48 1")
    actuators = ET.SubElement(root, "actuator")
    bodies = {"": world}
    for part in _links(wheels, gripper_mass_kg):
        body = ET.SubElement(bodies[part.parent], "body", name=part.name,
                             pos=_vec(part.xyz), euler=_vec(part.rpy))
        bodies[part.name] = body
        ET.SubElement(body, "inertial", pos=_vec(part.center), euler=_vec(part.shape_rpy),
                      mass=str(part.mass), diaginertia=_vec(part.inertia()))
        if part.kind == "free":
            ET.SubElement(body, "freejoint", name="base_free")
        elif part.kind != "fixed":
            _mj_drive(body, actuators, part)
        if part.kind == "continuous" and wheels == "mecanum":
            _mj_geom(body, part.size, part.center, part.shape_rpy, group="3")
            for visual in _visuals(part, wheels):
                _mj_geom(body, *visual, contype="0", conaffinity="0")
        else:
            _mj_geom(body, part.size, part.center, part.shape_rpy, part.color)
    return _xml(root)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", type=Path, required=True)
    parser.add_argument("--wheels", choices=WHEELS, default="mecanum")
    parser.add_argument("--gripper-mass-kg", type=float, default=0.60)
    args = parser.parse_args(argv)
    options = dict(wheels=args.wheels, gripper_mass_kg=args.gripper_mass_kg)
    stem = f"{MODEL}_{args.wheels}"
    files = {"urdf": stem + ".urdf", "mjcf": stem + ".mjcf.xml"}
    manifest = dict(model=stem, fidelity=FIDELITY, files=files, mount_x_m=MOUNT_X,
                    joint_limits_deg=LIMITS_DEG, gripper_opening_m=0.10, **options)
    try:
        urdf = generate_urdf(**options)
        mjcf = generate_mjcf(**options)
    except ValueError as exc:
        parser.error(str(exc))
    args.out_dir.mkdir(parents=True, exist_ok=True)
    (args.out_dir / files["urdf"]).write_text(urdf, encoding="utf-8")
    (args.out_dir / files["mjcf"]).write_text(mjcf, encoding="utf-8")
    (args.out_dir / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
