"""Offline checks for the two serializations of the SCOUT MINI + PiPER-H."""

import json
import math
from pathlib import Path
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

from deploy.sim_models.generate_mobile_manip_models import generate_mjcf, generate_urdf, main


def vector(element, key):
    return tuple(map(float, element.attrib[key].split()))


class SimModelTests(unittest.TestCase):
    def setUp(self):
        self.urdf = ET.fromstring(generate_urdf())
        self.mjcf = ET.fromstring(generate_mjcf())

    def test_tree_and_scene(self):
        self.assertEqual(self.urdf.tag, "robot")
        self.assertEqual(self.mjcf.tag, "mujoco")
        self.assertEqual(self.mjcf.find("compiler").get("angle"), "radian")
        self.assertEqual(self.mjcf.find("compiler").get("eulerseq"), "XYZ")
        world = self.mjcf.find("worldbody")
        self.assertIsNotNone(world.find("light"))
        self.assertIsNotNone(world.find("geom[@type='plane']"))
        base = world.find("body[@name='base_link']")
        self.assertIsNotNone(base.find("freejoint"))
        self.assertEqual(len(world.findall(".//freejoint")), 1)
        mount = self.urdf.find("joint[@type='fixed']")
        self.assertEqual(mount.find("parent").get("link"), "base_link")
        self.assertEqual(mount.find("child").get("link"), "mount_link")
        self.assertEqual(vector(mount.find("origin"), "xyz")[0], 0.16)
        self.assertEqual(vector(base.find("body[@name='mount_link']"), "pos")[0], 0.16)

        links = {link.get("name") for link in self.urdf.findall("link")}
        self.assertEqual(len(links), 14)
        self.assertEqual(len(self.urdf.findall("joint")), len(links) - 1)
        self.assertEqual({b.get("name") for b in world.iter("body")}, links)
        for joint in self.urdf.findall("joint"):
            child = joint.find("child").get("link")
            parent = joint.find("parent").get("link")
            body = base.find(f".//body[@name='{child}']")
            self.assertIn(body, world.find(f".//body[@name='{parent}']").findall("body"))
            self.assertEqual(vector(joint.find("origin"), "xyz"), vector(body, "pos"))
            self.assertEqual(vector(joint.find("origin"), "rpy"), vector(body, "euler"))
            if joint.get("type") != "fixed":
                self.assertEqual(body.find("joint").get("name"), joint.get("name"))
                self.assertEqual(vector(joint.find("axis"), "xyz"), vector(body.find("joint"), "axis"))

    def test_both_wheel_sets_and_inertias(self):
        for wheels in ("mecanum", "standard"):
            with self.subTest(wheels=wheels):
                urdf = ET.fromstring(generate_urdf(wheels=wheels))
                mjcf = ET.fromstring(generate_mjcf(wheels=wheels))
                wheel_joints = urdf.findall("joint[@type='continuous']")
                self.assertEqual(len(wheel_joints), 4)
                self.assertEqual({j.get("name") for j in wheel_joints},
                                 {a.get("joint") for a in mjcf.findall("actuator/velocity")})
                for joint in wheel_joints:
                    name = joint.find("child").get("link")
                    link = urdf.find(f"link[@name='{name}']")
                    self.assertEqual(len(link.findall("visual")), 13 if wheels == "mecanum" else 1)
                    radius = float(link.find("collision/geometry/cylinder").get("radius"))
                    self.assertEqual(radius, vector(mjcf.find("worldbody/body"), "pos")[2])
                for link in urdf.findall("link"):
                    body = mjcf.find(f".//body[@name='{link.get('name')}']")
                    self.assertIsNotNone(link.find("visual/geometry/*"))
                    self.assertIsNotNone(link.find("collision/geometry/*"))
                    self.assertIsNotNone(body.find("geom"))
                    mass = float(link.find("inertial/mass").get("value"))
                    inertia = link.find("inertial/inertia")
                    moments = tuple(float(inertia.get(k)) for k in ("ixx", "iyy", "izz"))
                    self.assertTrue(all(0 < n < math.inf for n in (mass, *moments)))
                    self.assertLess(2 * max(moments), sum(moments))
                    self.assertEqual(mass, float(body.find("inertial").get("mass")))
                    self.assertEqual(moments, vector(body.find("inertial"), "diaginertia"))

    def check_limits(self, name, bounds, urdf_type, mjcf_type):
        joint = self.urdf.find(f"joint[@name='{name}']")
        self.assertEqual(joint.get("type"), urdf_type)
        limit = joint.find("limit")
        self.assertEqual(tuple(float(limit.get(k)) for k in ("lower", "upper")), bounds)
        for attr in ("effort", "velocity"):
            self.assertGreater(float(limit.get(attr)), 0)
        hinge = self.mjcf.find(f".//joint[@name='{name}']")
        self.assertEqual(hinge.get("type"), mjcf_type)
        self.assertEqual(hinge.get("limited"), "true")
        self.assertEqual(vector(hinge, "range"), bounds)
        drive = self.mjcf.find(f"actuator/position[@joint='{name}']")
        self.assertEqual(drive.get("ctrllimited"), "true")
        self.assertEqual(vector(drive, "ctrlrange"), bounds)

    def test_piper_h_limits(self):
        limits = ((-154, 154), (0, 195), (-175, 0), (-127, 127), (-90, 90), (-170, 170))
        self.assertEqual(len(self.urdf.findall("joint[@type='revolute']")), 6)
        parent = "mount_link"
        for i, angles in enumerate(limits, 1):
            name = f"piper_j{i}"
            self.check_limits(name, tuple(map(math.radians, angles)), "revolute", "hinge")
            joint = self.urdf.find(f"joint[@name='{name}']")
            self.assertEqual(joint.find("parent").get("link"), parent)
            parent = joint.find("child").get("link")

    def test_inner_finger_gap(self):
        opening = 0
        for side, sign in (("left", 1), ("right", -1)):
            name = f"gripper_{side}"
            self.check_limits(name, (0, 0.05), "prismatic", "slide")
            joint = self.urdf.find(f"joint[@name='{name}']")
            self.assertEqual(vector(joint.find("axis"), "xyz"), (0, sign, 0))
            center = vector(joint.find("origin"), "xyz")[1]
            box = self.urdf.find(f"link[@name='{name}_link']/collision/geometry/box")
            half = vector(box, "size")[1] / 2
            self.assertEqual(sign * center - half, 0)
            geom = self.mjcf.find(f".//body[@name='{name}_link']/geom")
            self.assertEqual(vector(geom, "size")[1], half)
            opening += float(joint.find("limit").get("upper"))
        self.assertEqual(opening * 1000, 100)

    def test_gripper_mass(self):
        for mass in (0.60, 0.85):
            urdf = ET.fromstring(generate_urdf(gripper_mass_kg=mass))
            mjcf = ET.fromstring(generate_mjcf(gripper_mass_kg=mass))
            parts = ("piper_link6", "gripper_left_link", "gripper_right_link")
            self.assertAlmostEqual(sum(float(urdf.find(f"link[@name='{n}']/inertial/mass").get("value"))
                                       for n in parts), mass)
            self.assertAlmostEqual(sum(float(mjcf.find(f".//body[@name='{n}']/inertial").get("mass"))
                                       for n in parts), mass)

    def test_reject_invalid_options(self):
        for generate in (generate_mjcf, generate_urdf):
            with self.assertRaises(ValueError):
                generate(wheels="unknown")
            for mass in (0, -1, math.inf, math.nan):
                with self.assertRaises(ValueError):
                    generate(gripper_mass_kg=mass)

    def test_cli_export(self):
        # Capture all three outputs without touching the user's export directory.
        out = Path("/tmp/agilex_models")
        with patch.object(Path, "mkdir", autospec=True) as mkdir, \
                patch.object(Path, "write_text", autospec=True) as write:
            main(["--out-dir", str(out), "--wheels", "standard", "--gripper-mass-kg", "0.7"])
        mkdir.assert_called_once_with(out, parents=True, exist_ok=True)
        self.assertEqual(write.call_count, 3)
        files = {call.args[0]: call.args[1] for call in write.call_args_list}
        manifest = json.loads(files[out / "manifest.json"])
        self.assertEqual(manifest["wheels"], "standard")
        self.assertEqual(manifest["gripper_mass_kg"], 0.7)
        self.assertEqual(manifest["fidelity"], "approximate_for_sim_not_cad")
        for key, suffix, generate in (("urdf", ".urdf", generate_urdf),
                                      ("mjcf", ".mjcf.xml", generate_mjcf)):
            filename = manifest["files"][key]
            self.assertTrue(filename.endswith(suffix))
            content = files[out / filename]
            self.assertIn(manifest["fidelity"], content)
            self.assertEqual(content, generate(wheels="standard", gripper_mass_kg=0.7))
            ET.fromstring(content)


if __name__ == "__main__":
    unittest.main()
