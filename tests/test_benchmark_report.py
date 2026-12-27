"""Offline regression tests for the two real recordings and four SVGs."""
import json
import math
from pathlib import Path
import socket
import unittest
import xml.etree.ElementTree as ET

from deploy import generate_benchmark_report as bench


class BenchmarkReportTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.has_raw_bags = all((bench.RECORDINGS / name).exists() for name in bench.BAGS)
        if cls.has_raw_bags:
            cls.report, cls.plots = bench.build()
        else:
            cls.report = json.loads((bench.LIVE / "system_id_crossval_20261227.json").read_text(encoding="utf-8"))
            cls.plots = {
                name: (bench.LIVE / "plots" / name).read_text(encoding="utf-8")
                for name in (
                    "piper_ee_step_comparison.svg",
                    "piper_mit_presets.svg",
                    "piper_drag_residual_fit.svg",
                    "scout_mini_4dir_response.svg",
                )
            }
        cls.bags = cls.report["recordings"]

    def test_per_axis_selection(self):
        for label, count, active, slow, fast in (
            ("A", 3933, 2097, [1664, 1347, 1216], [69, 348, 586, 259, 799, 1]),
            ("B", 745, 273, [212, 198, 213], [45, 55, 67, 20, 49, 0]),
        ):
            bag = self.bags[label]
            self.assertEqual((bag["frames"], bag["drag_active"]), (count, active))
            self.assertEqual([bag["quasi_static"][j]["n"] for j in ("J2", "J3", "J5")], slow)
            self.assertEqual([bag["dynamic"][f"J{i}"]["n"] for i in range(1, 7)], fast)
        rows = [bench.Sample(v, 0, 0, 0, 0, 0, 0) for v in (-.16, -.15, -.08, .079, .08, .15)]
        self.assertEqual([s.dq for s in bench.slow_samples(rows)], [.079])
        self.assertEqual(bench.dynamic_stats(rows, None)["n"], 1)

    def test_ols_and_residuals(self):
        self.assertEqual(bench.fit([-1, 0, 1], [-1, 2, 5]),
                         {"slope": 3, "intercept": 2, "r2": 1})
        self.assertIsNone(bench.fit([1, 1], [0, 1])["slope"])
        self.assertIsNone(bench.fit([1, 2], [3, 3])["r2"])
        e = bench.errors([-3, 1])
        self.assertEqual(e["mean_nm"], -1)
        self.assertAlmostEqual(e["p95_abs_nm"], 2.9)
        self.assertAlmostEqual(e["rmse_nm"], math.sqrt(5))
        for label, slopes in (("A", (4.12366, 4.69927, 1.60920)),
                              ("B", (4.12048, 4.74538, 1.59315))):
            for j, k in zip(("J2", "J3", "J5"), slopes):
                m = self.bags[label]["quasi_static"][j]
                self.assertAlmostEqual(m["Kt_eff_nm_per_a"], k, places=5)
                self.assertGreater(m["r2"], .95)
                self.assertTrue(math.isfinite(m["intercept_nm"]))
                self.assertEqual(m["positive_gain_only"]["n"] + m["zero_grav_gain_n"], m["n"])
                for name in ("ff_minus_old", "kt_current_minus_old"):
                    self.assertEqual(m[name]["n"], m["n"])
                    self.assertGreater(m[name]["rmse_nm"], abs(m[name]["mean_nm"]))
                    self.assertGreater(m[name]["p95_abs_nm"], 0)

    def test_bidirectional_holdout_and_payload_replay(self):
        for train, test in (("A", "B"), ("B", "A")):
            cv = self.report["cross_validation"][f"{train}_to_{test}"]
            for j, scale in zip(("J2", "J3", "J5"), (2.05, 1.65, 1.85)):
                m = self.bags[test]["quasi_static"][j]
                self.assertEqual(cv[j]["n"], m["n"])
                self.assertGreater(cv[j]["r2"], .95)
                replay = m["unit_gain_no_friction"]
                self.assertAlmostEqual(replay["scale_through_origin"],
                                       scale if test == "B" else 1, delta=.01)
                self.assertGreater(replay["ff_minus_scaled_gains"]["rmse_nm"], 0)
        self.assertAlmostEqual(self.report["cross_validation"]["A_to_B"]["J2"]["rmse_nm"], .172925, places=6)
        self.assertAlmostEqual(self.report["cross_validation"]["B_to_A"]["J2"]["rmse_nm"], .070171, places=6)

    def test_damping_with_ff_as_covariate(self):
        rows = [bench.Sample(v, 2*t-3*v+4, t, 0, 0, 1, 0)
                for v, t in ((-1, 1), (1, 2), (2, 0), (3, 4))]
        result = bench.dynamic_stats(rows, 2)
        self.assertAlmostEqual(result["b_eff_nm_s_per_rad"], 6)
        for bag in self.bags.values():
            dyn = bag["dynamic"]
            self.assertIsNone(dyn["J6"]["b_eff_a_s_per_rad"])
            for i in range(1, 6):
                self.assertGreater(dyn[f"J{i}"]["b_eff_a_s_per_rad"], 0)
        self.assertLess(self.bags["B"]["dynamic"]["J3"]["partial_r2"], .05)

    def test_standalone_svg_and_privacy(self):
        private = ["/Users/", "/home/", "file:", "localhost", "robot_studio", "studio_2026",
                   Path.home().name, bench.ROOT.name, socket.gethostname().split(".")[0]]
        if self.has_raw_bags:
            with (bench.RECORDINGS / bench.BAGS[0]).open(encoding="utf-8") as stream:
                private.append(json.loads(next(stream))["arms"]["arm_0"]["serial"])
        self.assertEqual(len(self.plots), 4)
        for name, svg in self.plots.items():
            with self.subTest(name=name):
                root = ET.fromstring(svg)
                self.assertEqual(root.tag, "{http://www.w3.org/2000/svg}svg")
                for element in root.iter():
                    self.assertIn(element.tag.split("}")[-1],
                                  ("svg", "g", "title", "desc", "rect", "text", "circle", "line"))
                for expected in ("[REAL HARDWARE]", "2026-12-27", "#0d1117", "#161b22"):
                    self.assertIn(expected, svg)
                for token in private:
                    if len(token) >= 4:
                        self.assertNotIn(token.casefold(), svg.casefold())
                self.assertNotRegex(svg, r"(?i)href=|url\(|<!--|<!doctype|\b(?:nan|inf)\b")
                # Generated SVGs are ignored in a clean checkout.
                saved = bench.LIVE / "plots" / name
                if saved.exists():
                    self.assertEqual(svg, saved.read_text(encoding="utf-8"))

    def test_published_values(self):
        ee = self.plots["piper_ee_step_comparison.svg"]
        for label in ("MOVE_P 60% ★", "MOVE_L 50% ★", "226.5", "479.0", "0.355", "2.870"):
            self.assertIn(label, ee)
        mit = self.plots["piper_mit_presets.svg"]
        self.assertEqual(mit.count("无时间记录"), 2)
        for label in ("balanced ★", "-0.352", "+1.543", "0.48", "2.585"):
            self.assertIn(label, mit)
        scout = self.plots["scout_mini_4dir_response.svg"]
        for label in ("27.8 V", "err=0x0000", "vy=0", "-0.100", "0.116", "0.292"):
            self.assertIn(label, scout)
        scatter = self.plots["piper_drag_residual_fit.svg"]
        self.assertEqual(scatter.count("R²"), 6)
        points = ET.fromstring(scatter).findall(".//{*}circle[@r='3.8']")
        for offset in (44, 500, 956):
            count = sum(offset < float(p.get("cx")) < offset+440 for p in points)
            self.assertTrue(0 < count <= 200)
        actual = json.loads(json.dumps(self.report, allow_nan=False))
        self.assertEqual(actual["effective_multiplier"], [1., 2.05, 1.5675, 1., 2.035, 1.])


if __name__ == "__main__":
    unittest.main()
