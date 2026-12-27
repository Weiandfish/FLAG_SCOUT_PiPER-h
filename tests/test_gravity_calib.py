"""Offline calibration tests. JSON paths are backed by memory only."""
import io
import json
import math
import random
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from unittest.mock import patch

from deploy.robot_studio.gravity_calib import (
    fit_gravity_model, generate_calibration_poses, load_calibration, main, save_calibration,
)
from deploy.robot_studio.kinematics import PIPER_H_LIMITS_DEG, fk_piper_h


def torques(q, kind="trig_affine"):
    angles = list(map(math.radians, q))
    if kind == "affine":
        return [0.2 + 0.45*x for x in angles]
    if kind == "cubic":
        return [0.05 + 0.3*x - 0.2*x*x + 0.25*x**3 + 0.15*math.cos(x) for x in angles]
    _, b, c, d, e, _ = angles
    return [0.1 * math.cos(b), 1.3 * math.sin(b) + 0.7 * math.cos(b+c),
            math.sin(b+c) + 0.2 * math.cos(b+c+e), math.sin(d),
            math.sin(e) + 0.4 * math.sin(b+c+e), 0.2 * math.cos(d) - 0.3 * math.cos(e)]


def samples(poses, kind="trig_affine"):
    return [dict(joints_deg=q, torques_nm=torques(q, kind)) for q in poses]


class PoseTests(unittest.TestCase):
    def test_home_anchors_spread_and_clearance(self):
        poses = generate_calibration_poses()
        self.assertEqual(len(poses), 24)
        self.assertEqual(len(set(map(tuple, poses))), 24)
        self.assertEqual(poses, generate_calibration_poses(seed=42))
        self.assertNotEqual(poses, generate_calibration_poses(seed=43))
        self.assertEqual(poses[0], [0]*6)
        self.assertIn([0, 45, -45, 0, 0, 0], poses)
        self.assertEqual(generate_calibration_poses(1), [[0]*6])
        for q in poses[1:]:
            self.assertEqual(len(q), 6)
            self.assertTrue(all(lo < x < hi for x, (lo, hi) in zip(q, PIPER_H_LIMITS_DEG)))
            self.assertTrue(5 < q[1] < 85 and -95 < q[2] < -5 and -60 < q[4] < 60)
            self.assertGreaterEqual(fk_piper_h(q)["xyz_mm"][2], 150)
        for axis in zip(*poses[1:]):
            self.assertGreater(max(axis) - min(axis), 55)

    def test_custom_box_excludes_home_and_locks_axes(self):
        bounds = [(0, 0), (25, 40), (-65, -35), (-12, 12), (-20, 20), (3, 3)]
        poses = generate_calibration_poses(12, limits_deg=bounds)
        self.assertEqual(len(poses), 12)
        for q in poses:
            self.assertTrue(all(a <= x <= b for x, (a, b) in zip(q, bounds)))
        # This static pose has insufficient flange clearance despite valid angles.
        low = [(x, x) for x in (0, 80, -10, 0, 0, 0)]
        for bad in (low, bounds[:5], [(1, -1)] + bounds[1:], [(-180, 0)] + bounds[1:],
                    [(math.nan, 0)] + bounds[1:]):
            with self.assertRaises(ValueError):
                generate_calibration_poses(1, limits_deg=bad)
        for n in (0, -1, 2.5, True):
            with self.assertRaises(ValueError):
                generate_calibration_poses(n)


class RegressionTests(unittest.TestCase):
    def test_three_bases_on_unseen_poses(self):
        training = generate_calibration_poses(120)
        held_out = generate_calibration_poses(50, seed=19)[6:]
        for kind, width in (("affine", 7), ("trig_affine", 11), ("cubic", 35)):
            with self.subTest(kind=kind):
                model = fit_gravity_model(samples(training, kind), model_type=kind)
                self.assertEqual([len(w) for w in model.weights], [width]*6)
                self.assertLess(max(model.train_rmse_nm), 0.005)
                self.assertLess(max(model.cv_rmse_nm), 0.01)
                self.assertGreater(min(model.r2), 0.99)
                for q in held_out:
                    self.assertLess(math.dist(model.predict(q), torques(q, kind)), 0.025)

    def test_current_conversion_per_axis_and_scalar(self):
        poses = generate_calibration_poses()
        reference = fit_gravity_model(samples(poses))
        for kt in (0.5, [0.25, 0.5, 1, 2, 4, 8]):
            gains = kt if isinstance(kt, list) else [kt]*6
            rows = [dict(joints_deg=q, currents_a=[t/k for t, k in zip(torques(q), gains)],
                         kt_nm_per_a=kt) for q in poses]
            self.assertEqual(fit_gravity_model(rows).weights, reference.weights)

    def test_leave_one_out_independent_of_validation_target(self):
        # At q=0 only the affine intercept contributes. With lambda=1 the
        # full fit is 3/3, and the two held-out estimates are 2/2 and 1/2.
        rows = [dict(joints_deg=[0]*6, torques_nm=[y]*6) for y in (1, 2)]
        model = fit_gravity_model(rows, model_type="affine", ridge_lambda=1)
        self.assertEqual(model.predict([0]*6), [1.]*6)
        self.assertEqual(model.train_rmse_nm, [math.sqrt(0.5)]*6)
        self.assertEqual(model.cv_rmse_nm, [math.sqrt(1.125)]*6)
        self.assertEqual(model.r2, [-1.]*6)
        with self.assertRaises(ValueError):
            fit_gravity_model(rows, ridge_lambda=0)

    def test_noisy_measurements(self):
        rng = random.Random(9)
        rows = samples(generate_calibration_poses(150))
        for row in rows:
            row["torques_nm"] = [t + rng.gauss(0, 0.04) for t in row["torques_nm"]]
        model = fit_gravity_model(rows)
        self.assertTrue(all(0.025 < x < 0.06 for x in model.cv_rmse_nm))
        unseen = generate_calibration_poses(80, seed=81)[6:]
        mse = sum(math.dist(model.predict(q), torques(q))**2 for q in unseen) / (6 * len(unseen))
        self.assertLess(math.sqrt(mse), 0.02)

    def test_cap_both_signs_and_metrics(self):
        rows = [dict(joints_deg=q, torques_nm=[100, -100]*3) for q in generate_calibration_poses()]
        model = fit_gravity_model(rows)
        self.assertEqual(model.max_abs_torque_nm, 3.5)
        self.assertEqual(model.predict([0]*6), [3.5, -3.5]*3)
        self.assertEqual(model.train_rmse_nm, [96.5]*6)
        model.max_abs_torque_nm = 50
        self.assertEqual(model.predict([0]*6), [3.5, -3.5]*3)
        model.max_abs_torque_nm = 1.25
        self.assertEqual(model.predict([0]*6), [1.25, -1.25]*3)

    def test_invalid_samples_parameters_and_predictions(self):
        rows = samples(generate_calibration_poses())
        model = fit_gravity_model(rows)
        for bad in (math.nan, math.inf, -math.inf):
            vector = [bad] + [0.]*5  # J1 is unused by the default trig basis.
            with self.assertRaises(ValueError):
                model.predict(vector)
            for invalid in (dict(joints_deg=vector, torques_nm=[0]*6),
                            dict(joints_deg=[0]*6, torques_nm=vector),
                            dict(joints_deg=[0]*6, currents_a=vector, kt_nm_per_a=1),
                            dict(joints_deg=[0]*6, currents_a=[1]*6, kt_nm_per_a=bad)):
                with self.assertRaises(ValueError):
                    fit_gravity_model(rows + [invalid])
        for invalid in ([], rows[:1], rows + [{}], rows + [dict(joints_deg=[0]*6, currents_a=[1]*6)]):
            with self.assertRaises(ValueError):
                fit_gravity_model(invalid)
        for options in (dict(model_type="bad"), dict(ridge_lambda=-1), dict(ridge_lambda=math.nan)):
            with self.assertRaises(ValueError):
                fit_gravity_model(rows, **options)
        model.weights[0][0] = math.nan
        with self.assertRaises(ValueError):
            model.predict([0]*6)

    def test_json_roundtrip_and_reject_corruption(self):
        model = fit_gravity_model(samples(generate_calibration_poses()))
        with patch.object(Path, "write_text", autospec=True) as write:
            save_calibration(model, "offline.json")
        path, raw = write.call_args.args
        self.assertEqual(path, Path("offline.json"))
        data = json.loads(raw)
        self.assertEqual(data["schema_version"], 1)
        self.assertTrue(data["calibrated_at"])
        with patch.object(Path, "read_text", return_value=raw):
            loaded = load_calibration(path)
        self.assertEqual(model, loaded)
        self.assertEqual(model.predict([0]*6), loaded.predict([0]*6))
        for change in (dict(schema_version=2), dict(max_abs_torque_nm=4), dict(weights=[[0]]*6),
                       dict(cv_rmse_nm=[math.nan]*6), dict(calibrated_at="invalid")):
            with patch.object(Path, "read_text", return_value=json.dumps({**data, **change})):
                with self.assertRaises(ValueError):
                    load_calibration(path)

    def test_demo_cli(self):
        output = io.StringIO()
        with redirect_stdout(output):
            main(["--demo-fit", "--predict", *(["0"]*6)])
        report = output.getvalue()
        self.assertIn("CV RMSE", report)
        self.assertIn("Predicted torque", report)
        for j in range(1, 7):
            self.assertIn(f"J{j} ", report)

    def test_cli_fit_save_load_predict(self):
        rows = samples(generate_calibration_poses())
        for row in rows:
            row["torque_nm"] = row.pop("torques_nm")
        files = {Path("samples.json"): json.dumps(rows)}
        output = io.StringIO()
        with patch.object(Path, "read_text", lambda p, **kw: files[p]), \
                patch.object(Path, "write_text", lambda p, data, **kw: files.update({p: data})), \
                redirect_stdout(output):
            predict = ["--predict", "10", "45", "-42", "20", "3", "1"]
            main(["--fit", "samples.json", "--save", "model.json", *predict])
            first = output.getvalue()
            main(["--load", "model.json", *predict])
        self.assertIn("Predicted torque", first)
        self.assertEqual(output.getvalue(), first + first)


if __name__ == "__main__":
    unittest.main()
