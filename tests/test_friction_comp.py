"""Offline PiPER-H friction checks using synthetic velocities and torques only."""
import math
import unittest
from dataclasses import replace

from deploy.robot_studio.friction_comp import (
    FrictionCompensator,
    combine_feedforward,
    default_piper_h_friction_params,
)


def sample(joint, speed, torque):
    return {"joint_idx": joint, "dq_rad_s": speed, "residual_torque_nm": torque}


class FrictionTests(unittest.TestCase):
    def setUp(self):
        self.params = default_piper_h_friction_params()
        self.comp = FrictionCompensator(self.params)

    def test_disabled_by_default(self):
        self.assertEqual(self.params.source, "uncalibrated_default")
        speeds = [-100, -0.7, -0.01, 0, 0.02, 1]
        self.assertEqual(FrictionCompensator().compute(speeds), [0.0] * 6)
        self.assertEqual(self.comp.compute(speeds, gain=0), [0.0] * 6)

    def test_sign_symmetry_and_clipping_after_gain(self):
        for speed in (0.0101, 0.015, 0.02, 0.1, 1.0, 100, 1e308):
            pos = self.comp.compute([speed] * 6, gain=1)
            neg = self.comp.compute([-speed] * 6, gain=1)
            self.assertEqual(neg, [-t for t in pos])
            self.assertTrue(all(0 < t <= 0.45 for t in pos))
        self.assertEqual(pos, [0.45] * 6)
        p = replace(self.params, viscous_nm_s_per_rad=[1] * 6, max_abs_nm=0.2)
        self.assertEqual(FrictionCompensator(p).compute([-1] * 6, gain=0.5), [-0.2] * 6)

    def test_deadband_and_smooth_onset(self):
        d = self.params.deadband_rad_s
        self.assertEqual(self.comp.compute([0, d, -d, d / 2, -d / 2, -0.0], gain=1), [0] * 6)
        p = replace(self.params, coulomb_nm=(0,) * 6, stribeck_nm=(0,) * 6,
                    viscous_nm_s_per_rad=(1,) * 6)
        comp = FrictionCompensator(p)
        speeds = [d + 1e-8, 1.5 * d, 2 * d, 3 * d, -1.5 * d, -2 * d]
        tau = comp.compute(speeds, gain=1)
        self.assertLess(tau[0], 1e-12)
        for actual, expected in zip(tau[1:], [0.75 * d, 2 * d, 3 * d, -0.75 * d, -2 * d]):
            self.assertAlmostEqual(actual, expected)
        no_band = FrictionCompensator(replace(p, deadband_rad_s=0))
        self.assertEqual(no_band.compute([0, d, -d] * 2, gain=1), [0, d, -d] * 2)

    def test_stribeck_transition_and_formula(self):
        p = replace(self.params, coulomb_nm=(0.1,) * 6, viscous_nm_s_per_rad=(0.02,) * 6,
                    stribeck_nm=(0.2,) * 6, stribeck_vel_rad_s=(0.1,) * 6)
        speeds = [0.05, 0.1, 0.3, -0.05, -0.1, -0.3]
        tau = FrictionCompensator(p).compute(speeds, gain=0.6)
        for dq, actual in zip(speeds, tau):
            c = 0.1 + 0.2 * math.exp(-(dq / 0.1) ** 2)
            self.assertAlmostEqual(actual, 0.6 * (c * math.tanh(20 * dq) + 0.02 * dq))
        self.assertGreater(tau[0], tau[1])
        self.assertGreater(tau[1], tau[2])

    def test_invalid_inputs(self):
        for bad in (math.nan, math.inf, -math.inf, True, "1"):
            with self.assertRaises(ValueError):
                self.comp.compute([0] * 5 + [bad])
            with self.assertRaises(ValueError):
                self.comp.compute([1] * 6, gain=bad)
            with self.assertRaises(ValueError):
                replace(self.params, coulomb_nm=[bad] * 6)
            with self.assertRaises(ValueError):
                combine_feedforward([bad] * 6, [0] * 6)
            with self.assertRaises(ValueError):
                combine_feedforward([0] * 6, [bad] * 6)
        for gain in (-0.01, 1.01):
            with self.assertRaises(ValueError):
                self.comp.compute([1] * 6, gain=gain)
        for n in (5, 7):
            with self.assertRaises(ValueError):
                self.comp.compute([0] * n)
            with self.assertRaises(ValueError):
                combine_feedforward([0] * 6, [0] * n)

    def test_invalid_parameters_and_mutation(self):
        for field in ("coulomb_nm", "viscous_nm_s_per_rad", "stribeck_nm", "stribeck_vel_rad_s"):
            for values in ([1] * 5, [1] * 5 + [-0.01]):
                with self.assertRaises(ValueError):
                    replace(self.params, **{field: values})
        for kwargs in (dict(stribeck_vel_rad_s=[0] * 6), dict(tanh_slope=0),
                       dict(deadband_rad_s=-1), dict(max_abs_nm=0.46),
                       dict(max_abs_nm=-1), dict(max_abs_nm=math.inf)):
            with self.assertRaises(ValueError):
                replace(self.params, **kwargs)
        values = [0.1] * 6
        params = replace(self.params, coulomb_nm=values)
        values[0] = -1
        self.assertEqual(params.coulomb_nm[0], 0.1)

    def test_fit_all_joints_with_fixed_stribeck(self):
        samples = []
        p = self.params
        for i in range(6):
            for dq in (-1.0, -0.2, -0.05, 0.03, 0.07, 0.6):
                s = p.stribeck_nm[i] * math.exp(-(dq / p.stribeck_vel_rad_s[i]) ** 2)
                torque = (0.1 + 0.01 * i + s) * math.tanh(20 * dq) + (0.08 - 0.01 * i) * dq
                samples.append(sample(i, dq, torque))
            samples.append(sample(i, 0.0, 10.0))
        fitted = self.comp.estimate_from_sweeps(samples)
        self.assertIs(self.comp.params, p)
        self.assertEqual(fitted.stribeck_nm, p.stribeck_nm)
        for i in range(6):
            self.assertAlmostEqual(fitted.coulomb_nm[i], 0.1 + 0.01 * i)
            self.assertAlmostEqual(fitted.viscous_nm_s_per_rad[i], 0.08 - 0.01 * i)

    def test_nonnegative_fit_refits_free_coefficient(self):
        p = replace(self.params, stribeck_nm=(0,) * 6)
        samples = []
        for dq in (-2, -1, 1, 2):
            a = math.tanh(20 * dq)
            samples.append(sample(0, dq, 0.3 * a - 0.1 * dq))
            samples.append(sample(1, dq, -0.1 * a + 0.2 * dq))
            samples.append(sample(2, dq, -0.1 * dq))
        fitted = FrictionCompensator(p).estimate_from_sweeps(samples)
        self.assertAlmostEqual(fitted.coulomb_nm[0], 0.15)
        self.assertEqual(fitted.viscous_nm_s_per_rad[0], 0)
        self.assertEqual(fitted.coulomb_nm[1], 0)
        self.assertAlmostEqual(fitted.viscous_nm_s_per_rad[1], 0.14)
        self.assertEqual(fitted.coulomb_nm[2], 0)
        self.assertEqual(fitted.viscous_nm_s_per_rad[2], 0)
        self.assertEqual(fitted.coulomb_nm[3:], p.coulomb_nm[3:])
        self.assertEqual(fitted.viscous_nm_s_per_rad[3:], p.viscous_nm_s_per_rad[3:])

    def test_reject_invalid_and_unidentifiable_sweeps(self):
        valid = [sample(0, -1, -0.2), sample(0, 0.2, 0.1)]
        for bad in (sample(-1, 1, 1), sample(6, 1, 1), sample(0, math.inf, 1),
                    sample(0, 1, math.nan), {}):
            with self.assertRaises(ValueError):
                self.comp.estimate_from_sweeps(valid + [bad])
        for rows in ([], [sample(0, 0, 0)], [sample(0, 1, 0.2), sample(0, 2, 0.3)],
                     [sample(0, 1, 0.2), sample(0, -1, -0.2)]):
            with self.assertRaises(ValueError):
                self.comp.estimate_from_sweeps(rows)

    def test_total_feedforward_cap_after_addition(self):
        g = [3.4, -3.4, 3.6, -3.6, 0, 1]
        f = [0.4, -0.4, -0.4, 0.4, -0.25, -1]
        self.assertEqual(combine_feedforward(g, f), [3.5, -3.5, 3.2, -3.2, -0.25, 0])
        self.assertEqual(combine_feedforward(g, f, total_cap_nm=1), [1, -1, 1, -1, -0.25, 0])
        for cap in (-1, math.nan, math.inf):
            with self.assertRaises(ValueError):
                combine_feedforward(g, f, total_cap_nm=cap)


if __name__ == "__main__":
    unittest.main()
