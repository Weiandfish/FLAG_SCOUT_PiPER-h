"""SIMULATION_ONLY. Offline PiPER-H drag experiments, SI units unless named.

Joint-side model with constant diagonal inertia, no Coriolis coupling, motor
saturation or bus I/O. Masses, friction and inertia are synthetic. The 5 ms
controller here does not reproduce the timing or torque caps of live control.
"""
from __future__ import annotations

import argparse
import math
import random
from copy import copy
from math import cos, degrees, radians, sin

from .kinematics import PIPER_H_LIMITS_DEG, _finite, _vector, estimate_gravity_compensation_nm

SIMULATION_ONLY = "SIMULATION_ONLY"
_ZERO = (0.,) * 6
_LIMITS = tuple((radians(lo), radians(hi)) for lo, hi in PIPER_H_LIMITS_DEG)
_START = tuple(map(radians, (0, 60, -75, 0, 0, 0)))
_PUSH_AXES = (1, 2, 4)
_DT = .005
_MARGIN = radians(2)


def _levers(q):
    """Vertical COM derivatives from kinematics._DH, lengths in metres.

    Shoulder to elbow, elbow to wrist, and unit tool axis have heights
    -.285 sin(a), .022 sin(b) + .250 cos(b), and cos(b)cos(e)-sin(b)cos(d)sin(e).
    J1 is vertical and all tool masses are centred on the J6 axis.
    """
    a = q[1] - radians(172)
    b = a + q[2] - radians(103)
    d, e = q[3:5]
    sb, cb, sd, cd, se, ce = sin(b), cos(b), sin(d), cos(d), sin(e), cos(e)
    return (-.285*cos(a), .022*cb - .250*sb,
            -sb*ce - cb*cd*se, sb*sd*se, -cb*se - sb*cd*ce)


def _gravity(q, coefficients):
    # dU/dq is the signed actuator torque needed to hold still.
    upper, fore, tool = coefficients
    arm, elbow, pitch, roll, wrist = _levers(q)
    j3 = fore*elbow + tool*pitch
    return [0., upper*arm + j3, j3, tool*roll, tool*wrist, 0.]


class PiPERHDynamicsPlant:
    """Six joints with public q (rad), dq (rad/s) and one queued CAN command."""

    # Effective joint inertias including reflected motor inertia (kg m²).
    inertia = (.32, .38, .155, .024, .027, .012)
    coulomb = (.28, .38, .31, .105, .13, .075)  # Nm
    viscous = (.16, .22, .15, .045, .055, .032)  # Nm s/rad

    def __init__(self, q=_START, dq=_ZERO, *, gripper_kg=.65):
        self.q = _vector(q, 6)
        self.dq = _vector(dq, 6)
        self._pending = _ZERO
        self.gripper_kg = _finite(gripper_kg)
        if self.gripper_kg < 0:
            raise ValueError("negative gripper mass")
        # Upper and forearm COMs at 45% and 48% of their segments.
        # Wrist COM halfway to the 91 mm flange, gripper COM 55 mm beyond.
        upper, fore, wrist = .72, .50, .27
        distal = wrist + self.gripper_kg
        self._coefficients = (9.81*(.45*upper + fore + distal),
                              9.81*(.48*fore + distal),
                              9.81*(.0455*wrist + .146*self.gripper_kg))

    def gravity_torque_nm(self, q):
        """Return holding torque G(q). Free gravity acts as -G(q)."""
        return _gravity(_vector(q, 6), self._coefficients)

    def friction_torque_nm(self, dq):
        """Signed resisting torque during sliding. At rest step resolves stiction."""
        return [-(math.copysign(c, v) + b*v) if v else 0.
                for v, c, b in zip(_vector(dq, 6), self.coulomb, self.viscous)]

    def step(self, tau_cmd_nm, *, external_hand_torque_nm=None, dt=.005):
        """Queue control for next cycle, apply hand torque now, return (q, dq)."""
        cmd = _vector(tau_cmd_nm, 6)
        hand = _ZERO if external_hand_torque_nm is None else _vector(external_hand_torque_nm, 6)
        dt = _finite(dt)
        if dt <= 0:
            raise ValueError("dt must be positive")
        applied, self._pending = self._pending, cmd
        # Keep the spring integration stable on longer control periods.
        count = math.ceil(dt / _DT)
        h = dt / count
        for _ in range(count):
            gravity = self.gravity_torque_nm(self.q)
            for i, (lo, hi) in enumerate(_LIMITS):
                x, v, inertia = self.q[i], self.dq[i], self.inertia[i]
                torque = applied[i] + hand[i] - gravity[i] - self.viscous[i]*v
                # Damped elastomer over the last 2 degrees, then a rigid backstop.
                depth = max(lo + _MARGIN - x, 0.) - max(x - hi + _MARGIN, 0.)
                if depth:
                    # Preload stays within static friction at the home stops.
                    stiffness = .9*self.coulomb[i]/_MARGIN
                    torque += stiffness*depth
                    if v*depth < 0:
                        torque -= 2*math.sqrt(stiffness*inertia)*v
                # Implicit Coulomb impulse can cancel at most c*h of momentum.
                # It cannot reverse velocity or create zero-speed chatter.
                free = v + h*torque/inertia
                v = math.copysign(max(0., abs(free) - h*self.coulomb[i]/inertia), free)
                x += h*v
                if x < lo or x > hi:
                    x, v = min(hi, max(lo, x)), 0.
                self.q[i], self.dq[i] = x, v
        return self.q[:], self.dq[:]

    def measure_static_samples(self, poses_deg, *, noise_nm=.03, seed=7):
        """Synthetic 0x251..0x256 in J1..J6 order after current-to-Nm conversion.

        Assume stiction balances any bumper preload. Add independent Gaussian
        torque noise without touching the running state or global RNG.
        """
        sigma = _finite(noise_nm)
        if sigma < 0:
            raise ValueError("negative noise")
        rng = random.Random(seed)
        samples = []
        for pose in poses_deg:
            joints = _vector(pose, 6)
            holding = self.gravity_torque_nm(list(map(radians, joints)))
            samples.append(dict(source=SIMULATION_ONLY, joints_deg=joints,
                                torques_nm=[g + rng.gauss(0., sigma) for g in holding]))
        return samples


def _fit_gravity(samples):
    """Estimate the three gravity coefficients by successive scalar LS fits."""
    rows = [(_levers(list(map(radians, s["joints_deg"]))), s["torques_nm"]) for s in samples]

    def slope(pairs):
        xy = xx = 0.
        for x, y in pairs:
            xy += x*y
            xx += x*x
        if xx < 1e-10:
            raise ValueError("insufficient pose excitation")
        return xy/xx

    tool = slope((lever[j], t[j]) for lever, t in rows for j in (3, 4))
    fore = slope((lever[1], t[2] - tool*lever[2]) for lever, t in rows)
    upper = slope((lever[0], t[1] - t[2]) for lever, t in rows)
    return lambda q: _gravity(q, (upper, fore, tool))


def evaluate_drag_feel(plant, grav_fn, fric_fn, *, kd=.15):
    """Evaluate at plant.q from rest without changing the caller's state.

    grav_fn(q_rad) and fric_fn(dq_rad_s) return additive compensation in Nm.
    None disables a term. Assume commands are already streaming at release.
    """
    kd = _finite(kd)
    start = _vector(plant.q, 6)
    trial = copy(plant)

    def command():
        g = _vector(grav_fn(trial.q[:]), 6) if grav_fn else _ZERO
        f = _vector(fric_fn(trial.dq[:]), 6) if fric_fn else _ZERO
        return [a + b - kd*v for a, b, v in zip(g, f, trial.dq)]

    def reset():
        trial.q, trial.dq = start[:], list(_ZERO)
        trial._pending = command()

    reset()
    drift = 0.
    for _ in range(400):
        trial.step(command(), dt=_DT)
        drift = max(drift, max(abs(x - x0) for x, x0 in zip(trial.q, start)))

    # Test a stationary hold separately. A constant supporting hand balances
    # initial gravity error. A small speed kick excites delayed feedback.
    reset()
    support = [g - u for g, u in zip(trial.gravity_torque_nm(start), trial._pending)]
    trial.dq = [.03] * 6
    peak = 0.
    for tick in range(400):
        trial.step(command(), external_hand_torque_nm=support, dt=_DT)
        if tick >= 300:
            peak = max(peak, max(map(abs, trial.dq)))

    def starts(axis, sign, magnitude):
        reset()
        hand = list(_ZERO)
        hand[axis] = sign*magnitude
        for _ in range(24):
            trial.step(command(), external_hand_torque_nm=hand, dt=_DT)
            if sign*trial.dq[axis] >= .05:
                return True
            # A fixture holds the other five joints at the test pose.
            for j in range(6):
                if j != axis:
                    trial.q[j], trial.dq[j] = start[j], 0.
        return False

    def threshold(axis, sign):
        # Minimum constant push reaching 0.05 rad/s within 120 ms, to 1 mNm.
        low, high = 0., 16.
        if not starts(axis, sign, high):
            return math.inf
        while high - low > .001:
            mid = (low + high)/2
            if starts(axis, sign, mid):
                high = mid
            else:
                low = mid
        return high

    # Harder direction per joint prevents gravity-assisted falls scoring well.
    pushes = {f"J{i+1}": max(threshold(i, -1), threshold(i, 1)) for i in _PUSH_AXES}
    return dict(source=SIMULATION_ONLY, hover_drift_deg=degrees(drift),
                breakaway_hand_torque_nm=max(pushes.values()),
                breakaway_by_joint_nm=pushes, oscillation_peak_rad_s=peak)


def compare_drag_feel(q=_START):
    """Three controllers at a common starting pose in radians."""
    plant = PiPERHDynamicsPlant(q)
    poses = [(0, a, b, d, e, 0) for a in (25, 70, 115) for b in (-135, -80, -35)
             for d, e in ((-40, 30), (20, -45), (60, 10))]
    calibrated = _fit_gravity(plant.measure_static_samples(poses))

    def approximate(q):
        return estimate_gravity_compensation_nm(list(map(degrees, q)), payload_kg=.60)

    def smooth(dq):
        # Nominal estimates, independent of the simulated plant's parameters.
        coulomb = (.23, .30, .25, .08, .10, .06)
        viscous = (.13, .18, .12, .035, .045, .025)
        return [c*math.tanh(v/.035) + b*v for v, c, b in zip(dq, coulomb, viscous)]

    return {label: evaluate_drag_feel(plant, g, f) for label, g, f in (
        ("未补偿 (旧版默认)", None, None),
        ("仅近似重补", approximate, None),
        ("标定重补 + 平滑摩擦补偿", calibrated, smooth),
    )}


def main(argv=None):
    parser = argparse.ArgumentParser(description="PiPER-H 离线拖动示教评测")
    parser.add_argument("--compare", action="store_true", help="比较三种补偿方式")
    if not parser.parse_args(argv).compare:
        parser.print_help()
        return
    results = compare_drag_feel()
    base = next(iter(results.values()))
    print(SIMULATION_ONLY, "PiPER-H + 0.65 kg 宽夹爪 | 200 Hz | 延迟 1 周期 | kd=0.15")
    print("初始角 [0, 60, -75, 0, 0, 0]° | 27 个标定姿态，噪声 σ=0.03 Nm，seed=7 | 相对旧版降幅")
    print("合成关节力矩，未模拟实机指令限幅与环境碰撞")
    print("推动取双向较大值，120 ms 内达到 0.05 rad/s | 颤抖取受托稳态末 0.5 s 峰值")
    for label, result in results.items():
        drift = result["hover_drift_deg"]
        push = result["breakaway_hand_torque_nm"]
        joints = "  ".join(f"{j} {v:.3f}" for j, v in result["breakaway_by_joint_nm"].items())
        print(f"{label}  2 s 最大下坠/漂移 {drift:.2f}° (下降 {1-drift/base['hover_drift_deg']:.1%})"
              f"  最大启动推动力矩 {push:.3f} Nm (下降 {1-push/base['breakaway_hand_torque_nm']:.1%})"
              f"  [{joints}]  颤抖 {result['oscillation_peak_rad_s']:.5f} rad/s")


if __name__ == "__main__":
    main()
