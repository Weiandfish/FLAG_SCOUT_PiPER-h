"""Offline PiPER-H geometry and pure V3 codecs. No device or vendor SDK imports.

Rounded modified DH geometry based on agilexrobotics/piper_sdk/kinematics/piper_fk.py.
The preview is uncalibrated. Only the feedback decoders return native values.
"""
from __future__ import annotations

import math
import struct
from math import atan2, cos, degrees, hypot, pi, radians, sin

PIPER_H_LIMITS_DEG: list[tuple[float, float]] = [
    (-154., 154.), (0., 195.), (-175., 0.), (-127., 127.), (-90., 90.), (-170., 170.)
]
_LIMITS = [(radians(lo), radians(hi)) for lo, hi in PIPER_H_LIMITS_DEG]
# a (mm), alpha (deg), theta offset (deg), d (mm). Reach ~285 + 250 + 91 mm.
_DH = [(0, 0, 0, 123), (0, -90, -172, 0), (285, 0, -103, 0),
       (-22, 90, 0, 250), (0, -90, 0, 0), (0, 90, 0, 91)]


def _finite(x: float) -> float:
    try:
        if type(x) in (int, float) and math.isfinite(x):
            return float(x)
    except OverflowError:
        pass
    raise ValueError("expected a finite number")


def _vector(values, n):
    if not isinstance(values, (list, tuple)) or len(values) != n:
        raise ValueError(f"expected {n} values")
    return [_finite(x) for x in values]


def _clip(x, lo, hi):
    return min(hi, max(lo, x))


def _decode_pairs(frames, start):
    values = []
    for i in range(start, start + 3):
        data = frames.get(i)
        if not isinstance(data, (bytes, bytearray)) or len(data) != 8:
            return None
        values.extend(x / 1000 for x in struct.unpack(">ii", data))
    return values


def decode_native_end_pose(frames: dict[int, bytes]) -> dict | None:
    values = _decode_pairs(frames, 0x2A2)
    if values is not None:
        return dict(xyz_mm=values[:3], rpy_deg=values[3:], source="native")
    return None


def decode_native_ik_joints(frames: dict[int, bytes]) -> list[float] | None:
    return _decode_pairs(frames, 0x2AA)


def _pack_pairs(start, values):
    if any(abs(x) > 2147483.648 for x in values):
        raise ValueError("value exceeds int32 range")
    scaled = [round(x * 1000) for x in values]
    if any(not -2**31 <= x < 2**31 for x in scaled):
        raise ValueError("value exceeds int32 range")
    return [(start + i // 2, struct.pack(">ii", scaled[i], scaled[i+1])) for i in (0, 2, 4)]


def pack_cartesian_ctrl_frames(xyz_mm: list[float], rpy_deg: list[float]) -> list[tuple[int, bytes]]:
    return _pack_pairs(0x152, _vector(xyz_mm, 3) + _vector(rpy_deg, 3))


def pack_mit_v3_frame(motor_num: int, pos_rad: float, vel_rad_s: float, kp: float,
                      kd: float, t_ref_nm: float, *, max_abs_torque_nm: float = 4.0) -> tuple[int, bytes]:
    """V3 pos16|vel12|kp12|kd12|t_ref12, MSB first, no CRC. Cap applies to feedforward."""
    if type(motor_num) is not int or not 1 <= motor_num <= 6:
        raise ValueError("motor_num must be 1..6")
    cap = _finite(max_abs_torque_nm)
    # The 4096-code symmetric field has no exact zero. Reject unrepresentable caps.
    if not 16 / 4095 <= cap <= 16:
        raise ValueError("torque cap outside representable range")

    def encode(x, lo, hi, bits=12):
        return int((_clip(_finite(x), lo, hi) - lo) * ((1 << bits) - 1) / (hi - lo))

    word = encode(pos_rad, -12.5, 12.5, 16)
    for field in (encode(vel_rad_s, -45, 45), encode(kp, 0, 500), encode(kd, -5, 5)):
        word = (word << 12) | field
    # Bound both signs *after* SDK-style truncation, including the negative endpoint.
    upper = encode(cap, -16, 16)
    torque = _clip(encode(t_ref_nm, -16, 16), 4095 - upper, upper)
    return 0x159 + motor_num, ((word << 12) | torque).to_bytes(8, "big")


def _dot(a, b):
    return sum(x*y for x, y in zip(a, b))


def _cross(a, b):
    return [a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0]]


def _sub(a, b):
    return [x-y for x, y in zip(a, b)]


def _mul(a, b):
    cols = list(zip(*b))
    return [[_dot(row, col) for col in cols] for row in a]


def _chain(q):
    """Return link origins, rotation and world-space axes for the geometric Jacobian."""
    links = [[0., 0., 0.]]
    rot = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]]
    axes = []
    for angle, (a, alpha, offset, d) in zip(q, _DH):
        ca, sa = cos(radians(alpha)), sin(radians(alpha))
        theta = angle + radians(offset)
        c, s = cos(theta), sin(theta)
        # Tx(a) Rx(alpha) Rz(theta) Tz(d)
        p = [v + _dot(row, (a, -d*sa, d*ca)) for v, row in zip(links[-1], rot)]
        rot = _mul(rot, ((c, -s, 0), (ca*s, ca*c, -sa), (sa*s, sa*c, ca)))
        links.append(p)
        axes.append([row[2] for row in rot])
    return links, rot, axes


def fk_piper_h(joints_deg: list[float]) -> dict:
    """ZYX Euler convention. Accept measured angles including unpowered J2/J3 sag."""
    links, r, _ = _chain(map(radians, _vector(joints_deg, 6)))
    cp = hypot(r[0][0], r[1][0])
    if cp > 1e-10:
        roll, yaw = atan2(r[2][1], r[2][2]), atan2(r[1][0], r[0][0])
    else:
        roll, yaw = 0., atan2(-r[0][1], r[1][1])
    return dict(xyz_mm=links[-1][:], rpy_deg=list(map(degrees, (roll, atan2(-r[2][0], cp), yaw))),
                link_positions_mm=links, source="analytical_approx_dh")


def _rotation(rpy):
    x, y, z = map(radians, rpy)
    return _mul(_mul(((cos(z), -sin(z), 0), (sin(z), cos(z), 0), (0, 0, 1)),
                     ((cos(y), 0, sin(y)), (0, 1, 0), (-sin(y), 0, cos(y)))),
                ((1, 0, 0), (0, cos(x), -sin(x)), (0, sin(x), cos(x))))


def _rot_error(target, current):
    """World-frame SO(3) log, including rotations near 180 degrees."""
    r = _mul(target, zip(*current))
    v = [r[2][1]-r[1][2], r[0][2]-r[2][0], r[1][0]-r[0][1]]
    c = (sum(r[i][i] for i in range(3))-1) / 2
    angle = atan2(hypot(*v) / 2, c)
    if pi-angle < 1e-6:
        i = max(range(3), key=lambda j: r[j][j])
        axis = r[i][:]
        axis[i] += 1
        v = axis if _dot(axis, v) >= 0 else [-x for x in axis]
    norm = hypot(*v)
    return [angle*x/norm for x in v] if norm else v


def _dls(columns, error, damping):
    """Solve (J.T J + lambda² I) dq = J.T e by elimination with partial pivoting."""
    a = [[_dot(x, y) for y in columns] + [_dot(x, error)] for x in columns]
    for i in range(6):
        a[i][i] += damping**2
    for i in range(6):
        pivot = max(range(i, 6), key=lambda k: abs(a[k][i]))
        a[i], a[pivot] = a[pivot], a[i]
        a[i] = [v / a[i][i] for v in a[i]]
        for k in range(6):
            if k != i:
                a[k] = [x - a[k][i]*y for x, y in zip(a[k], a[i])]
    return [row[-1] for row in a]


def _project(q):
    return [_clip(v, *bounds) for v, bounds in zip(q, _LIMITS)]


def _restart_seeds(xyz, target):
    """Seed alternate base and wrist branches when local DLS stalls at a limit."""
    x, y, z = [p - 91*r[2] for p, r in zip(xyz, target)]
    length = hypot(22, 250)
    h = 123-z
    c = (x*x + y*y + h*h - 285**2 - length**2) / (2*285*length)
    angle = math.acos(_clip(c, -1, 1))
    for bend, sign in ((angle, 1), (angle, -1), (-angle, 1), (-angle, -1)):
        base = atan2(sign*y, sign*x)
        shoulder = atan2(h, sign*hypot(x, y)) - atan2(length*sin(bend), 285+length*cos(bend))
        elbow = bend + radians(103) + atan2(250, -22) - 2*pi
        q = [base, math.remainder(shoulder, 2*pi)+radians(172), elbow]
        _, r, _ = _chain(q + [0.])
        w = _mul(zip(*r), target)
        pitch = atan2(hypot(w[0][2], w[1][2]), w[2][2])
        if pitch < 1e-9:
            twist = atan2(w[1][0], w[0][0])
            yield _project(q + [twist/2, 0., twist/2])
            continue
        for side in (1, -1):
            wrist = [atan2(side*w[1][2], side*w[0][2]), side*pitch,
                     atan2(side*w[2][1], -side*w[2][0])]
            yield _project(q + wrist)


def ik_piper_h(xyz_mm: list[float], rpy_deg: list[float], seed_deg: list[float] | None = None,
               *, max_iters: int = 80) -> dict:
    """Projected damped least squares. Orientation weighted at 100 mm/rad."""
    xyz = _vector(xyz_mm, 3)
    target = _rotation(_vector(rpy_deg, 3))
    if type(max_iters) is not int or max_iters < 0 or max(map(abs, xyz)) > 2147483.648:
        raise ValueError("invalid iteration count or target outside int32 protocol range")
    seed = [0, 60, -75, 0, 0, 0] if seed_deg is None else _vector(seed_deg, 6)
    q = _project(map(radians, seed))
    restarts = _restart_seeds(xyz, target)
    best_score = previous = math.inf
    damping = 2.
    for i in range(max_iters + 1):
        links, rot, axes = _chain(q)
        dp, dr = _sub(xyz, links[-1]), _rot_error(target, rot)
        error = dp + [100*x for x in dr]
        score = hypot(*error)
        pos, ang = hypot(*dp), degrees(hypot(*dr))
        ok = pos <= 0.1 and ang <= 0.05
        if score < best_score or ok:
            best_score = score
            best = dict(ok=ok, joints_deg=[_clip(degrees(x), *b) for x, b in zip(q, PIPER_H_LIMITS_DEG)],
                        pos_err_mm=pos, rot_err_deg=ang, source="dls_numeric_approx")
        if ok or i == max_iters:
            break
        if score >= previous - 1e-8 or (i and i % 16 == 0):
            restart = next(restarts, None)
            if restart is None:
                break
            q, previous = restart, math.inf
            continue
        previous = score
        columns = [_cross(axis, _sub(links[-1], origin)) + [100*v for v in axis]
                   for axis, origin in zip(axes, links[1:])]
        step = _dls(columns, error, damping)
        scale = max(1., max(map(abs, step)) / 0.35)
        q = _project(x + dx/scale for x, dx in zip(q, step))
    return dict(best, iters=i)


def estimate_gravity_compensation_nm(joints_deg: list[float], payload_kg: float = 0.0) -> list[float]:
    """approximate_model_uncalibrated. Preview only, calibrate masses/CoMs before use."""
    payload = _finite(payload_kg)
    if payload < 0:
        raise ValueError("negative payload")
    links, _, axes = _chain(map(radians, _vector(joints_deg, 6)))
    torques = [0.] * 6
    # Assumed segment masses (kg), with centers at link midpoints.
    for i, mass in enumerate((0., 0., .65, .45, 0., .25)):
        center = [(x+y)/2 for x, y in zip(links[i], links[i+1])]
        for j in range(i):
            torques[j] += mass * _cross(axes[j], _sub(center, links[j+1]))[2]
    for j, axis in enumerate(axes):
        lever = _cross(axis, _sub(links[-1], links[j+1]))[2]
        torques[j] = _clip(9.81e-3 * torques[j] + (9.81e-3 * lever) * payload, -4., 4.)
    return torques
