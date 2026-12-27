"""Offline six-axis PiPER-H friction feedforward. No device or SDK dependencies."""
from __future__ import annotations

import math
from dataclasses import dataclass, replace

_AXES = 6
_MAX_FRICTION_NM = 0.45


def _finite(value: float) -> float:
    try:
        if type(value) in (int, float) and math.isfinite(value):
            return float(value)
    except OverflowError:
        pass
    raise ValueError("expected a finite number")


def _six(values) -> tuple[float, ...]:
    if not isinstance(values, (list, tuple)) or len(values) != _AXES:
        raise ValueError("expected six joint values")
    return tuple(_finite(x) for x in values)


@dataclass(frozen=True)
class FrictionParams:
    """Coefficients in J1..J6 order, with shared smoothing and torque limits."""

    coulomb_nm: tuple[float, ...]
    viscous_nm_s_per_rad: tuple[float, ...]
    stribeck_nm: tuple[float, ...]
    stribeck_vel_rad_s: tuple[float, ...]
    tanh_slope: float = 20.0
    deadband_rad_s: float = 0.01
    max_abs_nm: float = _MAX_FRICTION_NM
    source: str = "custom"

    def __post_init__(self):
        for name in ("coulomb_nm", "viscous_nm_s_per_rad", "stribeck_nm", "stribeck_vel_rad_s"):
            values = _six(getattr(self, name))
            if min(values) < 0:
                raise ValueError(f"{name} must be nonnegative")
            # Copy mutable inputs so later edits cannot bypass validation.
            object.__setattr__(self, name, values)
        if min(self.stribeck_vel_rad_s) <= 0 or _finite(self.tanh_slope) <= 0:
            raise ValueError("Stribeck velocities and tanh slope must be positive")
        if _finite(self.deadband_rad_s) < 0:
            raise ValueError("deadband must be nonnegative")
        if not 0 <= _finite(self.max_abs_nm) <= _MAX_FRICTION_NM:
            raise ValueError("friction cap must be in [0, 0.45] Nm")


def default_piper_h_friction_params() -> FrictionParams:
    """Small uncalibrated starting values. Torque limits alone cannot ensure stability."""
    return FrictionParams(
        coulomb_nm=(0.060, 0.070, 0.060, 0.025, 0.020, 0.015),
        viscous_nm_s_per_rad=(0.020, 0.025, 0.020, 0.010, 0.008, 0.006),
        stribeck_nm=(0.015, 0.018, 0.015, 0.008, 0.006, 0.005),
        stribeck_vel_rad_s=(0.05, 0.05, 0.05, 0.04, 0.04, 0.04),
        source="uncalibrated_default",
    )


def _basis(p: FrictionParams, joint: int, speed: float) -> tuple[float, float, float]:
    """Coulomb and viscous regressors plus the known Stribeck torque at |dq|."""
    if speed <= p.deadband_rad_s:
        return 0.0, 0.0, 0.0
    # Smoothstep gives zero slope at the deadband and rejoins the model at 2d.
    gate = 1.0
    if speed < 2 * p.deadband_rad_s:
        u = (speed - p.deadband_rad_s) / p.deadband_rad_s
        gate = u * u * (3 - 2 * u)
    direction = gate * math.tanh(p.tanh_slope * speed)
    ratio = speed / p.stribeck_vel_rad_s[joint]
    stribeck = p.stribeck_nm[joint] * math.exp(-ratio * ratio) * direction
    return direction, gate * speed, stribeck


def _fit_nonnegative(rows: list[tuple[float, float, float]]) -> tuple[float, float]:
    """Two-column nonnegative least squares, including both boundary optima."""
    a, b, y = zip(*rows)

    def dot(x, z):
        return _finite(sum(i * j for i, j in zip(x, z)))

    aa, ab, bb = dot(a, a), dot(a, b), dot(b, b)
    ay, by = dot(a, y), dot(b, y)
    determinant = _finite(aa * bb - ab * ab)
    if determinant <= 1e-12 * aa * bb:
        raise ValueError("sweep needs distinct, well-separated speed magnitudes")
    c = _finite((bb * ay - ab * by) / determinant)
    v = _finite((aa * by - ab * ay) / determinant)
    if c >= 0 and v >= 0:
        return c, v
    # With one coefficient fixed to zero, refit the other. The larger positive
    # projection onto a unit column gives the smaller squared residual.
    if ay / math.sqrt(aa) >= by / math.sqrt(bb):
        return max(0.0, ay / aa), 0.0
    return 0.0, max(0.0, by / bb)


class FrictionCompensator:
    def __init__(self, params: FrictionParams | None = None):
        self.params = default_piper_h_friction_params() if params is None else params

    def compute(self, dq_rad_s: list[float], *, gain: float = 0.0) -> list[float]:
        """Return signed feedforward in Nm. Invalid inputs raise even when disabled."""
        velocities = _six(dq_rad_s)
        if not 0 <= _finite(gain) <= 1:
            raise ValueError("gain must be in [0, 1]")
        if gain == 0:
            return [0.0] * _AXES
        p = self.params
        result = []
        for i, dq in enumerate(velocities):
            a, b, s = _basis(p, i, abs(dq))
            magnitude = gain * (p.coulomb_nm[i] * a + p.viscous_nm_s_per_rad[i] * b + s)
            result.append(math.copysign(min(magnitude, p.max_abs_nm), dq))
        return result

    def estimate_from_sweeps(self, samples: list[dict]) -> FrictionParams:
        """Fit signed, unclipped residuals at unit gain, keeping Stribeck fixed.

        joint_idx is zero-based. Each sampled joint needs both directions outside
        the deadband. Unobserved joints retain their coefficients. The returned
        candidate is never applied automatically.
        """
        p = self.params
        groups = {}
        for sample in samples:
            if not isinstance(sample, dict):
                raise ValueError("expected a sweep sample dictionary")
            i = sample.get("joint_idx")
            if type(i) is not int or not 0 <= i < _AXES:
                raise ValueError("joint_idx must be an integer in 0..5")
            dq = _finite(sample.get("dq_rad_s"))
            torque = _finite(sample.get("residual_torque_nm"))
            rows = groups.setdefault(i, [])
            if abs(dq) > p.deadband_rad_s:
                sign = math.copysign(1.0, dq)
                a, b, s = _basis(p, i, abs(dq))
                rows.append((sign * a, sign * b, torque - sign * s))

        if not groups:
            raise ValueError("no sweep samples")
        coulomb = list(p.coulomb_nm)
        viscous = list(p.viscous_nm_s_per_rad)
        for i, rows in groups.items():
            if not (any(b > 0 for _, b, _ in rows) and any(b < 0 for _, b, _ in rows)):
                raise ValueError(f"joint {i} needs both sweep directions outside the deadband")
            coulomb[i], viscous[i] = _fit_nonnegative(rows)
        return replace(p, coulomb_nm=tuple(coulomb), viscous_nm_s_per_rad=tuple(viscous),
                       source="sweep_fit")


def combine_feedforward(gravity_nm: list[float], friction_nm: list[float], *,
                        total_cap_nm: float = 3.5) -> list[float]:
    """Apply one symmetric per-joint limit after adding gravity and friction."""
    cap = _finite(total_cap_nm)
    if cap < 0:
        raise ValueError("total cap must be nonnegative")
    return [max(-cap, min(cap, g + f)) for g, f in zip(_six(gravity_nm), _six(friction_nm))]
