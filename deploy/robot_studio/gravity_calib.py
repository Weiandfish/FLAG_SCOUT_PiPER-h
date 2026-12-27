"""Offline PiPER-H gravity calibration from stationary, signed joint measurements.

Angles are degrees on input and radians in the regression. No robot I/O.
Run with python3 -m deploy.robot_studio.gravity_calib --demo-fit
"""
from __future__ import annotations

import argparse
import json
import math
import random
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
from pathlib import Path

from .kinematics import PIPER_H_LIMITS_DEG, _clip, _finite, _vector, fk_piper_h


SCHEMA_VERSION = 1
MAX_ABS_TORQUE_NM = 3.5
DEFAULT_LIMITS_DEG = ((-90, 90), (5, 85), (-95, -5), (-75, 75), (-60, 60), (-90, 90))
_MODEL_TYPES = ("affine", "trig_affine", "cubic")
_PITCH_ANCHORS = ((45, -45, 0), (15, -30, 0), (75, -60, 0),
                  (45, -80, -45), (45, -20, 45))


def generate_calibration_poses(n_poses=24, *, seed=42, limits_deg=None) -> list[list[float]]:
    """Return static candidates, not a motion path or a collision guarantee.

    Home alone may leave the default sampling box. Explicit six (lo, hi)
    pairs always apply, including to home. Equal endpoints lock an axis.
    The approximate height screen assumes a table at base z=0 and cannot
    account for the actual tool, obstacles, self-collisions or transitions.
    """
    if type(n_poses) is not int or n_poses < 1:
        raise ValueError("n_poses must be a positive integer")
    bounds = DEFAULT_LIMITS_DEG if limits_deg is None else limits_deg
    if not isinstance(bounds, (list, tuple)) or len(bounds) != 6:
        raise ValueError("expected six joint ranges")
    interior = []
    for pair, (low, high) in zip(bounds, PIPER_H_LIMITS_DEG):
        lo, hi = _vector(pair, 2)
        if not low <= lo <= hi <= high:
            raise ValueError("invalid range or outside PiPER-H mechanical limits")
        margin = 0.03 * (hi - lo)
        interior.append((lo + margin, hi - margin))

    poses = []
    seen = set()

    def add(q):
        # Screen elbow, wrist and flange origins, leaving 150 mm above the base plane.
        key = tuple(q)
        if key not in seen and min(p[2] for p in fk_piper_h(q)["link_positions_mm"][3:]) >= 150:
            seen.add(key)
            poses.append(q)

    if limits_deg is None or all(lo <= 0 <= hi for lo, hi in bounds):
        add([0.] * 6)
    for shoulder, elbow, wrist in _PITCH_ANCHORS:
        if len(poses) == n_poses:
            return poses
        q = [0., float(shoulder), float(elbow), 0., float(wrist), 0.]
        if all(lo <= x <= hi for x, (lo, hi) in zip(q, interior)):
            add(q)

    # Latin hypercube sampling spreads each joint across its available range.
    rng = random.Random(seed)
    for _ in range(32):
        count = n_poses - len(poses)
        if not count:
            return poses
        columns = []
        for lo, hi in interior:
            column = [lo + (hi - lo) * (i + rng.random()) / count for i in range(count)]
            rng.shuffle(column)
            columns.append(column)
        for row in zip(*columns):
            add(list(row))
    if len(poses) != n_poses:
        raise ValueError("could not sample enough distinct poses with table clearance")
    return poses


def _features(joints_deg, model_type):
    q = list(map(math.radians, _vector(joints_deg, 6)))
    if model_type == "affine":
        return [1., *q]
    _, q2, q3, q4, q5, _ = q
    if model_type == "trig_affine":
        angles = (q2, q2 + q3, q2 + q3 + q5, q4, q5)
        row = [1.]
    elif model_type == "cubic":
        # Additive powers (no cross monomials), individual and coupled harmonics.
        angles = (*q, q2 + q3, q2 + q3 + q5)
        row = [1., *q, *(x*x for x in q), *(x*x*x for x in q)]
    else:
        raise ValueError(f"unknown model type: {model_type}")
    for angle in angles:
        row.extend((math.sin(angle), math.cos(angle)))
    return [_finite(x) for x in row]


def _torques(sample):
    # Accept the singular spelling used by earlier simulation samples.
    for key in ("torques_nm", "torque_nm"):
        if key in sample:
            return _vector(sample[key], 6)
    currents = _vector(sample.get("currents_a"), 6)
    kt = sample.get("kt_nm_per_a")
    gains = _vector(kt, 6) if isinstance(kt, (list, tuple)) else [_finite(kt)] * 6
    return [_finite(i * k) for i, k in zip(currents, gains)]


def _ridge(rows, targets, ridge):
    """Solve the augmented normal equations for six RHS with partial pivoting."""
    columns = list(zip(*rows))
    width = len(columns)
    rhs = list(zip(*targets))
    matrix = []
    for j, column in enumerate(columns):
        line = [sum(a*b for a, b in zip(column, other)) for other in columns + rhs]
        line[j] += ridge
        matrix.append(line)

    for j in range(width):
        pivot = max(range(j, width), key=lambda k: abs(matrix[k][j]))
        matrix[j], matrix[pivot] = matrix[pivot], matrix[j]
        top = matrix[j]
        if abs(top[j]) < 1e-12:
            raise ValueError("singular fit: increase ridge_lambda or vary the poses")
        for line in matrix[j+1:]:
            factor = line[j] / top[j]
            for k in range(j+1, width+6):
                line[k] -= factor * top[k]

    weights = [[0.] * width for _ in range(6)]
    for axis, w in enumerate(weights):
        for j in reversed(range(width)):
            line = matrix[j]
            residual = line[width+axis] - sum(line[k]*w[k] for k in range(j+1, width))
            w[j] = _finite(residual / line[j])
    return weights


def _predict(row, weights, cap):
    limit = min(MAX_ABS_TORQUE_NM, _finite(cap))
    if limit <= 0:
        raise ValueError("torque cap must be positive")
    return [_clip(_finite(sum(x*b for x, b in zip(row, w))), -limit, limit) for w in weights]


@dataclass
class GravityModel:
    """Weights and metrics are ordered J1..J6. Metrics use capped predictions."""

    model_type: str
    weights: list[list[float]]
    train_rmse_nm: list[float]
    cv_rmse_nm: list[float]
    r2: list[float]
    n_samples: int
    ridge_lambda: float
    calibrated_at: str
    max_abs_torque_nm: float = MAX_ABS_TORQUE_NM
    schema_version: int = SCHEMA_VERSION

    def __post_init__(self):
        if type(self.schema_version) is not int or self.schema_version != SCHEMA_VERSION:
            raise ValueError("unsupported calibration schema")
        if type(self.n_samples) is not int or self.n_samples < 2:
            raise ValueError("invalid sample count")
        if _finite(self.ridge_lambda) < 0 or not 0 < _finite(self.max_abs_torque_nm) <= MAX_ABS_TORQUE_NM:
            raise ValueError("invalid regularization or torque cap")
        datetime.fromisoformat(self.calibrated_at)
        width = len(_features([0.] * 6, self.model_type))
        if not isinstance(self.weights, list) or len(self.weights) != 6:
            raise ValueError("expected six weight vectors")
        self.weights = [_vector(w, width) for w in self.weights]
        self.r2 = _vector(self.r2, 6)
        self.train_rmse_nm = _vector(self.train_rmse_nm, 6)
        self.cv_rmse_nm = _vector(self.cv_rmse_nm, 6)
        if min(self.train_rmse_nm + self.cv_rmse_nm) < 0:
            raise ValueError("negative RMSE")

    def predict(self, joints_deg) -> list[float]:
        return _predict(_features(joints_deg, self.model_type), self.weights, self.max_abs_torque_nm)


def _squared_errors(rows, targets, weights):
    errors = [0.] * 6
    for row, target in zip(rows, targets):
        estimate = _predict(row, weights, MAX_ABS_TORQUE_NM)
        for j, (y, y_hat) in enumerate(zip(target, estimate)):
            diff = y - y_hat
            errors[j] = _finite(errors[j] + diff*diff)
    return errors


def fit_gravity_model(samples: list[dict], *, model_type="trig_affine",
                      ridge_lambda=1e-2) -> GravityModel:
    """Fit signed torques, or currents times a scalar or six per-axis constants.

    Report training R² and pooled out-of-fold RMSE (leave-one-out below five
    samples). Constant targets score 1 for an exact fit and 0 otherwise.
    """
    ridge = _finite(ridge_lambda)
    if ridge < 0:
        raise ValueError("ridge_lambda must be nonnegative")
    if not isinstance(samples, list) or len(samples) < 2:
        raise ValueError("cross-validation needs at least two samples")
    rows, targets = [], []
    for i, sample in enumerate(samples):
        if not isinstance(sample, dict):
            raise ValueError(f"sample {i} must be a mapping")
        rows.append(_features(sample.get("joints_deg"), model_type))
        targets.append(_torques(sample))

    n = len(rows)
    weights = _ridge(rows, targets, ridge)
    train = _squared_errors(rows, targets, weights)
    r2 = []
    for error, column in zip(train, zip(*targets)):
        mean = math.fsum(column) / n
        total = 0. if min(column) == max(column) else sum((y - mean)**2 for y in column)
        r2.append(1 - error / total if total else float(error == 0))

    order = list(range(n))
    random.Random(42).shuffle(order)
    folds = min(5, n)
    cv = [0.] * 6
    for k in range(folds):
        valid = order[k::folds]
        fit = [i for pos, i in enumerate(order) if pos % folds != k]
        fold_weights = _ridge([rows[i] for i in fit], [targets[i] for i in fit], ridge)
        errors = _squared_errors([rows[i] for i in valid], [targets[i] for i in valid], fold_weights)
        cv = [a+b for a, b in zip(cv, errors)]

    return GravityModel(
        model_type=model_type, weights=weights, n_samples=n, ridge_lambda=ridge,
        train_rmse_nm=[math.sqrt(e/n) for e in train],
        cv_rmse_nm=[math.sqrt(e/n) for e in cv], r2=r2,
        calibrated_at=datetime.now(timezone.utc).isoformat(),
    )


def save_calibration(model: GravityModel, path) -> None:
    # Revalidate mutable weights and limits before opening the destination.
    fields = asdict(model)
    GravityModel(**fields)
    data = json.dumps(fields, indent=2, allow_nan=False)
    Path(path).write_text(data + "\n", encoding="utf-8")


def load_calibration(path) -> GravityModel:
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if not isinstance(data, dict) or "schema_version" not in data or "max_abs_torque_nm" not in data:
        raise ValueError("missing calibration schema or torque cap")
    try:
        return GravityModel(**data)
    except TypeError as exc:
        raise ValueError("invalid calibration fields") from exc


def _demo_samples():
    """Synthetic planar arm with a 0.60 kg gripper and signed measurement noise."""
    rng = random.Random(7)
    samples = []
    for q in generate_calibration_poses(72):
        _, shoulder, elbow, roll, wrist, _ = map(math.radians, q)
        load = 0.60 * 9.81
        tip = load * 0.09 * math.cos(shoulder + elbow + wrist)
        forearm = (0.45 + load * 0.20) * math.cos(shoulder + elbow) + tip
        torques = [0., 1.25 * math.cos(shoulder) + forearm, forearm,
                   0.08 * math.sin(roll), tip, 0.]
        samples.append(dict(joints_deg=q, torques_nm=[t + rng.gauss(0, 0.02) for t in torques]))
    return samples


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--demo-fit", action="store_true", help="fit synthetic heavy-gripper data")
    source.add_argument("--fit", type=Path, help="JSON array of stationary measurements")
    source.add_argument("--load", type=Path, help="saved model JSON")
    source.add_argument("--poses", type=int, help="print N offline pose candidates as JSON")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--model-type", choices=_MODEL_TYPES, default="trig_affine")
    parser.add_argument("--ridge-lambda", type=float, default=1e-2)
    parser.add_argument("--save", type=Path, help="write model JSON")
    parser.add_argument("--predict", nargs=6, type=float, metavar="DEG")
    args = parser.parse_args(argv)
    try:
        if args.poses is not None:
            if args.save or args.predict:
                parser.error("--poses cannot be used with --save or --predict")
            print(json.dumps(generate_calibration_poses(args.poses, seed=args.seed)))
            return
        if args.load:
            model = load_calibration(args.load)
        else:
            samples = _demo_samples() if args.demo_fit else json.loads(args.fit.read_text(encoding="utf-8"))
            model = fit_gravity_model(samples, model_type=args.model_type, ridge_lambda=args.ridge_lambda)
        if args.save:
            save_calibration(model, args.save)
        print(f"{'Synthetic 0.60 kg gripper | ' if args.demo_fit else ''}{model.model_type}, n={model.n_samples}")
        print("Axis   Train RMSE (Nm)   CV RMSE (Nm)       R²")
        for j, (train, cv, score) in enumerate(zip(model.train_rmse_nm, model.cv_rmse_nm, model.r2), 1):
            print(f"J{j}     {train:15.5f}   {cv:12.5f}   {score:7.4f}")
        if args.predict:
            print("Predicted torque (Nm)", model.predict(args.predict))
    except (ValueError, OSError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
