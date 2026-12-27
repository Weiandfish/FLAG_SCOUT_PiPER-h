"""Read-only AGILEX Studio checks. Never start Studio or load device drivers."""

import argparse
from contextlib import closing
import http.client
import json
import math
import os
from pathlib import Path
import re
import subprocess
from urllib.parse import urlsplit


ROOT = Path(__file__).resolve().parents[1]
FILES = (
    "deploy/robot_studio/live_piper.py",
    "deploy/robot_studio/live_scout.py",
    "deploy/generate_benchmark_report.py",
    "deploy/piper_go_home.py",
    "deploy/piper_ee_and_force_tune.py",
    "deploy/scout_live_test.py",
    "reports/runs/live/piper_h_ee_force_tune_20261227.json",
    "reports/runs/live/scout_mini_live_test_20261227.json",
)
ASSETS = ("/", "/styles.css", "/vendor/three.min.js", "/vendor/OrbitControls.js",
          "/scene3d.js", "/app.js")
STATE = "/api/state"
MAX_BYTES = 4 * 1024 * 1024


def get(origin, path):
    # Fixed request paths only. HTTPConnection never follows redirects or proxies.
    if path not in (*ASSETS, STATE):
        raise ValueError("unknown path")
    connection = http.client.HTTPSConnection if origin.scheme == "https" else http.client.HTTPConnection
    with closing(connection(origin.hostname, origin.port, timeout=3)) as conn:
        conn.request("GET", path)
        response = conn.getresponse()
        if response.status != 200:
            return None, f"http_{response.status}"
        data = response.read(MAX_BYTES + 1)
        if len(data) > MAX_BYTES or not data.strip():
            return None, "invalid_size"
        return data.strip(), None


def number(value):
    return type(value) in (int, float) and math.isfinite(value)


def vector(value, size):
    return isinstance(value, list) and len(value) == size and all(map(number, value))


def fault_code(value):
    return type(value) is int and 0 <= value <= 0xffff


def check_state(state):
    """Return only allowlisted measurements and fixed issue names, never raw state."""
    issues, readings = [], {}
    if state.get("ok", True) is not True:
        issues.append("api_error")
    for key in ("sim_mode", "estop_active"):
        if state.get(key):
            issues.append(key)
    replay = state.get("replay")
    if isinstance(replay, dict) and replay.get("active"):
        issues.append("replay.active")

    def device(group, name, fields):
        devices = state.get(group)
        item = devices.get(name) if isinstance(devices, dict) else None
        if not isinstance(item, dict):
            issues.append(f"{group}.{name}.missing")
            return
        for flag in ("simulated", "estop_active", "alarm", "drag_active", "home_active",
                     "enabling", "joints_active", "ee_active", "macro_running"):
            if item.get(flag):
                issues.append(f"{name}.{flag}")
        readings[name] = {}
        for key, valid in fields.items():
            value = item.get(key)
            if key not in item:
                issues.append(f"{name}.{key}.missing")
            elif not valid(value):
                issues.append(f"{name}.{key}.invalid")
            elif key in ("connected", "error_code", "fault_code", "voltage_v",
                         "control_mode", "mit_preset", "ee_active"):
                readings[name][key] = value
                if key == "connected" and not value:
                    issues.append(f"{name}.disconnected")
                if key in ("error_code", "fault_code") and value:
                    issues.append(f"{name}.{key}")

    device("arms", "arm_0", {
        "connected": lambda v: type(v) is bool,
        "error_code": fault_code,
        "joints_deg": lambda v: vector(v, 6),
        "end_pose": lambda v: isinstance(v, dict) and vector(v.get("xyz_mm"), 3)
                    and vector(v.get("rpy_deg"), 3),
        # The firmware may have no IK feedback while idle.
        "native_ik_joints_deg": lambda v: v is None or vector(v, 6),
        "drag_params": lambda v: isinstance(v, dict) and number(v.get("kp")) and number(v.get("kd")),
        "mit_preset": lambda v: v in ("soft", "balanced", "crisp"),
        "ee_active": lambda v: type(v) is bool,
    })
    device("bases", "base_0", {
        "connected": lambda v: type(v) is bool,
        "voltage_v": lambda v: number(v) and v > 0,
        "fault_code": fault_code,
        "control_mode": lambda v: type(v) is int and 0 <= v <= 255,
    })
    return dict(ok=not issues, issues=issues, **readings)


def check_studio(url):
    try:
        origin = urlsplit(url)
        if (origin.scheme not in ("http", "https") or not origin.hostname or origin.port == 0
                or origin.username is not None or origin.path not in ("", "/")
                or origin.query or origin.fragment):
            raise ValueError
    except ValueError:
        return {"studio": dict(ok=False, error="invalid_url")}

    checks = {}
    for path in (*ASSETS, STATE):
        try:
            data, error = get(origin, path)
        except (OSError, http.client.HTTPException, ValueError, OverflowError):
            checks[path] = dict(ok=False, error="offline")
            return checks
        if error:
            checks[path] = dict(ok=False, error=error)
        elif path == STATE:
            try:
                state = json.loads(data)
                if not isinstance(state, dict):
                    raise ValueError
                checks[path] = check_state(state)
            except (ValueError, OverflowError, RecursionError):
                checks[path] = dict(ok=False, error="invalid_state")
        elif path == "/" and b"AGILEX Studio" not in data:
            checks[path] = dict(ok=False, error="wrong_page")
        elif path != "/" and data.startswith(b"<"):
            checks[path] = dict(ok=False, error="unexpected_html")
        else:
            checks[path] = dict(ok=True)
    return checks


def check_tests():
    # tests/ is not a package. Bare unittest discovery can silently run zero tests.
    try:
        result = subprocess.run(
            ["python3", "-m", "unittest", "discover", "-s", "tests"], cwd=ROOT,
            env=dict(os.environ, PYTHONDONTWRITEBYTECODE="1", NO_COLOR="1"),
            capture_output=True, timeout=600,
        )
    except (OSError, subprocess.TimeoutExpired):
        return dict(ok=False, error="test_runner_unavailable")
    # Do not forward test output, which can contain paths and device identities.
    output = result.stderr.decode("utf-8", errors="replace")
    summaries = re.findall(r"^Ran (\d+) tests? in .*?\n\s*(OK|FAILED)(?: \(([^)]*)\))?$", output, re.M)
    if not summaries:
        return dict(ok=False, error="no_test_summary")
    total, status, details = summaries[-1]
    total = int(total)
    excluded = sum(int(n) for n in re.findall(r"=(\d+)", details))
    passed = max(0, total - excluded)
    return dict(ok=result.returncode == 0 and status == "OK" and passed > 0,
                passed=passed, total=total)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--url", default="http://127.0.0.1:8790", help="Studio HTTP(S) origin")
    parser.add_argument("--check-files", action="store_true", help="Check local deliverables")
    parser.add_argument("--check-tests", action="store_true", help="Run unittest discovery in tests/")
    parser.add_argument("--json", action="store_true", help="Print a sanitized JSON summary")
    args = parser.parse_args(argv)
    checks = check_studio(args.url)
    if args.check_files:
        missing = [name for name in FILES if not (ROOT / name).is_file()]
        checks["files"] = dict(ok=not missing, total=len(FILES), missing=missing)
    if args.check_tests:
        checks["tests"] = check_tests()
    code = 0 if all(item["ok"] for item in checks.values()) else 1
    if any(item.get("error") in ("offline", "invalid_url") for item in checks.values()):
        code = 2
    if args.json:
        print(json.dumps(dict(ok=code == 0, exit_code=code, checks=checks)))
    else:
        for name, item in checks.items():
            details = {k: v for k, v in item.items() if k != "ok"}
            print("[PASS]" if item["ok"] else "[FAIL]", name, json.dumps(details) if details else "")
    return code


if __name__ == "__main__":
    raise SystemExit(main())
