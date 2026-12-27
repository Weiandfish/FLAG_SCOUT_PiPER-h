"""SCOUT MINI CAN V2 bridge. Import and construction perform no device I/O."""

import math
import struct
import threading
import time


SCOUT_SERIAL = "0049003E4548570120353731"
SCOUT_BITRATE = 500_000
SCOUT_WHEEL_PROFILES = {
    "standard": dict(allow_vy=False, max_vx=0.35, max_vy=0.0, max_wz=0.80,
                     max_accel_vx=0.6, max_accel_wz=1.5),
    "omni": dict(allow_vy=True, max_vx=0.35, max_vy=0.30, max_wz=0.80,
                 max_accel_vx=0.6, max_accel_vy=0.5, max_accel_wz=1.5),
}
_PERIOD = 0.025
_STATUS_TIMEOUT = 0.5
_AXES = ("vx", "wz", "vy")
_ZERO = (0.0, 0.0, 0.0)


def _finite(value):
    if type(value) not in (int, float):
        raise ValueError("Expected a finite number")
    try:
        value = float(value)
    except OverflowError as exc:
        raise ValueError("Number out of range") from exc
    if not math.isfinite(value):
        raise ValueError("Expected a finite number")
    return value


def _limit(value, bound):
    return max(-bound, min(bound, value))


def pack_mode_frame(mode):
    if type(mode) is not int or mode not in (0, 1):
        raise ValueError("Expected standby (0) or CAN (1)")
    return 0x421, bytes([mode]) + bytes(7)


def pack_motion_frame(vx, wz, vy=0.0):
    """Body velocities in m/s and rad/s. Steering is always zero."""
    values = [round(_finite(v) * 1000) for v in (vx, wz, vy)]
    return 0x111, struct.pack(">hhhh", *values, 0)


def parse_system_state(data):
    state, mode, voltage, error = struct.unpack_from(">BBHH", data)
    return dict(vehicle_state=state, control_mode=mode, voltage_v=voltage / 10,
                error_code=error)


def parse_motion_state(data):
    vx, wz, vy, steer = struct.unpack(">hhhh", data)
    return dict(vx=vx / 1000, wz=wz / 1000, vy=vy / 1000, steer=steer / 1000)


class LiveScoutBridge:
    """Single-session bridge with a 40 Hz worker and synchronous stops.

    An injected bus implements CandleLight's drain(callback, budget),
    device.write(endpoint, packet, timeout) and close(). The bridge owns it
    from connect() until close(). Arming alone never requests CAN control.
    """

    def __init__(self, bus=None, *, watchdog_s=0.25, standby_after_s=1.5):
        self._watchdog = _finite(watchdog_s)
        self._standby_after = _finite(standby_after_s)
        if min(self._watchdog, self._standby_after) <= 0:
            raise ValueError("Timeouts must be positive")
        if bus is None:
            from .live_piper import _USB_LOCK
            self._lock = _USB_LOCK
        else:
            self._lock = threading.RLock()
        self._injected = bus
        self._bus = self._worker = None
        self._closed = threading.Event()
        self._profile = "standard"
        self._armed = self._can = self._tripped = False
        self._system = dict(vehicle_state=None, control_mode=None, voltage_v=None, error_code=None)
        self._motion = dict(vx=None, wz=None, vy=None, steer=None)
        self._last_rx = self._last_status = None
        self._alarm = self._fault = None
        self._target = self._output = _ZERO
        self._deadline = self._idle_at = self._last_step = None

    def connect(self):
        with self._lock:
            if self._closed.is_set():
                raise RuntimeError("SCOUT bridge closed")
            if self._bus is not None:
                return self
            if self._injected is None:
                from .live_piper import CandleLight
                # Normal CAN ACK, no application frames until commanded.
                self._bus = CandleLight.connect(SCOUT_SERIAL, SCOUT_BITRATE, silent=False)
            else:
                self._bus = self._injected
            try:
                self._bus.drain(self._receive, 0.01)
                self._worker = threading.Thread(target=self._run, name="scout-rx", daemon=True)
                self._worker.start()
            except Exception:
                bus, self._bus = self._bus, None
                self._closed.set()
                bus.close()
                raise
        return self

    def _receive(self, ident, data):
        if ident == 0x211:
            self._system = parse_system_state(data)
            self._last_status = time.monotonic()
            error = self._system["error_code"]
            if error:
                self._alarm = f"SCOUT fault 0x{error:04X}"
                if self._armed:
                    # Preserve even a transient fault within one drain batch.
                    self._fault = self._alarm
        elif ident == 0x221:
            self._motion = parse_motion_state(data)
        else:
            return
        self._last_rx = time.monotonic()

    def _send(self, frame):
        ident, data = frame
        packet = struct.pack("<IIB3x8s", 0, ident, 8, data)
        try:
            n = self._bus.device.write(0x02, packet, timeout=150)
            if n is not None and n != len(packet):
                raise OSError("Incomplete USB-CAN write")
        finally:
            self._bus.drain(self._receive, 0.003)

    def _stop(self, *, standby):
        """Bypass the ramp. A failed zero also forces disarm and standby."""
        self._target = self._output = _ZERO
        self._deadline = self._last_step = None
        try:
            if self._bus is not None:
                self._send(pack_motion_frame(*_ZERO))
        except Exception as exc:
            standby = True
            self._alarm = f"SCOUT stop failed: {exc}"
            raise
        finally:
            if standby or self._fault:
                self._armed = self._can = False
                self._idle_at = None
                if self._bus is not None:
                    try:
                        self._send(pack_mode_frame(0))
                    except Exception as exc:
                        self._alarm = f"SCOUT standby failed: {exc}"
                        raise

    def _expire(self, now):
        idle = self._idle_at is not None and now >= self._idle_at
        expired = self._deadline is not None and now >= self._deadline
        if expired:
            self._tripped = True
        if idle or expired:
            self._stop(standby=idle)

    def _check_status(self):
        if self._bus is None or not self._worker.is_alive():
            raise RuntimeError("SCOUT disconnected")
        if self._system["error_code"] or self._fault:
            raise RuntimeError(self._fault or f"SCOUT fault 0x{self._system['error_code']:04X}")
        if self._last_status is None or time.monotonic() - self._last_status > _STATUS_TIMEOUT:
            raise RuntimeError("Missing or stale SCOUT 0x211")

    def set_wheel_profile(self, profile):
        if profile not in ("standard", "omni"):
            raise ValueError("Expected standard or omni")
        with self._lock:
            if profile != self._profile:
                if self._armed:
                    self._stop(standby=False)
                self._profile = profile

    def set_armed(self, armed):
        if type(armed) is not bool:
            raise ValueError("armed must be a bool")
        with self._lock:
            if not armed:
                self._stop(standby=True)
            elif not self._armed:
                self._fault = None
                self._check_status()
                self._alarm = None
                self._tripped = False
                self._armed = True

    def command_velocity(self, vx, wz, vy=0.0, *, hold_s=0.5):
        """Refresh the velocity target. Both hold and watchdog deadlines apply."""
        with self._lock:
            # A late refresh between worker ticks must not mask a missed deadline.
            now = time.monotonic()
            self._expire(now)
            self._check_status()
            if not self._armed:
                raise RuntimeError("SCOUT is not armed")
            vx, wz, vy, hold_s = map(_finite, (vx, wz, vy, hold_s))
            profile = SCOUT_WHEEL_PROFILES[self._profile]
            if not profile["allow_vy"] and abs(vy) > 1e-6:
                raise ValueError("Lateral velocity vy requires the omni wheel profile")
            self._target = tuple(_limit(v, profile["max_" + axis])
                                 for axis, v in zip(_AXES, (vx, wz, vy)))
            if self._deadline is None:
                self._last_step = now
            self._deadline = now + min(self._watchdog, max(0.05, min(5.0, hold_s)))
            self._idle_at = now + self._standby_after
            self._tripped = False

    def _advance(self):
        self._check_status()
        now = time.monotonic()
        self._expire(now)
        if self._deadline is None:
            return
        if not self._can:
            self._send(pack_mode_frame(1))
            self._can = True
            # A mode write can return new status or consume the remaining hold.
            self._check_status()
            now = time.monotonic()
            self._expire(now)
            if self._deadline is None:
                return
        dt = min(_PERIOD, now - self._last_step)
        self._last_step = now
        profile = SCOUT_WHEEL_PROFILES[self._profile]
        self._output = tuple(
            current + _limit(target - current, profile.get("max_accel_" + axis, 0) * dt)
            for axis, current, target in zip(_AXES, self._output, self._target)
        )
        self._send(pack_motion_frame(*self._output))
        self._check_status()

    def _run(self):
        while not self._closed.is_set():
            start = time.monotonic()
            with self._lock:
                if self._closed.is_set():
                    return
                try:
                    self._bus.drain(self._receive, 0.003)
                    if self._armed:
                        self._advance()
                except Exception as exc:
                    self._alarm = str(exc)
                    if self._armed:
                        try:
                            self._stop(standby=True)
                        except Exception:
                            return
                    else:
                        return
            self._closed.wait(max(0, start + _PERIOD - time.monotonic()))

    def estop(self):
        with self._lock:
            self._alarm = "SCOUT emergency stop"
            self._stop(standby=True)

    def close(self):
        try:
            with self._lock:
                if self._closed.is_set():
                    return
                self._closed.set()
                try:
                    self._stop(standby=True)
                finally:
                    bus, self._bus = self._bus, None
                    if bus is not None:
                        bus.close()
        finally:
            if self._worker is not None and self._worker.is_alive():
                self._worker.join(timeout=1)

    def snapshot(self):
        """Measured velocities, ramped commands and clamped targets in SI units."""
        with self._lock:
            age = None if self._last_rx is None else time.monotonic() - self._last_rx
            return dict(
                connected=self._bus is not None and self._worker.is_alive(),
                armed=self._armed, wheel_profile=self._profile,
                allow_vy=SCOUT_WHEEL_PROFILES[self._profile]["allow_vy"],
                **self._system, **self._motion,
                cmd_vx=self._output[0], cmd_wz=self._output[1], cmd_vy=self._output[2],
                target_vx=self._target[0], target_wz=self._target[1], target_vy=self._target[2],
                watchdog_tripped=self._tripped, alarm=self._alarm, rx_age_s=age,
            )
