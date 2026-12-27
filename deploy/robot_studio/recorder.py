"""Timestamped JSONL snapshots and a monotonic, display-only replay clock."""

from bisect import bisect_right
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import re
import time

DEFAULT_DIR = Path(__file__).with_name("recordings")
SAMPLE_PERIOD = 1 / 15


class Conflict(RuntimeError):
    """The current studio state precludes the requested action."""


def _path(directory, name):
    if not isinstance(name, str) or not re.fullmatch(r"[\w-][\w .-]{0,79}", name) or ".." in name:
        raise ValueError("录制名称只能包含文字、数字、空格、点、短横线和下划线")
    path = directory / (name + ".jsonl")
    if path.is_symlink() or directory.is_symlink():
        raise ValueError("录制路径不能是符号链接")
    return path


class Recorder:
    """Driven by the hub tick. The hub serializes start/sample/stop."""

    def __init__(self, directory=DEFAULT_DIR):
        self.directory = Path(directory)
        self._file = None
        self.name = None
        self.frames = 0
        self.duration_s = 0.0

    @property
    def active(self):
        return self._file is not None

    def state(self):
        return dict(active=self.active, name=self.name, frames=self.frames,
                    duration_s=self.duration_s)

    def start(self, name, snapshot):
        if self.active:
            raise Conflict("正在录制")
        if name is None or name == "":
            name = datetime.now().strftime("studio_%Y%m%d_%H%M%S_%f")
        path = _path(self.directory, name)
        self.directory.mkdir(parents=True, exist_ok=True)
        try:
            self._file = path.open("x", encoding="utf-8")
        except FileExistsError:
            raise Conflict("同名录制已存在") from None
        self.name = name
        self.frames = 0
        self._start = time.monotonic()
        self.sample(snapshot, self._start)

    def due(self, now):
        return self.active and now >= self._next

    def sample(self, snapshot, now):
        elapsed = now - self._start
        try:
            line = json.dumps(dict(t=elapsed, ts=time.time(), **snapshot),
                              ensure_ascii=False, allow_nan=False, separators=(",", ":"))
            self._file.write(line + "\n")
            self._file.flush()
        except Exception:
            self.stop()
            raise
        self.frames += 1
        self.duration_s = elapsed
        self._next = self._start + (int(elapsed / SAMPLE_PERIOD) + 1) * SAMPLE_PERIOD

    def stop(self):
        if self.active:
            stream, self._file = self._file, None
            stream.close()
        return self.state()

    def items(self):
        items = []
        for path in self.directory.glob("*.jsonl"):
            try:
                path = _path(self.directory, path.stem)
                if not path.is_file():
                    continue
                info = path.stat()
                with path.open("rb") as stream:
                    first = stream.readline()
                    if not first:
                        continue
                    created = json.loads(first).get("ts", info.st_mtime)
                    count, last = 1, first
                    for last in stream:
                        count += 1
                    duration = json.loads(last)["t"]
                    if not math.isfinite(duration):
                        continue
                items.append(dict(name=path.stem, frames=count, duration_s=duration,
                                  size_bytes=info.st_size,
                                  created_at=datetime.fromtimestamp(created, timezone.utc).isoformat()))
            except (ValueError, OSError, KeyError, OverflowError, TypeError, AttributeError, RecursionError):
                continue
        return sorted(items, key=lambda it: it["created_at"], reverse=True)


class Replay:
    """Index offsets instead of retaining a full session in memory. No SDK calls."""

    def __init__(self, directory, name, speed=1.0, loop=False):
        if type(speed) not in (int, float) or not 0.25 <= speed <= 2:
            raise ValueError("speed 必须在 0.25 到 2 之间")
        if type(loop) is not bool:
            raise ValueError("loop 必须为布尔值")
        path = _path(directory, name)
        if not path.is_file():
            raise FileNotFoundError("录制不存在")
        self.name, self.speed, self.loop = name, speed, loop
        self._times, self._offsets = [], []
        self._stream = path.open("rb")
        try:
            offset = 0
            for line in self._stream:
                frame = json.loads(line)
                t = frame["t"]
                if (type(t) not in (float, int) or not math.isfinite(t)
                        or (t <= self._times[-1] if self._times else t != 0)):
                    raise ValueError("录制时间戳无效")
                for group, prefix in (("arms", "arm"), ("bases", "base")):
                    if not all(isinstance(frame[group][f"{prefix}_{i}"], dict) for i in (0, 1)):
                        raise ValueError("录制设备数据无效")
                self._times.append(t)
                self._offsets.append(offset)
                offset += len(line)
            if not self._times:
                raise ValueError("录制为空")
        except Exception:
            self.close()
            raise
        self.duration_s = self._times[-1]
        # Give the last frame a full sample interval, even in a one-frame loop.
        self._period = self.duration_s + SAMPLE_PERIOD
        self.seek(0)

    def seek(self, progress):
        if type(progress) not in (int, float) or not 0 <= progress <= 1:
            raise ValueError("progress 必须在 0 到 1 之间")
        self._origin = time.monotonic() - progress * self.duration_s / self.speed

    def finished(self):
        return not self.loop and (time.monotonic() - self._origin) * self.speed >= self._period

    def read(self):
        elapsed = (time.monotonic() - self._origin) * self.speed
        if self.loop:
            elapsed %= self._period
        index = bisect_right(self._times, elapsed) - 1
        self._stream.seek(self._offsets[index])
        frame = json.loads(self._stream.readline())
        state = dict(active=elapsed < self._period, name=self.name, speed=self.speed,
                     loop=self.loop, progress=min(1.0, elapsed / (self.duration_s or self._period)),
                     duration_s=self.duration_s, frames=len(self._times), preview_only=True)
        return state, {"arms": frame["arms"], "bases": frame["bases"]}

    def close(self):
        self._stream.close()
