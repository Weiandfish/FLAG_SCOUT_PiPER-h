"""Local Robot Studio server. Run with python3 -m deploy.robot_studio.server."""

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import logging
import mimetypes
from pathlib import Path
import re
from urllib.parse import unquote

from deploy.robot_studio.hardware_hub import HardwareHub, LiveDenied
from deploy.robot_studio.recorder import Conflict, DEFAULT_DIR

WEB_DIR = Path(__file__).with_name("web")
MAX_BODY = 64 * 1024


class StudioHandler(BaseHTTPRequestHandler):
    timeout = 10

    def _send(self, status, content_type, data):
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("X-Frame-Options", "DENY")
        self.end_headers()
        if self.command != "HEAD":
            self.wfile.write(data)

    def _json(self, status, **body):
        data = json.dumps(body, ensure_ascii=False, allow_nan=False).encode("utf-8")
        self._send(status, "application/json; charset=utf-8", data)

    def _body(self):
        if self.headers.get("Transfer-Encoding") or len(self.headers.get_all("Content-Length", [])) > 1:
            raise ValueError("无效的请求长度")
        size = int(self.headers.get("Content-Length", 0))
        if not 0 <= size <= MAX_BODY:
            raise ValueError("请求长度超出限制")
        if not size:
            return {}
        if self.headers.get_content_type() != "application/json":
            raise ValueError("请使用 application/json")
        data = json.loads(self.rfile.read(size).decode("utf-8"))
        if not isinstance(data, dict):
            raise ValueError("请求体必须为 JSON 对象")
        return data

    def _static(self, path):
        root = self.server.web_dir
        target = (root / ("index.html" if path == "/" else path[1:])).resolve()
        if not target.is_relative_to(root) or not target.is_file():
            raise FileNotFoundError
        mime = mimetypes.guess_type(target.name)[0] or "application/octet-stream"
        self._send(200, mime, target.read_bytes())

    def _dispatch(self):
        try:
            # Require same-origin browser requests, including empty POSTs.
            host = self.headers.get("Host", "")
            origin = self.headers.get("Origin")
            if (origin and origin != "http://" + host
                    or self.headers.get("Sec-Fetch-Site") == "cross-site"
                    or (self.server.server_address[0].startswith("127.")
                        and host.partition(":")[0] not in ("localhost", self.server.server_address[0]))):
                raise ValueError("拒绝跨站请求")
            path = unquote(self.path.split("?", 1)[0], errors="strict")
            if (not path.startswith("/") or "//" in path or "\\" in path or "\0" in path
                    or any(part in (".", "..") for part in path.split("/"))):
                raise FileNotFoundError
            hub = self.server.hub
            if self.command == "POST":
                if not path.startswith("/api/"):
                    raise FileNotFoundError
                result = hub.command(path[5:].split("/"), self._body())
            elif path == "/api/state":
                result = hub.state()
            elif match := re.fullmatch(r"/api/arm/([^/]+)/calib/status", path):
                result = hub.calib_status(match[1])
            elif path == "/api/recordings":
                result = {"items": hub.recorder.items()}
            elif path.startswith("/api/") or path == "/api":
                raise FileNotFoundError
            else:
                return self._static(path)
            self._json(200, ok=True, **result)
        except FileNotFoundError:
            self._json(404, ok=False, error="未找到接口、设备或文件")
        except LiveDenied as exc:
            self._json(403, ok=False, error=str(exc))
        except (Conflict, PermissionError) as exc:
            self._json(409, ok=False, error=str(exc))
        except (ValueError, TypeError, KeyError, OverflowError, RecursionError) as exc:
            self._json(400, ok=False, error=str(exc) or "参数无效")
        except (BrokenPipeError, ConnectionResetError):
            pass
        except Exception:
            logging.exception("Robot Studio request failed")
            self._json(500, ok=False, error="服务器内部错误")

    do_GET = do_HEAD = do_POST = _dispatch

    def log_message(self, fmt, *args):
        logging.debug(fmt, *args)


class StudioServer(ThreadingHTTPServer):
    def __init__(self, address, *, web_dir=WEB_DIR, **options):
        self.web_dir = Path(web_dir).resolve()
        super().__init__(address, StudioHandler)
        try:
            self.hub = HardwareHub(**options)
        except Exception:
            super().server_close()
            raise

    def server_close(self):
        super().server_close()
        if hasattr(self, "hub"):
            self.hub.close()


def create_server(host="127.0.0.1", port=8765, *, recordings_dir=DEFAULT_DIR,
                  live_readonly=False, allow_live_arm=False, web_dir=WEB_DIR, gravity_calib=None):
    return StudioServer((host, port), recordings_dir=recordings_dir, web_dir=web_dir,
                        live_readonly=live_readonly, allow_live_arm=allow_live_arm,
                        gravity_calib=gravity_calib)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--recordings-dir", type=Path, default=DEFAULT_DIR)
    parser.add_argument("--live-readonly", action="store_true", help="只读轮询已登记的 USB-CAN 设备")
    parser.add_argument("--allow-live-arm", action="store_true",
                        help="LIVE ARMED 后允许 arm_0 真机拖动和回零，已连接时还允许关节、夹爪、末端运动和 MIT 保持，底盘始终只读")
    parser.add_argument("--gravity-calib", type=Path,
                        help="标定开始时热加载的本地实测模型 JSON。未指定时只做离线演示拟合")
    args = parser.parse_args(argv)
    with create_server(**vars(args)) as server:
        host, port = server.server_address
        mode = "LIVE READONLY" if args.live_readonly else "SIMULATION / PREVIEW"
        if args.allow_live_arm:
            mode = "PiPER-H LIVE CONTROL AVAILABLE / SCOUT READ ONLY"
        print(f"Robot Studio  http://{host}:{port}/  {mode}  ARMED=false", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
