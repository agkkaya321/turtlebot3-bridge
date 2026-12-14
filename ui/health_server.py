"""Read-only NextStep Health web server for phone and desktop browsers.

Runs strictly on the host computer (Mac) using only the Python standard library
so the robot consumes zero extra memory and stays isolated from LAN clients.
"""

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import mimetypes
from pathlib import Path
import socket
import sys
from urllib.parse import urlparse

HERE = Path(__file__).resolve().parent
CLIENT_DIR = HERE.parent / "client"
if str(CLIENT_DIR) not in sys.path:
    sys.path.insert(0, str(CLIENT_DIR))

from next_step.session.storage import (
    DEFAULT_LIVE_MAX_AGE_S,
    DEFAULT_LIVE_PATH,
    DEFAULT_SESSIONS_PATH,
    build_dashboard_payload,
    load_live_session,
    load_sessions,
    preview_sessions,
)

WEB_MANIFEST = {
    "name": "NextStep Health",
    "short_name": "NextStep",
    "start_url": "/",
    "display": "standalone",
    "background_color": "#F2F2F7",
    "theme_color": "#FF5A36",
}


def detect_lan_ip() -> str | None:
    """Return the primary local LAN IPv4 address without sending network traffic."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.connect(("192.0.2.1", 80))
        ip = sock.getsockname()[0]
        if ip and not ip.startswith("127."):
            return ip
    except OSError:
        return None
    finally:
        sock.close()
    return None


def make_handler(*, sessions_path: Path, live_path: Path, preview: bool = False,
                 live_max_age_s: float = DEFAULT_LIVE_MAX_AGE_S):
    """Build a read-only HTTP request handler bound to the configured storage paths."""

    class HealthHandler(BaseHTTPRequestHandler):
        server_version = "NextStepHealth/1"

        def log_message(self, fmt, *args):
            pass

        def _send(self, code: int, body, content_type: str = "application/json; charset=utf-8"):
            data = body if isinstance(body, bytes) else json.dumps(body, allow_nan=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            try:
                self.end_headers()
                self.wfile.write(data)
            except (BrokenPipeError, ConnectionResetError):
                self.close_connection = True

        def do_GET(self):
            path = urlparse(self.path).path
            if path in ("/", "/health.html"):
                return self._send(200, (HERE / "health.html").read_bytes(), "text/html; charset=utf-8")
            if path == "/manifest.webmanifest":
                return self._send(200, WEB_MANIFEST, "application/manifest+json; charset=utf-8")
            if path.startswith("/assets/"):
                asset = (HERE / path.lstrip("/")).resolve()
                if not asset.is_relative_to(HERE / "assets") or not asset.is_file():
                    return self._send(404, {"error": "Not found"})
                mime = mimetypes.guess_type(asset.name)[0] or "application/octet-stream"
                return self._send(200, asset.read_bytes(), mime)
            if path == "/api/sessions":
                if preview:
                    completed, live = preview_sessions()
                    payload = build_dashboard_payload(completed, live, preview=True)
                else:
                    completed = load_sessions(sessions_path)
                    live = load_live_session(live_path, max_age_s=live_max_age_s)
                    payload = build_dashboard_payload(completed, live, preview=False)
                return self._send(200, payload)
            return self._send(404, {"error": "Not found"})

        def _method_not_allowed(self):
            self._send(405, {"error": "Read-only Health dashboard: GET only"})

        do_POST = _method_not_allowed
        do_PUT = _method_not_allowed
        do_DELETE = _method_not_allowed
        do_PATCH = _method_not_allowed

    return HealthHandler


def create_server(host: str = "0.0.0.0", port: int = 8081, *,
                  sessions_path: Path | str = DEFAULT_SESSIONS_PATH,
                  live_path: Path | str = DEFAULT_LIVE_PATH,
                  preview: bool = False,
                  live_max_age_s: float = DEFAULT_LIVE_MAX_AGE_S) -> ThreadingHTTPServer:
    handler = make_handler(
        sessions_path=Path(sessions_path),
        live_path=Path(live_path),
        preview=preview,
        live_max_age_s=live_max_age_s,
    )
    server = ThreadingHTTPServer((host, port), handler)
    server.daemon_threads = True
    return server


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="0.0.0.0",
                        help="Bind address (default: 0.0.0.0 so phones on the same Wi-Fi can connect).")
    parser.add_argument("--port", type=int, default=8081,
                        help="HTTP port for the Health UI (default: 8081).")
    parser.add_argument("--sessions", default=str(DEFAULT_SESSIONS_PATH),
                        help="Path to the completed sessions JSON file.")
    parser.add_argument("--live", default=str(DEFAULT_LIVE_PATH),
                        help="Path to the live session snapshot JSON file.")
    parser.add_argument("--preview", action="store_true",
                        help="Serve realistic sample sessions for offline UI preview.")
    return parser


def main(argv=None) -> None:
    args = build_parser().parse_args(argv)
    server = create_server(
        host=args.host,
        port=args.port,
        sessions_path=args.sessions,
        live_path=args.live,
        preview=args.preview,
    )
    actual_port = server.server_address[1]
    mode = "preview sample data" if args.preview else f"sessions={args.sessions}"
    print(f"NextStep Health UI (read-only, {mode})", flush=True)
    print(f"  Computer : http://127.0.0.1:{actual_port}", flush=True)
    if args.host in ("0.0.0.0", ""):
        lan_ip = detect_lan_ip()
        if lan_ip:
            print(f"  Phone    : http://{lan_ip}:{actual_port}", flush=True)
        else:
            print(f"  Phone    : http://<THIS_MAC_LAN_IP>:{actual_port}", flush=True)
    else:
        print(f"  Address  : http://{args.host}:{actual_port}", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nNextStep Health UI stopped.", flush=True)
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
