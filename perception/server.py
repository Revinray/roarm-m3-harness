"""GPU perception HTTP service for the Windows-side arm code.

Binds 127.0.0.1:8770. This is not the arm server (that one is the repo-root
server.py on port 8765). This process does not open cameras or COM ports.

    GET  /health
    POST /detect   {"image_path": "...", "queries": ["teal mints box"], "score_thr": 0.15}
    POST /segment  {"image_path": "...", "bbox": [x1, y1, x2, y2]}

image_path may be a WSL path or \\\\wsl.localhost\\Ubuntu\\home\\revin\\...
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
os.environ.setdefault("TOKENIZERS_PARALLELISM", "false")

import detect  # noqa: E402


def _read_json(handler: BaseHTTPRequestHandler) -> dict:
    length = int(handler.headers.get("Content-Length", "0") or 0)
    if length > 1_000_000:
        raise ValueError("request body is too large")
    raw = handler.rfile.read(length) if length else b"{}"
    body = json.loads(raw.decode("utf-8") or "{}")
    if not isinstance(body, dict):
        raise ValueError("JSON body must be an object")
    return body


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def do_GET(self):  # noqa: N802
        path = self.path.split("?", 1)[0]
        if path != "/health":
            return self._send(404, {"ok": False, "error": "not found"})
        self._send(200, detect.health())

    def do_POST(self):  # noqa: N802
        path = self.path.split("?", 1)[0]
        try:
            body = _read_json(self)
            if path == "/detect":
                if "queries" not in body:
                    raise ValueError("queries is required")
                score = body.get("score_thr", 0.15)
                t0 = time.perf_counter()
                rows = detect.detect(body["image_path"], body["queries"], score_thr=float(score))
                payload = {"ok": True, "detections": rows, "infer_ms": round((time.perf_counter() - t0) * 1000.0, 1)}
            elif path == "/segment":
                if "bbox" not in body:
                    raise ValueError("bbox is required")
                t0 = time.perf_counter()
                result = detect.segment(body["image_path"], body["bbox"])
                payload = {"ok": True, **result, "infer_ms": round((time.perf_counter() - t0) * 1000.0, 1)}
            else:
                return self._send(404, {"ok": False, "error": "not found"})
        except KeyError as exc:
            return self._send(400, {"ok": False, "error": f"missing {exc}"})
        except FileNotFoundError as exc:
            return self._send(400, {"ok": False, "error": str(exc)})
        except (ValueError, json.JSONDecodeError) as exc:
            return self._send(400, {"ok": False, "error": str(exc)})
        except Exception as exc:  # inference failures stay visible to the caller
            return self._send(500, {"ok": False, "error": f"{type(exc).__name__}: {exc}"})
        self._send(200, payload)

    def do_OPTIONS(self):  # noqa: N802
        self.send_response(204)
        self._cors()
        self.send_header("Content-Length", "0")
        self.end_headers()

    def _send(self, status: int, payload: dict) -> None:
        data = json.dumps(payload).encode("utf-8")
        self.send_response(status)
        self._cors()
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _cors(self) -> None:
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")

    def log_message(self, fmt: str, *args) -> None:
        sys.stderr.write("%s %s\n" % (time.strftime("%H:%M:%S"), fmt % args))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8770)
    args = parser.parse_args()
    with detect._lock:
        detect._ensure_models()
    # One request at a time, on the main thread. CUDA stays fast that way.
    server = HTTPServer((args.host, args.port), Handler)
    print(f"perception server on http://{args.host}:{args.port}", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
