"""Host-side compute service for the flow (docs/current/53): /api/v1/plan, /map and /scene.

    python src/tools/compute_server.py            # on the computer, with the repo's app/ code (default port 8771;
                                                 # 8770 is the simulator's -- console URL)

Runs the same `app/` code as the board. The board sends its tuning with every request, so the field values
(place_offset_m, planned_bin_xy_m, air/slow_descend) travel with the job; `code_version` and `config_hash` are
checked both ways, and a mismatch is refused so the board falls back to computing locally. The identity is
computed once at startup: code updated on disk without restarting the service would still run the old bytes, so
the hash must not move until the process does.

Standard library only: no dependency the board does not already have.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

SRC = Path(__file__).resolve().parents[1]
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

import compute  # noqa: E402
from planning.collision_map import CollisionMap  # noqa: E402

MAX_BODY = 32 * 1024 * 1024          # a scan's views + images (10 views, base64 JPEGs) is ~0.6 MB; room to spare


IDENTITY: dict | None = None        # fixed at startup by main(); a test calling Handler directly computes it


def compute_identity() -> dict:
    """Read the code/config hashes from disk (once, at startup)."""
    return dict(code_version=compute.code_version(), config_hash=compute.config_hash())


def _identity() -> dict:
    if IDENTITY is not None:
        return IDENTITY
    return compute_identity()


class Handler(BaseHTTPRequestHandler):
    server_version = "arm-compute/1"
    protocol_version = "HTTP/1.1"

    # -------------------------------------------------------------------------------------------- plumbing
    def _send(self, status: int, payload: dict) -> None:
        body = json.dumps(payload, ensure_ascii=True).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, fmt, *args):        # the request log is ours, not BaseHTTPRequestHandler's
        pass

    def _say(self, line: str) -> None:
        print(f"{time.strftime('%H:%M:%S')} {line}", flush=True)

    # ------------------------------------------------------------------------------------------- endpoints
    def do_GET(self) -> None:                # noqa: N802
        if self.path.rstrip("/") == "/api/v1/health":
            self._send(200, dict(ok=True, server=_identity()))
        else:
            self._send(404, dict(ok=False, error="not found"))

    def do_POST(self) -> None:               # noqa: N802
        kind = self.path.rstrip("/").rsplit("/", 1)[-1]
        if kind not in ("plan", "map", "scene"):
            self._send(404, dict(ok=False, error="not found"))
            return
        try:
            length = int(self.headers.get("Content-Length") or 0)
            if not 0 < length <= MAX_BODY:
                raise ValueError(f"body length {length}")
            body = json.loads(self.rfile.read(length).decode("utf-8"))
        except Exception as exc:             # noqa: BLE001
            self._send(400, dict(ok=False, error=f"bad body: {exc}"))
            return
        who = body.get("client") or {}
        if who.get("code_version") and who["code_version"] != _identity()["code_version"]:
            self._send(409, dict(ok=False, error="version_mismatch", server=_identity()))
            return
        if who.get("config_hash") and who["config_hash"] != _identity()["config_hash"]:
            self._send(409, dict(ok=False, error="config_mismatch", server=_identity()))
            return
        began = time.perf_counter()
        try:
            if kind == "plan":
                attempts: list = []
                result = compute.run_plan(CollisionMap.load(body["collision_map"]), body["task"],
                                          body.get("tuning"), attempts)
                extra = dict(attempts=attempts)
                note = f"ok={result.get('ok')} steps={len(result.get('steps') or [])}"
            elif kind == "scene":
                result = compute.run_scene(body.get("views") or [], body.get("images") or {}, body.get("tuning"),
                                           body.get("run"))
                extra = {}
                note = f"cubes={len(result.get('cubes') or [])} views={len(body.get('views') or [])}"
            else:
                m = compute.run_map(body["located"], body.get("extra_boxes"), body.get("cell_m"), body.get("tuning"))
                result, extra = m.to_dict(), {}
                note = f"objects={len(m.objects)} shape={list(m.shape)}"
        except Exception as exc:             # noqa: BLE001
            self._say(f"{kind} failed: {type(exc).__name__}: {exc}")
            self._send(500, dict(ok=False, error=f"{type(exc).__name__}: {exc}"))
            return
        seconds = round(time.perf_counter() - began, 3)
        self._say(f"{kind} {seconds}s {note}")
        self._send(200, dict(ok=True, seconds=seconds, server=_identity(), result=result, **extra))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8771)       # 8770 is the simulator's console port
    args = ap.parse_args()
    global IDENTITY
    IDENTITY = compute_identity()
    ident = IDENTITY
    srv = ThreadingHTTPServer((args.host, args.port), Handler)
    print(f"compute service on http://{args.host}:{args.port}  code {ident['code_version']} "
          f"config {ident['config_hash']}", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
