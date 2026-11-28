"""Zero-dependency HTTP server & JSON API for the CCPP Web Visual Simulator."""

from __future__ import annotations

import argparse
import json
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Dict, List

from ccpp.acm import ACMPlanner
from ccpp.baselines import BAStarPlanner, STCPlanner
from ccpp.grid import GridMap
from ccpp.maps import get_all_maps

WEB_DIR = Path(__file__).resolve().parent / "web"


def _make_planner(algorithm: str, radius: int):
    algo = algorithm.upper()
    if algo == "ACM-LOS":
        return ACMPlanner(sensor_mode="LOS", sensor_radius=radius)
    if algo == "ACM-OFS":
        return ACMPlanner(sensor_mode="OFS", sensor_radius=radius)
    if algo == "BA*":
        return BAStarPlanner(sensor_mode="LOS", sensor_radius=radius)
    if algo == "STC":
        return STCPlanner(sensor_mode="LOS", sensor_radius=radius)
    raise ValueError(f"Unsupported algorithm: {algorithm}")


class SimulatorHandler(SimpleHTTPRequestHandler):
    """Serves static web assets and CCPP simulation JSON endpoints."""

    def __init__(self, *args: Any, **kwargs: Any) -> None:
        super().__init__(*args, directory=str(WEB_DIR), **kwargs)

    def _send_json(self, payload: Any, status: int = 200) -> None:
        body = json.dumps(payload).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _read_json(self) -> Dict[str, Any]:
        length = int(self.headers.get("Content-Length", "0"))
        raw = self.rfile.read(length) if length > 0 else b"{}"
        return json.loads(raw.decode("utf-8"))

    def do_GET(self) -> None:
        if self.path == "/api/maps":
            maps = get_all_maps()
            data = [
                {
                    "name": m.name,
                    "group": m.group,
                    "description": m.description,
                    "rows": m.rows,
                    "cols": m.cols,
                    "start": [m.start[0], m.start[1]],
                    "grid": m.grid,
                }
                for m in maps.values()
            ]
            self._send_json({"maps": data})
            return
        super().do_GET()

    def do_POST(self) -> None:
        try:
            body = self._read_json()
            if self.path == "/api/simulate":
                radius = int(body.get("sensor_radius", 5))
                algorithm = str(body.get("algorithm", "ACM-LOS"))
                if "custom_grid" in body and body["custom_grid"]:
                    raw_start = body.get("start", [2, 2])
                    env = GridMap(
                        name=str(body.get("map_name", "Custom")),
                        grid=body["custom_grid"],
                        start=(int(raw_start[0]), int(raw_start[1])),
                        description="Custom edited grid",
                        group="Custom",
                    )
                else:
                    env = get_all_maps()[str(body.get("map_name", "E3"))]

                planner = _make_planner(algorithm, radius)
                res = planner.run(env)
                self._send_json(res.to_dict())
                return

            if self.path == "/api/benchmark":
                radius = int(body.get("sensor_radius", 5))
                map_names: List[str] = body.get("map_names") or ["E1", "E2", "E3", "E4"]
                all_maps = get_all_maps()
                rows: List[Dict[str, Any]] = []
                for name in map_names:
                    if name not in all_maps:
                        continue
                    env = all_maps[name]
                    for algo in ("ACM-LOS", "ACM-OFS", "BA*", "STC"):
                        res = _make_planner(algo, radius).run(env)
                        rows.append(res.summary_dict())
                self._send_json({"results": rows})
                return

            self._send_json({"error": "Not found"}, status=404)
        except Exception as exc:
            self._send_json({"error": str(exc)}, status=400)


def main() -> None:
    parser = argparse.ArgumentParser(description="CCPP Web Visual Simulator Server")
    parser.add_argument("--host", default="127.0.0.1", help="Bind host")
    parser.add_argument("--port", type=int, default=8080, help="Bind port")
    args = parser.parse_args()

    server = ThreadingHTTPServer((args.host, args.port), SimulatorHandler)
    print(f"CCPP Simulator running at http://{args.host}:{args.port}")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
