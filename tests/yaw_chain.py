"""Run with python -B tests/yaw_chain.py. Requires Node and a host C++17 compiler.

Production event handlers -> station -> firmware, entirely offline. Synthetic
attitude samples exercise the UI. The native mixer is held level at zero yaw
rate to check the signs of the resulting motor differentials, not dynamics.
"""

import json
import os
import shutil
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
WORK = ROOT / ".host" / "yaw_check"
sys.dont_write_bytecode = True
sys.path.insert(0, str(ROOT))
import gcs_server as g  # noqa: E402
from test_gcs import packet  # noqa: E402


def station_packets(events):
    """Each case can issue multiple HTTP events inside one radio period."""
    now = [3.0]
    stopped = []

    class FakeDrone:
        @staticmethod
        def post(path, timeout):
            if path == "/api/arm?on=1&seq=101&proto=2&boot=42":
                return station.receive_udp(packet(arm=1, ms=3001, seq=101))
            if path == "/api/stop?seq=102":
                stopped.append(station.next_packet())
                return station.receive_udp(packet(seq=102, ms=round(now[0] * 1000) + 1))
            raise AssertionError(f"Unexpected transport request {path}")

    station = g.Station(FakeDrone(), clock=lambda: now[0])
    station.receive_udp(packet())
    station.arm("fixture", station.snapshot()["armToken"])
    station.motion("fixture", 101, 0, (0, 0, 0, 1, 0, 45))
    handler = SimpleNamespace(
        station=station,
        server=SimpleNamespace(server_address=("127.0.0.1", 8090)),
        command="POST",
        headers={"Host": "127.0.0.1:8090", "Origin": "http://127.0.0.1:8090"},
    )
    for sample in events:
        now[0] += 0.020
        station.receive_udp(packet(arm=1, ms=round(now[0] * 1000), seq=101, hov=1, m=[430] * 4, altEst=450))
        for post in sample["posts"]:
            handler.path = post["url"]
            handler.headers["X-R7i"] = post["header"]
            path, args = g.Handler.read_request(handler)
            result = g.Handler.post(handler, path, args)
            if result.get("ok") != 1:
                raise AssertionError((sample["name"], result))
        wire = station.next_packet() if sample["mode"] else stopped.pop()
        yield f"{sample['name']} {sample['direction']} {sample['mode']} {wire}"
    if station.next_packet() != "PING" or station.snapshot()["busy"]:
        raise AssertionError("Control lease survived STOP")


def main():
    WORK.mkdir(parents=True, exist_ok=True)
    node = shutil.which("node")
    if not node:
        raise SystemExit("Node.js is required for tests/yaw_input.js")
    inputs = json.loads(subprocess.check_output([node, ROOT / "tests/yaw_input.js"], cwd=WORK))
    # Reject any accidental network use even if the station code changes.
    with patch.object(g.socket, "socket", side_effect=AssertionError("Network access in offline test")):
        wires = list(station_packets(inputs))
    if len(wires) != len(inputs) or not {"q-tap", "e-tap", "q-hold", "e-hold", "stop"}.issubset(
        sample["name"] for sample in inputs
    ):
        raise AssertionError("Incomplete yaw scenarios")

    zig = ROOT / ".host/ziglang/zig.exe"
    env = os.environ.copy()
    if zig.is_file():
        compiler = [zig, "c++", "-nostdlib++"]
        env.update(
            ZIG_GLOBAL_CACHE_DIR=str(WORK / "zig-cache"),
            ZIG_LOCAL_CACHE_DIR=str(WORK / "zig-temp"),
            TEMP=str(WORK),
            TMP=str(WORK),
        )
    else:
        compiler = [os.environ.get("CXX") or shutil.which("c++") or "clang++"]
    exe = WORK / "yaw_mixer.exe"
    subprocess.run(
        [*compiler, "-std=c++17", "-Wall", "-Wextra", "-O1", ROOT / "tests/yaw_mixer.cpp", "-o", exe],
        cwd=WORK,
        env=env,
        check=True,
    )
    subprocess.run([exe], input=("\n".join(wires) + "\n").encode("ascii"), cwd=WORK, check=True)


if __name__ == "__main__":
    main()
