"""Reproducible, hardware-free release checks. No radio, OTA or motor access."""

import argparse
import csv
import hashlib
import io
import shutil
import struct
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TMP = ROOT / ".host"
sys.path.insert(0, str(ROOT))
from tools.prediction_data import HEADER, HEADER_V25, parse  # noqa: E402


def run(*args, capture=False):
    p = subprocess.run(args, cwd=ROOT, check=True, stdout=subprocess.PIPE if capture else None)
    return p.stdout


def verify_image():
    folder = ROOT / "firmware/r7i_espidf/.pio/build/r7i_s3_espidf"
    data = (folder / "firmware.bin").read_bytes()
    table = (folder / "partitions.bin").read_bytes()
    sizes = {}
    for offset in range(0, len(table), 32):
        magic, kind, sub, start, size, label, flags = struct.unpack_from("<HBBII16sI", table, offset)
        if magic != 0x50AA:
            break
        if kind == 0 and 16 <= sub <= 31:
            sizes[label.rstrip(b"\0").decode()] = size
    if len(sizes) < 2 or data[0] != 0xE9 or len(data) > min(sizes.values()):
        raise ValueError("image does not fit the compiled OTA map")
    if data[23] != 1 or hashlib.sha256(data[:-32]).digest() != data[-32:]:
        raise ValueError("appended ESP image digest mismatch")
    print(
        "ESP32-S3 image",
        len(data),
        "bytes, free",
        min(sizes.values()) - len(data),
        "bytes in build map. SHA256",
        hashlib.sha256(data).hexdigest(),
    )


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--image", action="store_true", help="check the locally built image against its local map")
    args = p.parse_args()
    TMP.mkdir(exist_ok=True)
    run(sys.executable, "-B", "-X", "utf8", "-m", "unittest", "discover", "-s", "tests")
    run(sys.executable, "-B", "-X", "utf8", "docs/validation/hover_baseline.py")
    run(sys.executable, "-B", "-X", "utf8", "tools/hover_review.py")
    run(sys.executable, "-B", "-X", "utf8", "tools/flight_v24_review.py")
    run("node", "--check", "web/app.js")
    run("node", "--check", "web/turn.js")
    run("node", "--check", "web/review-24.js")
    run(sys.executable, "-B", "-X", "utf8", "tests/yaw_chain.py")
    zig = TMP / "ziglang/zig.exe"
    compiler = [str(zig), "c++"] if zig.is_file() else [shutil.which("c++") or "clang++"]
    for name in (
        "guard",
        "controller",
        "vertical",
        "horizontal",
        "log_schema",
        "horizontal_extra",
        "vertical_extra",
        "mission",
        "mount_check",
        "landing_replay",
    ):
        exe = TMP / ("verify_" + name + ".exe")
        run(*compiler, "-std=c++17", "-Wall", "-Wextra", "-O1", f"tests/{name}.cpp", "-o", str(exe))
        output = run(str(exe), capture=True).decode("utf8").replace("\r\n", "\n")
        if name == "mission":
            (TMP / "mission_report.csv").write_text(output, encoding="utf8")
            missions = list(csv.DictReader(io.StringIO(output)))
            if len(missions) != 72 or any(row["ok"] != "1" for row in missions):
                raise ValueError("mission transitions failed")
        elif name == "log_schema":
            header, empty, sample = list(csv.reader(io.StringIO(output)))
            row, error = parse(sample[: len(HEADER)])
            if (
                header != HEADER_V25
                or len(sample) != len(header)
                or empty != sample[:-6] + [""] * 6
                or sample[len(HEADER) :]
                != ["70", "501", "3400", "-3.2", "1.8", "138", "5", "4160", "-1.07", "2.36", "95.9", "850"]
                or error
                or row["gxMdps"] != -1234
                or row["m3"] != 516
                or row["rangeMm"] != 449
            ):
                raise ValueError("firmware/ML column or unit mismatch")
            print("Black box -> offline reader verified", len(header), "columns")
        elif name in ("vertical", "horizontal", "vertical_extra", "horizontal_extra"):
            (TMP / f"{name}_report.csv").write_text(output, encoding="utf8")
            rows = list(csv.DictReader(io.StringIO(output)))
            if name.startswith("vertical"):
                count = 72 if name == "vertical" else 648
                if (
                    len(rows) != count
                    or sum(int(x["timeout"]) for x in rows) != 0
                    or max(float(x["peak_m"]) for x in rows) > (0.46 if name == "vertical" else 0.50)
                    or max(float(x["lift_s"]) for x in rows) > 3.0
                ):
                    raise ValueError("regression in vertical sensitivity sweep")
            else:
                count = 1458 if name == "horizontal" else 4860
                if len(rows) != count or any(
                    int(x["aborted"]) or not (0 <= float(x["settle_s"]) <= 9) for x in rows
                ):
                    raise ValueError("regression in horizontal recovery sweep")
        else:
            print(output.strip())
    if args.image:
        verify_image()


if __name__ == "__main__":
    main()
