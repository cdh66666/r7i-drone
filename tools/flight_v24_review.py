"""Verify and export the frozen 2026-12-30 15:52:58 V2.4 incident. Offline only."""

import argparse
import csv
import hashlib
import io
import json
import math
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
ARCHIVE = ROOT / "docs/validation/flight-v24-155258"
DESTINATION = ROOT / "web/flight-24.json"
BOARD = "bb_1380305173_2_1904172.csv"
GROUND = "flight_20261230_155258_1798617178978192400.csv"
SHA256_LF = {
    BOARD: "4fd3e4776c836e4d179967f0508a05906470ba3165eb7da9a7a2563d5bf9bb00",
    GROUND: "58b56e0110ba775d4ac207340721e4107976d5a4ad92fe4688698362176f29b6",
}
CAMERA = ("camFrames", "visDx", "visDy", "visConf", "visEdges")


def require(condition, message):
    if not condition:
        raise ValueError(message)


def field(name, value):
    if value == "":
        return None
    if name in ("event", "failsafe", "positionSource"):
        return value
    return int(value) if value.lstrip("-").isdigit() else float(value)


def load(name):
    raw = (ARCHIVE / name).read_bytes().replace(b"\r\n", b"\n")
    require(hashlib.sha256(raw).hexdigest() == SHA256_LF[name], "Unrecognized data: " + name)
    records = csv.DictReader(io.StringIO(raw.decode("utf-8-sig")), strict=True)
    return [{k: field(k, v) for k, v in row.items()} for row in records]


def review():
    board, ground = load(BOARD), load(GROUND)
    require((len(board), len(ground)) == (215, 99), "Unexpected recording lengths")
    base, host = board[0]["ms"], ground[0]["unix_ms"]
    boot, seq = board[0]["boot"], board[0]["seq"]
    require(all(r["boot"] == boot for r in board + ground), "Boot changed")
    require(all(r["seq"] == seq for r in board + ground if r["arm"]), "Mixed sorties")
    for r in board + ground:
        r["t"] = r["ms"] - base
    for r in ground:
        r["host"] = r["unix_ms"] - host

    # Retain all ground rows. Host events may legitimately share the same
    # aircraft timestamp as the previous telemetry row or precede the ring.
    packets = [r for r in ground if r["event"] == "TEL"]
    (lease,) = [r for r in ground if r["event"] == "LEASE_LOST"]
    previous = ground[ground.index(lease) - 1]
    require(lease["ms"] == previous["ms"], "Lease event has a different sample time")
    last_frame = max(r["frame"] for r in packets)
    seen = next(r for r in packets if r["frame"] == last_frame)
    require(all(r[k] == 0 for r in ground for k in ("cmdRoll", "cmdPitch", "cmdYaw")), "Stick input")
    require(all(r["event"] not in ("STOP", "STOP_ACK") for r in ground), "Explicit stop event")

    camera = []
    for r in ground:
        if r["cameraStateMs"] is None:
            require(all(r[k] is None for k in CAMERA), "Partial camera state")
            continue
        require(r["event"] == "TEL" and r["arm"] == 1 and r["seq"] == seq, "Unpaired camera row")
        require(0 <= r["ms"] - r["cameraStateMs"] <= 180, "Stale HTTP camera observation")
        camera.append(dict(t=r["cameraStateMs"] - base, **{k: r[k] for k in CAMERA}))
    require([(r["t"], r["camFrames"]) for r in camera] == [(291, 35060), (1117, 35076)], "Camera IDs")

    hovering = [r for r in board if r["hov"] == 1]
    link = next(r for r in board if r["fault"])
    disarm = next(r for r in board if not r["arm"])
    require(link["fault"] == 1 and link["hov"] == 2 and link["arm"] == 1, "Missing link descent")
    require(
        all(
            r["arm"] == 1 and r["hov"] == 2 and r["fault"] == 1
            for r in board
            if link["t"] <= r["t"] < disarm["t"]
        ),
        "Unexpected descent transition",
    )
    require(
        all(not r["arm"] and not any(r[f"m{i}"] for i in range(4)) for r in board if r["t"] >= disarm["t"]),
        "Nonzero output after disarm",
    )
    airborne = [r for r in hovering if r["altEst"] >= 80]
    first_motion = next(r for r in hovering if abs(r["fdx"]) >= 5)
    peak = max(hovering, key=lambda r: r["altEst"])

    def excursion(r):
        return math.hypot(r["pxMm"], r["pyMm"])

    farthest = max(board, key=excursion)
    intervals = [b["t"] - a["t"] for a, b in zip(board, board[1:])]
    require(min(intervals) > 0, "Board timestamps out of order")
    meta = dict(
        boardStartMs=base,
        durationMs=board[-1]["t"],
        endSeq=board[-1]["seq"],
        hostStartMs=host,
        hostDurationMs=ground[-1]["host"],
        minIntervalMs=min(intervals),
        maxIntervalMs=max(intervals),
        hoverT=hovering[0]["t"],
        firstMotionT=first_motion["t"],
        first80T=airborne[0]["t"],
        peakT=peak["t"],
        peakMm=peak["altEst"],
        maxRangeMm=max(r["rangeMm"] for r in board),
        targetCm=peak["altCm"],
        lastFrame=last_frame,
        lastFrameT=seen["t"],
        linkT=link["t"],
        disarmT=disarm["t"],
        leaseHost=lease["host"],
        leaseSampleT=lease["t"],
        leaseAgeMs=lease["udpAgeMs"],
        leaseTxFrame=lease["txFrame"],
        leaseAckFrame=lease["frame"],
        maxUdpAgeMs=max(r["udpAgeMs"] for r in ground),
        maxTelGapMs=max(b["host"] - a["host"] for a, b in zip(packets, packets[1:])),
        peakOffsetT=farthest["t"],
        peakOffsetMm=round(excursion(farthest), 2),
        hoverOffsetMm=round(max(map(excursion, hovering)), 2),
        airMinFq=min(r["fq"] for r in airborne),
        airMaxFq=max(r["fq"] for r in airborne),
        cameraCount=len(camera),
        cameraAt80Count=sum(r["t"] >= airborne[0]["t"] for r in camera),
        sourceFiles=[BOARD, GROUND],
    )
    expected = dict(
        hoverT=161,
        first80T=2280,
        peakT=2801,
        peakMm=139,
        lastFrame=70,
        lastFrameT=2431,
        linkT=2940,
        disarmT=3800,
        leaseHost=2328,
        leaseSampleT=1930,
        leaseAgeMs=424,
        cameraAt80Count=0,
        maxTelGapMs=422,
    )
    require(all(meta[k] == v for k, v in expected.items()), "Event checks failed")
    return dict(boot=boot, seq=seq, board=board, ground=ground, camera=camera, meta=meta)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--export", action="store_true", help="write web/flight-24.json")
    result = review()
    if parser.parse_args().export:
        payload = json.dumps(result, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
        DESTINATION.write_text(payload + "\n", encoding="utf-8")
    require(json.loads(DESTINATION.read_text(encoding="utf-8")) == result, "Replay differs from archive")
    print(json.dumps(result["meta"], indent=2))
