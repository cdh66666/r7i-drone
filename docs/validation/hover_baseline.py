"""Compare archived R7i flights and export the best continuous segment for the GCS."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np


HERE = Path(__file__).resolve().parent
REPLAY = HERE.parents[1] / "web" / "baseline.json"
# Git blobs use LF. Windows checkouts can have CRLF.
ARCHIVE = {
    "v12.39-r-blackbox-verified.csv": "63650836f88ab90f60c3cf4629592086777fc47e3fab5de9638fbb7639834665",
    "rc10-test3-20261220.csv": "39cced5c375d3e53d93b1bbb1f8836d9668a4147cbadc2f30fde1238990187e7",
    "rc12-nav3-flight.csv": "671be4183676c877688957a4dfeb1a3c342b0779bf7ee0a958b95e8f4390fd7a",
}


def load(name):
    path = HERE / name
    if hashlib.sha256(path.read_bytes().replace(b"\r\n", b"\n")).hexdigest() != ARCHIVE[name]:
        raise ValueError(f"{name}: archive differs from the reviewed CSV")
    return np.genfromtxt(path, delimiter=",", names=True, skip_header=1, encoding="utf-8-sig")


def longest(rows):
    """Break on invalid rows, telemetry gaps, missing ticks, or a changed hold command."""
    ok = ((rows["rangeMm"] > 400) & (rows["rangeMm"] < 600)
          & (rows["cmd"] >= 440) & (rows["cmd"] <= 700)
          & (rows["age"] < 250) & (rows["fq"] >= 25))
    for key in ("stR", "stP", "stY", "chirpR", "chirpP"):
        ok &= rows[key] == 0
    index = np.flatnonzero(ok)
    if not len(index):
        return rows[:0]
    t = np.diff(rows["ms"][index])
    cuts = ((np.diff(index) != 1) | (t <= 0) | (t > 20)
            | (np.diff(rows["logTick"][index]) != 1)
            | (np.diff(rows["cmd"][index]) != 0))
    chunks = np.split(index, np.flatnonzero(cuts) + 1)
    return rows[max(chunks, key=lambda i: rows["ms"][i[-1]] - rows["ms"][i[0]])]


def windows(rows):
    """Use only complete ten-second windows. Interpolate just the final partial interval."""
    t, x, y = rows["ms"], rows["px"], rows["py"]
    arc = np.r_[0, np.cumsum(np.hypot(np.diff(x), np.diff(y)))]
    starts = np.flatnonzero(t + 10_000 <= t[-1])
    if not len(starts):
        return {"windows": 0}
    ends = t[starts] + 10_000
    paths = np.interp(ends, t, arc) - arc[starts]
    peak = 0.0
    for i, j, end in zip(starts, np.searchsorted(t, ends), ends):
        fraction = (end - t[j - 1]) / (t[j] - t[j - 1])
        xe = x[j - 1] + fraction * (x[j] - x[j - 1])
        ye = y[j - 1] + fraction * (y[j] - y[j - 1])
        peak = max(peak, np.hypot(x[i:j] - x[i], y[i:j] - y[i]).max(),
                   np.hypot(xe - x[i], ye - y[i]))
    return dict(windows=len(starts),
                pathMm=[round(float(v), 2) for v in (paths.min(), paths.max())],
                maxExcursionMm=round(float(peak), 2))


def summarize(rows):
    if not len(rows):
        return {"rows": 0, "windows": 0}
    flow_ticks = rows["ms"][np.r_[True, np.diff(rows["flowSeq"]) != 0]]
    intervals = np.diff(flow_ticks)
    flow_dt = np.percentile(intervals, [5, 50, 95]).tolist() if len(intervals) else []
    return dict(rows=len(rows), startMs=int(rows["ms"][0]), endMs=int(rows["ms"][-1]),
                durationMs=int(np.ptp(rows["ms"])), maxGapMs=int(np.diff(rows["ms"]).max(initial=0)),
                cmd=int(rows["cmd"][0]), maxAgeMs=int(rows["age"].max()),
                fq=[int(rows["fq"].min()), int(rows["fq"].max())],
                flowIntervalMs=flow_dt, altMeanMm=round(float(rows["altEst"].mean()), 2),
                altSdMm=round(float(rows["altEst"].std()), 2),
                rollSdDeg=round(float(rows["roll"].std()), 3),
                pitchSdDeg=round(float(rows["pitch"].std()), 3), **windows(rows))


def replay(rows):
    # Retain the actual timestamps and both endpoints. Do not invent intermediate samples.
    ms = rows["ms"] - rows["ms"][0]
    indices = np.unique(np.r_[np.searchsorted(ms, np.arange(0, ms[-1], 50)), len(ms)-1])
    frames = []
    for i in indices:
        r = rows[i]
        frames.append(dict(ms=int(ms[i]), roll=float(r["roll"]), pitch=float(r["pitch"]),
                           yaw=float(r["yaw"]), altEst=int(r["altEst"]),
                           px=float(r["px"])/1000, py=float(r["py"])/1000,
                           fq=int(r["fq"]), vb=int(r["vb"])))
    return dict(source="v12.40-rc10-test3 · 第 1 架次",
                note="历史实飞回放 · 16.081 秒连续松杆，位置为旧版机载估计。",
                frames=frames)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--export", action="store_true", help="replace web/baseline.json")
    args = parser.parse_args()
    baseline = None
    for name in ARCHIVE:
        log = load(name)
        for flight in np.unique(log["flight"]):
            segment = longest(log[log["flight"] == flight])
            summary = summarize(segment)
            print(name, int(flight), json.dumps(summary))
            if name == "rc10-test3-20261220.csv" and flight == 1:
                baseline = segment
                expected = dict(rows=7406, startMs=33800, endMs=49881, windows=2798,
                                pathMm=[250.90, 285.90], maxExcursionMm=49.04)
                if any(summary.get(k) != v for k, v in expected.items()):
                    raise ValueError("rc10-test3 baseline metrics changed")
    if baseline is None:
        raise ValueError("rc10-test3 flight 1 not found")
    result = replay(baseline)
    if args.export:
        REPLAY.parent.mkdir(exist_ok=True)
        with REPLAY.open("w", encoding="utf-8", newline="\n") as f:
            json.dump(result, f, ensure_ascii=False, separators=(",", ":"), allow_nan=False)
            f.write("\n")
    if json.loads(REPLAY.read_text(encoding="utf-8")) != result:
        raise ValueError("Replay does not match the original samples. Review before using --export.")
    print(f"Verified {len(result['frames'])} replay frames, 0..{result['frames'][-1]['ms']} ms")


if __name__ == "__main__":
    main()
