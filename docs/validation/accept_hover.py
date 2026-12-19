"""Offline acceptance for the R7i 50 cm hover target.

The input is the verified black-box CSV with its comment line retained.
It reports cumulative horizontal path length, maximum excursion, attitude,
flow quality, and command gaps over every 10 second window.
"""
from __future__ import annotations
import csv, math, sys
from pathlib import Path

def read_rows(path: Path):
    with path.open(encoding="utf-8-sig", newline="") as f:
        next(f)
        return [{k: float(v) for k, v in r.items() if k not in {"time", "rpm1", "rpm2", "rpm3", "rpm4"}}
                for r in csv.DictReader(f)]

def main():
    rows = read_rows(Path(sys.argv[1]))
    released = [r for r in rows if abs(r["stR"]) < .05 and abs(r["stP"]) < .05
                and abs(r["stY"]) < .05 and 440 <= r["cmd"] <= 700]
    windows = []
    segments, current = [], []
    for r in released:
        if current and (r["ms"] - current[-1]["ms"] > 20 or r["cmd"] != current[-1]["cmd"]):
            segments.append(current); current = []
        current.append(r)
    if current: segments.append(current)
    for segment in segments:
      for i, start in enumerate(segment):
        end = start["ms"] + 10000
        part = [r for r in segment[i:] if r["ms"] <= end]
        if len(part) < 100 or part[-1]["ms"] - start["ms"] < 9000:
            continue
        path = sum(math.hypot(b["px"]-a["px"], b["py"]-a["py"]) for a, b in zip(part, part[1:]))
        x0, y0 = start["px"], start["py"]
        excursion = max(math.hypot(r["px"]-x0, r["py"]-y0) for r in part)
        gaps = max((b["ms"]-a["ms"] for a, b in zip(part, part[1:])), default=0)
        windows.append(dict(startMs=start["ms"],samples=len(part),pathMm=path,
                            maxExcursionMm=excursion,flowQ=sum(r["fq"] for r in part)/len(part),
                            rollAbs=sum(abs(r["roll"]) for r in part)/len(part),
                            pitchAbs=sum(abs(r["pitch"]) for r in part)/len(part),
                            maxGapMs=gaps))
    if not windows:
        print({"windows":0,"segments":len(segments),"longestContiguousMs":max((s[-1]["ms"]-s[0]["ms"] for s in segments),default=0),"pass":False})
        return
    best=min(windows,key=lambda w:w["pathMm"])
    worst=max(windows,key=lambda w:w["pathMm"])
    print({"windows":len(windows),"best":best,"worst":worst,
           "pass":worst["pathMm"] <= 50 and worst["maxGapMs"] < 250})

if __name__ == "__main__":
    main()
