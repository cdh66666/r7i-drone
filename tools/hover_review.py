"""Read the archived event and kinematic logs, without opening a socket."""

from pathlib import Path
import json
import statistics
import sys
from flow_identification import analyze, read

ROOT = Path(__file__).resolve().parents[1]
FOLDER = ROOT / "docs/validation/flight-20261230"
raw = ROOT / "records"
paths = {
    "first.csv": raw / "flight_20261230_140255_1798610575165681100.csv",
    "second.csv": raw / "flight_20261230_140312_1798610592333800900.csv",
    "blackbox.csv": raw / "bb_824716777_4_289353.csv",
}


def snapshot():
    FOLDER.mkdir(parents=True, exist_ok=True)
    for key, path in paths.items():
        data = path.read_bytes().replace(b"\r\n", b"\n")
        target = FOLDER / key
        if target.exists() and target.read_bytes().replace(b"\r\n", b"\n") != data:
            raise ValueError("archive conflict " + key)
        target.write_bytes(data)


def n(row, k):
    return int(row[k])


def summarize(station, seq, blackbox=None):
    if not all(r["boot"] == "824716777" for r in station):
        raise ValueError("wrong boot")
    events = {r["event"]: r for r in station if r["event"] != "TEL"}
    rows = [r for r in station if r["event"] == "TEL" and n(r, "seq") == seq and n(r, "arm") and n(r, "hov")]
    if any(n(r, k) for k in ["cmdRoll", "cmdPitch", "cmdYaw", "cmdThr", "yawIn"] for r in rows):
        raise ValueError("expected hands-off controls")
    t0 = n(rows[0], "ms")
    stop = events["STOP"]
    ack = events["STOP_ACK"]
    delay = n(ack, "unix_ms") - n(stop, "unix_ms")
    lag = max(max(n(r, "txFrame") - n(r, "frame"), 0) for r in rows)
    after = sum(
        r["event"] == "TEL" and n(r, "arm") and n(r, "unix_ms") >= n(stop, "unix_ms") for r in station
    )
    active = (
        rows
        if blackbox is None
        else [r for r in blackbox if n(r, "seq") == seq and n(r, "arm") and n(r, "hov")]
    )
    air = [r for r in rows if n(r, "altEst") >= 80]
    frames = []
    for r in rows:
        d = dict(
            ms=n(r, "ms") - t0,
            **{
                k: float(r[k])
                for k in "altEst roll pitch yaw vb batMv px py fdx fdy fq trust vx vy vz altCm hov eff fault".split()
            },
        )
        d["motor"] = sum(n(r, "m" + str(k)) for k in range(4)) / 4
        frames.append(d)

    def at(test):
        return next((n(x, "ms") - t0 for x in active if test(x)), None)

    return dict(
        seq=seq,
        start=t0,
        end=n(ack, "ms"),
        stopDelayMs=delay,
        peakMm=max(n(x, "altEst") for x in rows),
        peakRange=max(n(x, "rangeMm") for x in active) if blackbox else None,
        first80ms=at(lambda x: n(x, "altEst") >= 80),
        firstTrustMs=at(lambda x: float(x.get("trustPct", x.get("trust"))) > 0),
        firstFlowMs=at(lambda x: n(x, "fq") >= 90 and abs(n(x, "fdx")) >= 5),
        preMv=n(events["ARM_REQUEST"], "batMv"),
        minMv=min(n(x, "batMv") for x in rows),
        minImu=min(float(x["imuHz"]) for x in rows),
        medianQuality=statistics.median(n(x, "fq") for x in air) if air else None,
        minQuality=min((n(x, "fq") for x in air), default=None),
        maxLag=lag,
        queued=after,
        peakMotor=max(d["motor"] for d in frames),
        faults=sorted({n(x, "fault") for x in rows}),
        steps=[dict(event=e, ms=n(r, "ms") - t0) for e, r in events.items()],
        frames=frames,
    )


def main():
    if "--archive" in sys.argv:
        snapshot()
    rows = {key: read(FOLDER / key) for key in paths}
    one = summarize(rows["first.csv"], 1)
    two = summarize(rows["second.csv"], 3, rows["blackbox.csv"])
    ranking = analyze(rows["blackbox.csv"], rows["second.csv"])
    for trial in [one, two]:
        print({k: v for k, v in trial.items() if k not in ("steps", "frames")})
    assert len(rows["blackbox.csv"]) == 191 and one["peakMm"] == 0 and two["peakMm"] == 134
    assert two["peakRange"] == 138 and two["frames"][-1]["py"] == 0.497
    assert ranking["windows"]["from80"]["ranking"][0]["mapping"] == "+dx,-dy"
    files = {FOLDER / "axis-analysis.json": ranking, ROOT / "web" / "flight-230.json": [one, two]}
    for file, data in files.items():
        if "--archive" in sys.argv:
            file.write_text(
                json.dumps(data, ensure_ascii=False, allow_nan=False, separators=(",", ":")) + "\n",
                encoding="utf8",
            )
        elif json.loads(file.read_text(encoding="utf8")) != json.loads(json.dumps(data)):
            raise ValueError("report differs: " + file.name)


if __name__ == "__main__":
    main()
