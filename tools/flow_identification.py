"""Offline axis consistency check for one R7i V2.3 hover, not a calibration.

Run with the two original logs as positional arguments (black box first),
or without arguments for the December 30 second attempt. Requires NumPy.
Never uses px/py, estimated horizontal velocity or motor mixing as truth.

The v12 r7i_flight_cam.ino imuRead() uses the same bottom-mount conversion
as sensors_hw.h. With rot=90, sgR=1, sgP=-1, sgY=-1 the old roll, pitch and
yaw rates correspond to -pitch, -roll and -yaw rates here. The same change
maps all four old mixer signs to cf_ekf.h. navigation12.h FlowFrame12 used
dx with old roll and dy with old pitch. Given the default positive flow
signs and v12's horizontal acceleration convention, the implied new pair
is (+dx,-dy). This is a software cross-check, not proof of the mounting.
"""

import argparse
import csv
import itertools
import json
from collections import Counter
from pathlib import Path

import numpy as np

RECORDS = Path(__file__).resolve().parents[1] / "docs" / "validation" / "flight-20261230"
BB = RECORDS / "blackbox.csv"
GCS = RECORDS / "second.csv"
CURRENT = "-dy,-dx"
LEGACY = "+dx,-dy"
G = 9.81
SCALES = {
    "v2": (30 / np.deg2rad(4.2), 1.25),
    # v12 used counts per deg/s at 20 ms. Convert to rad/s before comparing.
    "v12": (560.0, 0.205 * 180 / np.pi / 0.020 / 560.0),
}


def read(path):
    with Path(path).open(encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


def columns(rows, *keys):
    a = np.array([[float(r[k]) for k in keys] for r in rows])
    if not len(a) or not np.isfinite(a).all():
        raise ValueError(f"empty or non-finite input for {keys}")
    return a.T


def flow(rows):
    out = {}
    for r in rows:
        seq = int(r["flowSeq"])
        obs = tuple(int(r[k]) for k in ("fdx", "fdy", "fq"))
        # The station packet's ms is the control snapshot, but ages are
        # evaluated later at serialization. imuAge approximates this delay.
        stamp = int(r["ms"]) - int(r["flowAge"]) + int(r["imuAge"])
        if seq in out and (out[seq][1:] != obs or abs(out[seq][0] - stamp) > 2):
            raise ValueError(f"inconsistent duplicate flowSeq={seq}")
        out[seq] = (stamp, *obs)
    return out


def rotate(x, y, yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.column_stack((x * c - y * s, x * s + y * c))


def integrate(acc, time):
    dv = (acc[:-1] + acc[1:]) * (0.5 * np.diff(time))[:, None]
    return np.vstack((np.zeros(2), dv.cumsum(axis=0)))


def prepare(bb, station):
    # Key off the armed session in the rows. Filenames can carry the STOP seq.
    active = [r for r in bb if r["arm"] == "1" and r["hov"] == "1"]
    sessions = {(r["boot"], r["seq"]) for r in active}
    if len(sessions) != 1:
        raise ValueError("expected exactly one armed hover session")
    boot, seq = sessions.pop()
    gcs = [
        r
        for r in station
        if r["event"] == "TEL"
        and r["boot"] == boot
        and r["seq"] == seq
        and r["arm"] == "1"
        and r["hov"] == "1"
    ]
    if not gcs:
        raise ValueError("ground log has no matching hover session")
    if columns(gcs, "cmdRoll", "cmdPitch", "cmdYaw").any():
        raise ValueError("this comparison expects a hands-off hover")
    idle = [
        r
        for r in bb
        if r["boot"] == boot
        and r["seq"] == seq
        and r["arm"] == "1"
        and int(r["ms"]) < int(active[0]["ms"])
        and not any(int(r[f"m{i}"]) for i in range(4))
    ]
    if len(idle) < 5:
        raise ValueError("need at least five pre-spin gyro observations")
    bias = np.median(columns(idle, "gxMdps", "gyMdps"), axis=1) / 1000
    board, ground = flow(active), flow(gcs)
    shared = set(board) & set(ground)
    if not shared or any(
        board[k][1:] != ground[k][1:] or abs(board[k][0] - ground[k][0]) > 2
        for k in shared
    ):
        raise ValueError("ground and black box disagree on flow data or sample time")
    ms, roll, pitch, yaw, z, tof_age = columns(
        active, "ms", "roll", "pitch", "yaw", "altEst", "tofAge"
    )
    if len(ms) < 2 or np.any(np.diff(ms) <= 0) or np.max(np.diff(ms)) > 60:
        raise ValueError("timeline is discontinuous, split the log before analysis")
    r, p, psi = np.deg2rad([roll, pitch, yaw - yaw[0]])
    cr, sr, cp, sp = np.cos(r), np.sin(r), np.cos(p), np.sin(p)
    ax, ay, az = columns(active, "axMg", "ayMg", "azMg") / 1000
    # Redundant estimates conditional on the logged attitude. First assumes
    # vertical thrust balance. Second projects accelerometer data into level
    # axes using the positive-at-rest Z convention, without a drag model.
    acc = {
        "tilt": G * rotate(-sp / cp, sr / (cr * cp), psi),
        "imu": -G
        * rotate(cp * ax + sp * sr * ay + sp * cr * az, cr * ay - sr * az, psi),
    }
    time = (ms - ms[0]) * 0.001
    velocity = {k: integrate(a, time) for k, a in acc.items()}
    gyro = np.deg2rad(columns(active, "gxMdps", "gyMdps") / 1000 - bias[:, None])
    # Do not count repeated observations of one physical range frame.
    _, idx = np.unique(columns(active, "tofSeq")[0], return_index=True)
    tof_ms = (ms - tof_age)[idx]
    ranges = columns(active, "rangeMm")[0][idx] * 0.001
    if np.any(np.diff(tof_ms) <= 0):
        raise ValueError("invalid range timestamps")
    crossings = {}
    for threshold in (40, 80, 110):
        reached = np.flatnonzero(z >= threshold)
        if not len(reached):
            raise ValueError(f"missing {threshold} mm crossing")
        crossings[threshold] = int(ms[reached[0]])
    end = int(ms[-1])
    mid = (crossings[40] + end) * 0.5
    windows = {
        "from40": (crossings[40], end),
        "from80": (crossings[80], end),
        "from110": (crossings[110], end),
        "first": (crossings[40], mid),
        "last": (mid, end),
    }
    snapshot = dict(
        boot=boot,
        seq=seq,
        board_rows=len(active),
        station_rows=len(gcs),
        stationary_samples=len(idle),
        gyro_bias_dps=bias.tolist(),
        matching_flow_frames=len(shared),
        windows_ms=windows,
    )
    sets = {}
    for name, samples in (
        ("merged", ground | board),
        ("board", board),
        ("ground", ground),
    ):
        ids = sorted(samples)
        if len(ids) < 2:
            raise ValueError("insufficient distinct optical frame numbers")
        stamps, dx, dy, q = np.array([samples[k] for k in ids]).T
        # The frame sequence advances on the sensor clock, not the CSV clock.
        period = (stamps[-1] - stamps[0]) / (ids[-1] - ids[0]) * 0.001
        if not 0.008 <= period <= 0.012:
            raise ValueError("expected the approximately 100 Hz V2 flow clock")
        centers = stamps - 500 * period
        yaw_at = np.interp(centers, ms, psi)
        gx, gy = [np.interp(centers, ms, g) for g in gyro]
        height = np.interp(centers, tof_ms, ranges)
        angle = np.interp(centers, ms, cr * cp)
        z_firmware = np.maximum(0.08, np.interp(centers, ms, z) * 0.001) / angle
        sets[name] = dict(
            time=centers,
            ids=np.array(ids),
            q=q,
            raw=(dx, dy),
            gyro=(-gy, gx),
            yaw=yaw_at,
            period=period,
            range=height,
            filtered=z_firmware,
        )
    return snapshot, sets, ms, velocity


def compare(
    data, ms, velocity, window, width=80, scale="v2", height="range", use_median=False
):
    t = data["time"]
    start, end = window
    good = (t >= start) & (t <= end) & (data["q"] > 0) & (data[height] > 0)
    ids = data["ids"][good]
    if len(ids) < 8:
        raise ValueError("insufficient valid flow data")
    # Average integer counts over local bins to reduce short/long exposure
    # aliasing. The robust fit below bounds the influence of an outlying bin.
    groups = ((t[good] - start) // width).astype(int)
    bins, counts = np.unique(groups, return_counts=True)
    weight = (bins[:, None] == groups[None, :]) / counts[:, None]
    centers = weight @ t[good]
    if len(centers) < 3:
        raise ValueError("window too short for the selected bin width")
    reference = {
        key: np.column_stack([np.interp(centers, ms, v) for v in dv.T])
        for key, dv in velocity.items()
    }
    models = []
    pixels, omega = SCALES[scale]
    for swap, sx, sy in itertools.product((0, 1), (1, -1), (1, -1)):
        name = ("+" if sx > 0 else "-") + "d" + "xy"[swap] + ","
        name += ("+" if sy > 0 else "-") + "d" + "yx"[swap]
        x = data["raw"][swap] * sx / (data["period"] * pixels) + omega * data["gyro"][0]
        y = (
            data["raw"][1 - swap] * sy / (data["period"] * pixels)
            + omega * data["gyro"][1]
        )
        observed = (rotate(x, y, data["yaw"]) * data[height][:, None])[good]
        if use_median:
            # Stress the dependence on integer-count binning. Median bins
            # reduce spikes but can discard real alternating short/long counts.
            v = np.array([np.median(observed[groups == i], axis=0) for i in bins])
        else:
            v = weight @ observed
        score = {}
        for key, dv in reference.items():
            # Unknown starting velocity is a nuisance parameter. Remove a
            # coordinatewise median only, no gain, time offset or drift fit.
            delta = v - dv
            error = np.linalg.norm(delta - np.median(delta, axis=0), axis=1)
            score[key] = float(np.mean(np.hypot(error, 0.05) - 0.05))
        models.append(
            dict(
                mapping=name,
                loss=sum(score.values()) / len(score),
                **score,
                delta_v=(v[-1] - v[0]).tolist(),
            )
        )
    return dict(
        frames=len(ids),
        span=int(ids[-1] - ids[0] + 1),
        bins=len(centers),
        delta_v_ref={k: (v[-1] - v[0]).tolist() for k, v in reference.items()},
        ranking=sorted(models, key=lambda m: m["loss"]),
    )


def analyze(bb, gcs):
    info, sets, ms, velocity = prepare(bb, gcs)
    windows = info["windows_ms"]
    rows = {k: compare(sets["merged"], ms, velocity, w) for k, w in windows.items()}
    # Sensitivity, not independent votes. Keep partial windows separate
    # from longer segments with more roll and pitch excitation.
    wins = {}
    for wname, win in windows.items():
        counter = Counter()
        for data, width, scale, height in itertools.product(
            sets.values(), (60, 80, 100), SCALES, ("range", "filtered")
        ):
            fit = compare(data, ms, velocity, win, width, scale, height)
            counter[fit["ranking"][0]["mapping"]] += 1
        wins[wname] = counter
    median_bin_winners = {
        k: compare(sets["merged"], ms, velocity, w, use_median=True)["ranking"][0][
            "mapping"
        ]
        for k, w in windows.items()
    }
    return dict(
        session=info,
        windows=rows,
        sensitivity_wins=wins,
        median_bin_winners=median_bin_winners,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("blackbox", nargs="?", type=Path, default=BB)
    parser.add_argument("ground", nargs="?", type=Path, default=GCS)
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()
    result = analyze(read(args.blackbox), read(args.ground))
    if args.json:
        print(json.dumps(result, indent=2, allow_nan=False))
        return
    print(result["session"])
    print("Primary window from 80 mm. Lower loss is better. Units m/s.")
    fit = result["windows"]["from80"]
    print("Modelled velocity change from integrated dynamics", fit["delta_v_ref"])
    print("mapping   loss    tilt    imu   flow_delta_v")
    for row in fit["ranking"]:
        print(
            f"{row['mapping']:8s} {row['loss']:.4f} {row['tilt']:.4f} {row['imu']:.4f}",
            np.round(row["delta_v"], 4),
        )
    for key, window in result["windows"].items():
        print(
            key,
            f"{window['frames']}/{window['span']} frames",
            window["ranking"][0]["mapping"],
            dict(result["sensitivity_wins"][key]),
        )
    print(f"V2.3 {CURRENT}, v12 inference {LEGACY}. Sensitivity counts are correlated.")
    print("Alternative median bins", result["median_bin_winners"])
    print(
        "No external ground truth. Motion, timing, gyro window and range are approximate."
    )


if __name__ == "__main__":
    main()
