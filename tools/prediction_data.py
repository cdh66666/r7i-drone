"""Build offline context/future pairs from verified V2 *flight* black boxes only.

    python -B tools/prediction_data.py --train flight_a.csv --validation flight_b.csv --out pairs.npz

Inputs must be reviewed real airborne recordings. CSV content alone cannot
authenticate the vehicle, detect a fabricated export or prove lift-off.
No station imports, data collection, model training or control callbacks.
"""

import argparse
import csv
import hashlib
import io
import json
import math
import re
from collections import Counter
from pathlib import Path

import numpy as np


HEADER = (
    "ms dtUs execUs pxMm pyMm altEst roll pitch vb thr yaw flowSeq tofSeq fdx fdy fq trustPct eff hov arm "
    "fault boot seq axMg ayMg azMg gxMdps gyMdps gzMdps m0 m1 m2 m3 imuAge flowAge tofAge rangeMm altCm"
).split()
# Flight diagnostics are kept out of both model inputs and future labels.
HEADER_V25 = HEADER + (
    "cmdFrame cmdAgeMs batMv rollSp pitchSp refMm camSeq camMs visDx visDy visConf visEdges"
).split()
SENSORS = "axMg ayMg azMg gxMdps gyMdps gzMdps fdx fdy fq rangeMm vb".split()
FLOW_AXES = [SENSORS.index(k) for k in ("fdx", "fdy")]
UNITS = ["mg"] * 3 + ["mdps"] * 3 + ["count", "count", "quality", "mm", "mV"]
INPUTS = SENSORS + "imuAge flowAge tofAge m0 m1 m2 m3".split()
INPUT_UNITS = UNITS + ["ms"] * 3 + ["permille"] * 4
ANGLES = {"roll", "pitch", "yaw"}
U32 = 2**32 - 1
# Selection limits for this dataset, not changes to flight control thresholds.
LIMITS = {
    "ms": (0, U32), "dtUs": (1, 65534), "execUs": (1, 65534),
    "pxMm": (-32768, 32767), "pyMm": (-32768, 32767), "altEst": (100, 4000),
    "roll": (-65, 65), "pitch": (-65, 65), "yaw": (-180, 180),
    "vb": (2000, 4500), "thr": (0, 750), "flowSeq": (1, U32), "tofSeq": (1, U32),
    "fdx": (-32768, 32767), "fdy": (-32768, 32767), "fq": (0, 255), "trustPct": (0, 100),
    "eff": (1, 1000), "hov": (0, 2), "arm": (1, 1), "fault": (0, 0),
    "boot": (1, 2**31-1), "seq": (1, 2**31-1),
    **{k: (-8000, 8000) for k in SENSORS[:3]},
    **{k: (-512000, 512000) for k in SENSORS[3:6]},
    **{k: (1, 980) for k in INPUTS[-4:]},
    "imuAge": (0, 15), "flowAge": (0, 25), "tofAge": (0, 60),
    "rangeMm": (100, 4000), "altCm": (15, 150),
}


def parse(cells):
    if len(cells) != len(HEADER):
        return None, "column_count"
    row = {}
    for key, text in zip(HEADER, cells):
        try:
            value = float(text) if key in ANGLES else int(text)
        except ValueError:
            return None, key
        low, high = LIMITS[key]
        if not low <= value <= high or not math.isfinite(value):
            return None, key
        row[key] = value
    if not any(row[k] for k in SENSORS[:3]):
        return None, "zero_acceleration"
    return row, ""


def continuous(old, new):
    delta = new["ms"] - old["ms"]
    if not 15 <= delta <= 25 or not 1 <= new["flowSeq"] - old["flowSeq"] <= 3:
        return False
    tof_step = new["tofSeq"] - old["tofSeq"]
    if tof_step == 0:
        # ToF and the logging task are asynchronous. A held measurement must
        # agree in both range and age and is masked out of the future labels.
        return (new["rangeMm"] == old["rangeMm"]
                and abs(new["tofAge"] - old["tofAge"] - delta) <= 2)
    return 1 <= tof_step <= 2


def segments(path, split, catalog, owners):
    path = Path(path).resolve(strict=True)
    forbidden = r"(^|[_. -])(sim|simulated|simulation|bench|mock|hand|handheld|low15|flow|replay)([_. -]|$)"
    if (path.suffix.lower() != ".csv" or re.search(forbidden, path.stem, re.I)
            or any(p.casefold() in {"sim-records", "simulated", "handheld"} for p in path.parts)
            or any(k in path.stem for k in ("模拟", "手持", "仿真", "台架"))):
        raise ValueError(f"{path.name}: only verified airborne V2 CSV exports are accepted")
    raw = path.read_bytes()
    reader = csv.reader(io.StringIO(raw.decode("utf-8-sig")), strict=True)
    header = next(reader, None)
    if header not in (HEADER, HEADER_V25):
        raise ValueError(f"{path.name}: expected the exact onboard V2 flight_log.h header")
    file_id = len(catalog)
    rejected = Counter()
    src = dict(name=path.name, split=split, sha256=hashlib.sha256(raw).hexdigest(),
               rejected=rejected, breaks=0, windows=0, low_flow_windows=0)
    catalog.append(src)
    previous = {}
    current = []
    key = None
    for cells in reader:
        flight = None
        if len(cells) != len(header):
            row, reason = None, "column_count"
        else:
            row, reason = parse(cells[:len(HEADER)])
        if row is not None:
            flight = (row["boot"], row["seq"])
            if owners.setdefault(flight, file_id) != file_id:
                raise ValueError(f"{path.name}: repeated boot/seq {flight} across exports")
            if row["ms"] <= previous.get(flight, -1):
                row, reason = None, "duplicate_or_reordered"
            else:
                previous[flight] = row["ms"]
        if row is None:
            rejected[reason] += 1
        if current and (row is None or key != flight or not continuous(current[-1], row)):
            src["breaks"] += 1
            yield current
            current = []
        if row is not None:
            key = flight
            row["line"] = reader.line_num
            current.append(row)
    if current:
        yield current


def build(train, validation, *, context=25, future=10, stride=5):
    """Fixed file-level split, no resampling, no normalization and no future commands."""
    if any(type(n) is not int or n <= 0 for n in (context, future, stride)):
        raise ValueError("context, future and stride must be positive integers")
    catalog, owners, arrays = [], {}, {}
    size = context + future
    for split, paths in (("train", train), ("validation", validation)):
        xs, ys, times, origins, x_valid, y_valid = [], [], [], [], [], []
        for path in paths:
            for rows in segments(path, split, catalog, owners):
                for i in range(0, len(rows) - size + 1, stride):
                    block = rows[i:i+size]
                    good = np.array([r["fq"] > 0 for r in block])
                    if 2 * good[:context].sum() < context or 2 * good[context:].sum() < future:
                        catalog[-1]["low_flow_windows"] += 1
                        continue
                    first = block[0]
                    origins.append([len(catalog)-1, first["boot"], first["seq"], first["line"]])
                    times.append([r["ms"] for r in block])
                    xs.append([[r[k] for k in INPUTS] for r in block[:context]])
                    ys.append([[r[k] for k in SENSORS] for r in block[context:]])
                    inputs = np.ones((context, len(INPUTS)), dtype=bool)
                    inputs[:, FLOW_AXES] = good[:context, None]
                    mask = np.ones((future, len(SENSORS)), dtype=bool)
                    mask[:, FLOW_AXES] = good[context:, None]
                    for j in range(future):
                        a, b = block[context+j-1], block[context+j]
                        mask[j, SENSORS.index("rangeMm")] = b["tofSeq"] != a["tofSeq"]
                    x_valid.append(inputs)
                    y_valid.append(mask)
                    catalog[-1]["windows"] += 1
            if not catalog[-1]["windows"]:
                raise ValueError(f"{path}: no continuous {size}-frame flight window, "
                                 f"rejected={dict(catalog[-1]['rejected'])}, breaks={catalog[-1]['breaks']}, "
                                 f"low flow windows={catalog[-1]['low_flow_windows']}")
        if not xs:
            raise ValueError(f"{split}: at least one independent flight file is required")
        arrays[split+"_x"] = np.asarray(xs, dtype=np.float32)
        arrays[split+"_y"] = np.asarray(ys, dtype=np.float32)
        arrays[split+"_input_valid"] = np.asarray(x_valid, dtype=bool)
        arrays[split+"_target_valid"] = np.asarray(y_valid, dtype=bool)
        arrays[split+"_x"][~arrays[split+"_input_valid"]] = 0
        arrays[split+"_y"][~arrays[split+"_target_valid"]] = 0
        arrays[split+"_ms"] = np.asarray(times, dtype=np.uint32)
        arrays[split+"_origin"] = np.asarray(origins, dtype=np.int64)
    metadata = dict(
        format="r7i-v2-offline-pairs-1", context=context, future=future, stride=stride,
        input_fields=INPUTS, input_units=INPUT_UNITS, target_fields=SENSORS, target_units=UNITS,
        origin_fields=["file_index", "boot", "seq", "csv_line_1_based"],
        files=catalog, limits=LIMITS, nominal_hz=50,
        split="Explicit file split before windowing. Repeated boot/seq across files rejected. "
              "Overlapping windows within one split are correlated. Fit preprocessing on train only.",
        timing="ms holds board timestamps for context then future. dtUs is the IMU loop period. "
               "Rows must be 15..25 ms apart, flowSeq +1..3 and tofSeq +0..2. No interpolation.",
        masks="False input_valid and target_valid entries are zero placeholders. Ignore masked inputs "
              "in normalization and exclude masked targets from loss and evaluation. A held ToF value "
              "is not a fresh target. When fq=0, mask fdx/fdy but retain the quality value. Require "
              "at least 50% positive fq separately in context and future.",
        targets="Only future sensor values. fdx/fdy are snapshots, not integrated displacement over the log interval.",
        provenance="Reviewed airborne files required. The code cannot authenticate the origin of a CSV. "
                   "m0..m3 are issued commands, not RPM. vb is filtered battery telemetry.",
    )
    arrays["metadata"] = np.asarray(json.dumps(metadata, ensure_ascii=False))
    return arrays


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--train", type=Path, nargs="+", required=True)
    parser.add_argument("--validation", type=Path, nargs="+", required=True)
    parser.add_argument("--out", type=Path, required=True, help="new .npz file")
    for name, default in (("context", 25), ("future", 10), ("stride", 5)):
        parser.add_argument("--" + name, type=int, default=default)
    args = parser.parse_args()
    try:
        if args.out.suffix.lower() != ".npz":
            raise ValueError("--out must be a new .npz path")
        arrays = build(args.train, args.validation, context=args.context, future=args.future, stride=args.stride)
        args.out.parent.mkdir(parents=True, exist_ok=True)
        with args.out.open("xb") as f:
            np.savez_compressed(f, **arrays)
    except (ValueError, OSError, csv.Error) as exc:
        parser.error(str(exc))
    print(f"{args.out}  train={len(arrays['train_x'])}  validation={len(arrays['validation_x'])}")


if __name__ == "__main__":
    main()
