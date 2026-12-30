"""Local evidence export. Only kinematic fields go into the offline player."""

import argparse
import csv
import json
from pathlib import Path


def read(path):
    with path.open(encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


def frames(rows, key, factor, position):
    start = float(rows[0][key])
    result = []
    for r in rows:
        d = {"ms": round((float(r[key]) - start) * factor)}
        for k in ("roll", "pitch", "yaw", "altEst", "vb"):
            d[k] = float(r[k])
        if position:
            for k in ("px", "py", "fdx", "fdy", "fq"):
                d[k] = float(r[k])
        result.append(d)
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("flight", type=Path)
    parser.add_argument("hand", type=Path)
    args = parser.parse_args()
    flight = [x for x in read(args.flight) if 1798437503.656 <= float(x["ts"]) <= 1798437506.067]
    if len(flight) != 114 or any(float(x["px"]) or float(x["py"]) for x in flight):
        raise ValueError("flight does not match December 28 log")
    flight = frames(flight, "ts", 1000, False)
    hand = read(args.hand)
    if len(hand) != 174 or any(int(x["arm"]) or int(x["thr"]) for x in hand):
        raise ValueError("hand test does not match December 30 log")
    hand = frames(hand, "unix_ms", 1, True)
    for cutoff in (40, 110, 150):
        first = next(x["ms"] for x in flight if x["altEst"] >= cutoff)
        print(cutoff, flight[-1]["ms"] - first, "ms from first threshold crossing to end")
    print("Hand samples", len(hand), "duration", hand[-1]["ms"], "ms")
    data = [
        dict(
            source="12 月 28 日 · 短航段",
            frames=flight,
            note="114 条地面站数据，最高 15.8 cm。首次达到 4 cm 后仅余 0.668 秒。旧 UDP 无位置字段，隐藏未能确认新鲜度的零值。",
        ),
        dict(
            source="12 月 30 日 · 手持平移",
            frames=hand,
            note="174 条实机手持记录，全程未解锁。20.9 秒内最高 32.6 cm。手动位移没有外部距离真值。",
        ),
    ]
    dst = Path(__file__).resolve().parents[1] / "web" / "evidence.json"
    dst.write_text(json.dumps(data, ensure_ascii=False, separators=(",", ":")) + "\n", encoding="utf8")


if __name__ == "__main__":
    main()
