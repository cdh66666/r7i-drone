"""Summarize frozen R7i black boxes without treating motor output as proof of flight."""
import csv
import json
import math
import sys
from pathlib import Path


def review(data):
    lines = data.decode("utf-8-sig").splitlines()
    header = dict(item.split("=", 1) for item in lines[0].split()[1:])
    rows = list(csv.DictReader(lines[1:]))
    if header.get("frozen") != "1" or not rows or len(rows) != int(header["n"]):
        raise ValueError("黑匣子为空、未冻结或传输不完整")
    for row in rows:
        if None in row or any(v is None or not math.isfinite(float(v)) for v in row.values()):
            raise ValueError("记录列缺失或数值无效")
    active = [row for row in rows if float(row["thr"]) > 0 and
              any(float(row["o"+str(i)]) > 0 for i in range(1, 5))]
    result = dict(seq=int(header["seq"]), reason=int(header["reason"]), frames=len(rows),
                  output_frames=len(active), at_arm=header if header.get("atArm") == "1" else None)
    if 'dtUs' in rows[0]:
        intervals=sorted(int(r['dtUs']) for r in rows)
        result.update(duration_s=round(sum(intervals)/1e6,3),max_period_us=intervals[-1],
                      p99_period_us=intervals[int(.99*len(intervals))],
                      max_command_age_ms=max(int(r['age']) for r in rows),
                      min_voltage_mv=min(int(r['vb']) for r in rows),
                      valid_range_frames=sum(int(r['rangeMm'])>0 for r in rows))
        if active:
            result.update(saturation_pct=round(100*sum(int(r["flags"])&1 for r in active)/len(active),2),
                          peak_yaw_dps=max(abs(float(r["gy"])) for r in active),
                          peak_roll_deg=max(abs(float(r["roll"])) for r in active),
                          peak_pitch_deg=max(abs(float(r["pitch"])) for r in active))
    if not active:
        return dict(result, note="无正油门电机输出，不评估飞行表现")
    for axis in "RPY":
        target = "sp"+axis
        if target not in active[0]:
            continue
        errors = [float(r[target])-float(r["g"+axis.lower()]) for r in active]
        result[axis+"_rate_rmse_dps"] = round(math.sqrt(sum(x*x for x in errors)/len(errors)), 2)
    result["note"] = "仅统计有输出的帧，不能据此判定离地"
    return result


if __name__ == "__main__":
    for filename in sys.argv[1:]:
        print(json.dumps(review(Path(filename).read_bytes()), ensure_ascii=False, indent=2))
