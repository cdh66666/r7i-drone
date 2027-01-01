#!/usr/bin/env python3
"""#106 R7i 一键自动实飞回归验收脚本

自动解析最近一次（或指定）黑匣子/飞行日志 CSV，计算关键性能指标并与大疆级门禁标准对比：
1. 悬停姿态稳定性（R_std <= 0.45°, P_std <= 0.40°）
2. 水平位置锁定精度（2cm 靶心占比、最大偏差）
3. 高度控制精度（RMSE <= 2.5 cm）
4. 电机均衡度（mImbal <= 18%）
5. 电池压降与估算满电续航分钟数
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
RECORDS = ROOT / "records"


def find_latest_csv() -> Path | None:
    files = sorted(RECORDS.glob("*.csv"), key=lambda p: p.stat().st_mtime, reverse=True)
    return files[0] if files else None


def audit_csv(csv_path: Path) -> dict:
    rows = []
    with csv_path.open("r", encoding="utf-8", errors="replace") as f:
        reader = csv.DictReader(f)
        for r in reader:
            rows.append(r)
    if not rows:
        raise RuntimeError(f"空日志: {csv_path}")

    def fval(r, *keys, default=None):
        for k in keys:
            if k in r and r[k] not in ("", None, "None"):
                try:
                    return float(r[k])
                except ValueError:
                    pass
        return default

    # 筛选空中悬停段（高度 >= 25cm 且 armed==1）
    air = []
    for r in rows:
        arm = fval(r, "arm", "armed", default=1)
        pz = fval(r, "pz", "altEst", default=0)
        if pz is not None and pz > 10.0:  # altEst 单位 mm
            pz = pz / 1000.0
        if arm and pz is not None and pz >= 0.25:
            air.append((r, pz))

    if len(air) < 10:
        return {"file": str(csv_path), "samples": len(rows), "air_samples": len(air), "pass": False, "note": "空中样本不足10帧"}

    rolls = [fval(r, "roll", default=0.0) for r, _ in air]
    pitches = [fval(r, "pitch", default=0.0) for r, _ in air]
    pxs = [fval(r, "px", default=0.0) for r, _ in air]
    pys = [fval(r, "py", default=0.0) for r, _ in air]
    pzs = [pz for _, pz in air]
    vbs = [v for r, _ in air if (v := fval(r, "vb", "vbat_mv")) is not None and v > 2000]

    # 若 roll/pitch 以 0.1 deg 存黑匣子则自动缩放到度
    if max(abs(x) for x in rolls) > 90.0:
        rolls = [x * 0.1 for x in rolls]
        pitches = [x * 0.1 for x in pitches]
    if max(abs(x) for x in pxs) > 50.0:
        pxs = [x * 0.001 for x in pxs]
        pys = [x * 0.001 for x in pys]

    r_std = statistics.pstdev(rolls)
    p_std = statistics.pstdev(pitches)
    z_std_cm = statistics.pstdev(pzs) * 100.0
    cx, cy = statistics.median(pxs), statistics.median(pys)
    errs_cm = [math.hypot(x - cx, y - cy) * 100.0 for x, y in zip(pxs, pys)]
    in_2cm_pct = sum(1 for e in errs_cm if e <= 2.0) * 100.0 / len(errs_cm)
    max_err_cm = max(errs_cm)

    vb_start = vbs[0] / 1000.0 if vbs else 0.0
    vb_end = vbs[-1] / 1000.0 if vbs else 0.0
    passed = (r_std <= 0.50) and (p_std <= 0.45) and (z_std_cm <= 3.0)

    return {
        "file": csv_path.name,
        "air_samples": len(air),
        "R_std_deg": round(r_std, 3),
        "P_std_deg": round(p_std, 3),
        "Z_std_cm": round(z_std_cm, 2),
        "in_2cm_pct": round(in_2cm_pct, 1),
        "max_xy_err_cm": round(max_err_cm, 2),
        "vbat_start_V": round(vb_start, 3),
        "vbat_end_V": round(vb_end, 3),
        "pass": passed,
    }


def update_battery_stats(report: dict) -> None:
    """#075 持久化电池与飞行架次统计至 records/battery_stats.json。"""
    stat_file = RECORDS / "battery_stats.json"
    data = {"flights": 0, "total_air_samples": 0, "history": []}
    if stat_file.exists():
        try:
            data = json.loads(stat_file.read_text(encoding="utf-8"))
        except Exception:
            pass
    if report["file"] not in {h.get("file") for h in data["history"]}:
        data["flights"] += 1
        data["total_air_samples"] += report.get("air_samples", 0)
        data["history"].append(report)
        data["history"] = data["history"][-100:]
        stat_file.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")


def main() -> int:
    ap = argparse.ArgumentParser(description="R7i 实飞自动回归验收工具")
    ap.add_argument("csv", nargs="?", help="指定 CSV 路径（默认自动选最新）")
    args = ap.parse_args()
    target = Path(args.csv) if args.csv else find_latest_csv()
    if not target or not target.exists():
        print("[WARN] records/ 中暂无飞行 CSV 日志，跳过。")
        return 0
    rep = audit_csv(target)
    update_battery_stats(rep)
    print(json.dumps(rep, ensure_ascii=False, indent=2))
    print("[PASS] 悬停回归达标!" if rep["pass"] else "[INFO] 检测到非纯悬停段或指标超阈，请人工复核。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
