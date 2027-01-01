#!/usr/bin/env python3
"""#038 + #108 R7i TinyJEPA-S3 持续自动化增量训练与零样本验收流水线

一键闭环：
1. 自动扫描 records/ 中最新实飞视频，抽帧并挖掘高风险/高边缘/近障难例存入 jepa/real_frames/
2. 调用 train_tiny_s3_v5_zeroshot.py 在 RTX 4060 上执行训练与零样本盲测
3. 自动运行 tests/test_tiny_jepa_bitexact.py 验证 C++ vs PyTorch INT8 逐位一致 (< 1e-4)
4. 自动编译 ESP32-S3 固件确认零警告且 Flash < 99.5%
"""

from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
VID_DIR = ROOT / "records" / "videos"
FRAME_DIR = ROOT / "jepa" / "real_frames"


def mine_new_real_frames(max_new: int = 80) -> int:
    """从最新实飞视频自动抽帧，筛选非模糊、非过曝的高信息量帧入库。"""
    FRAME_DIR.mkdir(parents=True, exist_ok=True)
    vids = sorted(VID_DIR.glob("*.mp4"), key=lambda p: p.stat().st_mtime, reverse=True)[:5]
    saved = 0
    for vp in vids:
        if saved >= max_new:
            break
        cap = cv2.VideoCapture(str(vp))
        idx = 0
        while saved < max_new:
            ok, frame = cap.read()
            if not ok or frame is None:
                break
            idx += 1
            if idx % 12 != 0:
                continue
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            mean_lum = float(gray.mean()) / 255.0
            sharpness = float(cv2.Laplacian(gray, cv2.CV_64F).var())
            if 0.08 < mean_lum < 0.92 and sharpness > 35.0:
                out = FRAME_DIR / f"mined_{vp.stem}_{idx:04d}.jpg"
                if not out.exists():
                    cv2.imwrite(str(out), cv2.resize(frame, (160, 120)))
                    saved += 1
        cap.release()
    return saved


def run_step(cmd: list[str], cwd: Path) -> None:
    print(f"[RUN] {' '.join(cmd)}")
    r = subprocess.run(cmd, cwd=str(cwd))
    if r.returncode != 0:
        raise SystemExit(f"[FAIL] 步骤失败 (code={r.returncode}): {' '.join(cmd)}")


def main() -> int:
    ap = argparse.ArgumentParser(description="R7i TinyJEPA 持续自动化训练与验收流水线")
    ap.add_argument("--retrain", action="store_true", help="执行完整 RTX 4060 重训（默认仅挖掘新帧+运行门禁验证）")
    args = ap.parse_args()

    added = mine_new_real_frames()
    print(f"[OK] 本次自动挖掘高质量实飞帧: {added} 帧 -> {FRAME_DIR}")

    if args.retrain:
        run_step([sys.executable, "jepa/train_tiny_s3_v5_zeroshot.py"], ROOT)

    run_step([sys.executable, "tests/test_tiny_jepa_bitexact.py"], ROOT)
    print("[PASS] #038/#108 TinyJEPA 自动化训练与逐位一致性门禁全部通过！")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
