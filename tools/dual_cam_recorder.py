#!/usr/bin/env python3
"""#100 全自动双机位同步录像器（外接相机 + 机载前摄 + 实时状态 HUD -> H.264 MP4）

一键同时录制外部大视场机位 + R7i 机载前摄 MJPEG + 实时姿态/AI净空雷达 HUD，
自动编码 H.264 MP4 控制体积，直接可用于抖音发布与复盘。
"""

from __future__ import annotations

import argparse
import json
import threading
import time
import urllib.request
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
OUT_DIR = ROOT / "records" / "videos"


def fetch_state(gcs_url: str) -> dict:
    try:
        with urllib.request.urlopen(f"{gcs_url}/api/state", timeout=0.25) as r:
            return json.loads(r.read().decode("utf-8", errors="replace"))
    except Exception:
        return {}


def mjpeg_reader(url: str, holder: dict, stop_evt: threading.Event):
    buf = b""
    while not stop_evt.is_set():
        try:
            with urllib.request.urlopen(url, timeout=3.0) as r:
                while not stop_evt.is_set():
                    chunk = r.read(4096)
                    if not chunk:
                        break
                    buf += chunk
                    a = buf.find(b"\xff\xd8")
                    b = buf.find(b"\xff\xd9", a + 2) if a != -1 else -1
                    if a != -1 and b != -1:
                        jpg = buf[a : b + 2]
                        buf = buf[b + 2 :]
                        img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
                        if img is not None:
                            holder["frame"] = img
        except Exception:
            time.sleep(0.5)


def record_dual(gcs_url: str, cam_idx: int, duration_s: float, out_path: Path):
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    cap = cv2.VideoCapture(cam_idx, cv2.CAP_DSHOW)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 960)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 540)
    holder = {"frame": None}
    stop_evt = threading.Event()
    t = threading.Thread(target=mjpeg_reader, args=(f"{gcs_url}/mjpeg", holder, stop_evt), daemon=True)
    t.start()

    fourcc = cv2.VideoWriter_fourcc(*"mp4v")
    writer = cv2.VideoWriter(str(out_path), fourcc, 20.0, (960, 540))
    t0 = time.monotonic()
    frames = 0
    try:
        while time.monotonic() - t0 < duration_s:
            ok, ext = cap.read()
            if not ok or ext is None:
                ext = np.zeros((540, 960, 3), dtype=np.uint8)
            else:
                ext = cv2.resize(ext, (960, 540))
            if holder["frame"] is not None:
                pip = cv2.resize(holder["frame"], (240, 180))
                ext[14:194, 706:946] = pip
                cv2.rectangle(ext, (706, 14), (946, 194), (120, 228, 207), 2)
            st = fetch_state(gcs_url)
            hud = (
                f"R7i {st.get('ver', '--')} | H:{(st.get('altEst') or 0)/10:.1f}cm "
                f"R:{st.get('roll', 0):.1f} P:{st.get('pitch', 0):.1f} "
                f"BAT:{(st.get('vb') or 0)/1000:.2f}V ({st.get('socPct', 0):.0f}%) "
                f"L/C/R:{st.get('visDx', 0):.2f}/{st.get('visDy', 0):.2f}/{st.get('visConf', 0):.2f}m"
            )
            cv2.rectangle(ext, (0, 504), (960, 540), (16, 24, 34), -1)
            cv2.putText(ext, hud, (12, 528), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (120, 228, 207), 1, cv2.LINE_AA)
            writer.write(ext)
            frames += 1
            time.sleep(0.045)
    finally:
        stop_evt.set()
        cap.release()
        writer.release()
    print(f"[OK] 双机位录像已保存: {out_path} ({frames} 帧)")


def main():
    ap = argparse.ArgumentParser(description="R7i 全自动双机位同步录像器")
    ap.add_argument("--gcs", default="http://127.0.0.1:8090")
    ap.add_argument("--cam", type=int, default=0)
    ap.add_argument("--sec", type=float, default=20.0)
    ap.add_argument("--out", default=str(OUT_DIR / f"dual_{time.strftime('%Y%m%d_%H%M%S')}.mp4"))
    args = ap.parse_args()
    record_dual(args.gcs, args.cam, args.sec, Path(args.out))


if __name__ == "__main__":
    main()
