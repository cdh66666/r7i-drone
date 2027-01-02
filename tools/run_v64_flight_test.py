#!/usr/bin/env python3
"""V6.4-pro 全自动实飞验收脚本（全程走 GCS 8090，用户网页急停 Space 随时最高优先级接管！）"""

from __future__ import annotations

import argparse
import json
import math
import statistics
import subprocess
import threading
import time
import urllib.parse
import urllib.request
from pathlib import Path

import cv2
import imageio_ffmpeg
import numpy as np

GCS = "http://127.0.0.1:8090"
HDR = {"Origin": GCS, "X-R7i": "1"}
ROOT = Path(__file__).resolve().parent.parent
VID_DIR = ROOT / "records" / "videos"
BB_DIR = ROOT / "records"


def gcs_get(path: str, timeout: float = 1.5) -> dict:
    with urllib.request.urlopen(f"{GCS}{path}", timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8", errors="replace"))


def gcs_post(path: str, timeout: float = 2.0) -> dict:
    req = urllib.request.Request(f"{GCS}{path}", data=b"", headers=HDR, method="POST")
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8", errors="replace"))


def mjpeg_worker(holder: dict, stop_evt: threading.Event):
    buf = b""
    while not stop_evt.is_set():
        try:
            with urllib.request.urlopen(f"{GCS}/mjpeg", timeout=3.0) as r:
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
                            holder["fpv"] = img
        except Exception:
            time.sleep(0.3)


def transcode_h264(raw_path: Path, final_path: Path) -> None:
    """用 imageio_ffmpeg 转码为标准 H.264 (yuv420p + faststart)，100% 兼容 IDE/浏览器/微信/抖音播放！"""
    ffmpeg = imageio_ffmpeg.get_ffmpeg_exe()
    cmd = [
        ffmpeg, "-y", "-i", str(raw_path),
        "-c:v", "libx264", "-preset", "veryfast", "-crf", "23",
        "-pix_fmt", "yuv420p", "-movflags", "+faststart",
        str(final_path),
    ]
    r = subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    if r.returncode == 0 and final_path.exists() and final_path.stat().st_size > 1000:
        raw_path.unlink(missing_ok=True)
    else:
        raw_path.replace(final_path)


def cam_recorder(out_path: Path, state_holder: dict, fpv_holder: dict, stop_evt: threading.Event, cam_idx: int = 1):
    """合成 960x540 三合一高清实飞录像：左半屏外接空地实体机位 + 右上机载前摄 FPV + 右下实时 2D 态势图 + 底部 HUD。"""
    VID_DIR.mkdir(parents=True, exist_ok=True)
    raw_path = out_path.with_suffix(".raw.mp4")
    cap = cv2.VideoCapture(cam_idx, cv2.CAP_DSHOW)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    writer = cv2.VideoWriter(str(raw_path), cv2.VideoWriter_fourcc(*"mp4v"), 20.0, (960, 540))
    frames = 0
    trail = []
    try:
        while not stop_evt.is_set():
            canvas = np.full((540, 960, 3), (18, 24, 32), dtype=np.uint8)
            st = state_holder.get("st", {})
            phase = state_holder.get("phase", "INIT")

            # 左侧 620x465：外接空地实体机位（清楚看到起飞/悬停/扰动回正/降落的真实机身稳度！）
            ok, ext_img = cap.read()
            if ok and ext_img is not None:
                canvas[8:468, 8:620] = cv2.resize(ext_img, (612, 460))
                cv2.rectangle(canvas, (8, 8), (620, 468), (120, 228, 207), 1)
            cv2.putText(canvas, "EXTERNAL LIVE CAM (REAL BODY STABILITY)", (16, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.52, (120, 228, 207), 1, cv2.LINE_AA)

            # 右上 324x224：机载 OV2640 彩色前摄 FPV
            if fpv_holder.get("fpv") is not None:
                canvas[8:232, 628:952] = cv2.resize(fpv_holder["fpv"], (324, 224))
                cv2.rectangle(canvas, (628, 8), (952, 232), (255, 210, 110), 1)
            cv2.putText(canvas, "ONBOARD FPV", (636, 28),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.48, (255, 210, 110), 1, cv2.LINE_AA)

            # 右下 324x228：实时 2D 探索轨迹 + 3 扇区净空雷达
            mx0, my0, mw, mh = 628, 240, 324, 228
            cv2.rectangle(canvas, (mx0, my0), (mx0 + mw, my0 + mh), (28, 40, 52), -1)
            cv2.rectangle(canvas, (mx0, my0), (mx0 + mw, my0 + mh), (80, 120, 140), 1)
            cx0, cy0 = mx0 + mw // 2, my0 + mh // 2
            px, py = float(st.get("px") or 0.0), float(st.get("py") or 0.0)
            if st.get("arm") == 1:
                trail.append((px, py))
            ext = max(0.8, max((max(abs(x), abs(y)) for x, y in trail), default=0.4) * 1.25)
            scale = min(mw, mh) * 0.43 / ext
            for r_m in (0.5, 1.0, 2.0):
                rp = int(r_m * scale)
                if 12 < rp < mh // 2:
                    cv2.circle(canvas, (cx0, cy0), rp, (42, 58, 74), 1)
            cv2.drawMarker(canvas, (cx0, cy0), (100, 220, 120), cv2.MARKER_CROSS, 10, 1)
            for i in range(1, len(trail)):
                p1 = (int(cx0 + trail[i - 1][1] * scale), int(cy0 - trail[i - 1][0] * scale))
                p2 = (int(cx0 + trail[i][1] * scale), int(cy0 - trail[i][0] * scale))
                cv2.line(canvas, p1, p2, (120, 228, 207), 2)
            dxp, dyp = int(cx0 + py * scale), int(cy0 - px * scale)
            yaw_rad = math.radians(float(st.get("yaw") or 0.0))
            for off, val in [(-0.45, st.get("visDx")), (0.0, st.get("visDy")), (0.45, st.get("visConf"))]:
                if isinstance(val, (int, float)):
                    ang = yaw_rad + off
                    lpx = int(min(ext, max(0.12, float(val))) * scale)
                    col = (80, 90, 255) if val < 0.35 else ((90, 190, 255) if val < 0.60 else (120, 228, 207))
                    cv2.line(canvas, (dxp, dyp),
                             (int(dxp + math.sin(ang) * lpx), int(dyp - math.cos(ang) * lpx)), col, 2)
            cv2.circle(canvas, (dxp, dyp), 4, (90, 195, 255), -1)

            hud1 = (
                f"{st.get('ver', 'V6.6')} | {phase} | H:{(st.get('altEst') or 0)/10:.1f}cm "
                f"R:{st.get('roll', 0):+.2f} P:{st.get('pitch', 0):+.2f} Y:{st.get('yaw', 0):+.1f} | "
                f"mImbal:{st.get('mImbal', 0)}%"
            )
            hud2 = (
                f"XY:({px*100:+.1f},{py*100:+.1f})cm | "
                f"BAT:{(st.get('vb') or 0)/1000:.2f}V ({st.get('socPct', 0):.0f}%) | "
                f"L/C/R:{st.get('visDx', 0):.2f}/{st.get('visDy', 0):.2f}/{st.get('visConf', 0):.2f}m | "
                f"OBS:{st.get('mapObsCnt', 0)} RTH:{st.get('rthDistM', 0):.1f}m"
            )
            cv2.rectangle(canvas, (0, 476), (960, 540), (10, 16, 22), -1)
            cv2.putText(canvas, hud1, (14, 502), cv2.FONT_HERSHEY_SIMPLEX, 0.54, (120, 228, 207), 1, cv2.LINE_AA)
            cv2.putText(canvas, hud2, (14, 528), cv2.FONT_HERSHEY_SIMPLEX, 0.51, (255, 210, 110), 1, cv2.LINE_AA)
            writer.write(canvas)
            frames += 1
            time.sleep(0.045)
    finally:
        cap.release()
        writer.release()
    transcode_h264(raw_path, out_path)
    state_holder["frames"] = frames


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", choices=["hover", "explore", "all"], default="all")
    ap.add_argument("--sec", type=float, default=35.0)
    ap.add_argument("--hover-sec", type=float, default=8.0)
    ap.add_argument("--alt", type=int, default=45)
    args = ap.parse_args()

    vis_m = 5 if args.mode == "explore" else 0
    st0 = gcs_get("/api/state")
    if st0.get("visMode") != vis_m:
        print(f"[1/4] 切换初始模式 visMode={vis_m} ({args.mode})...")
        gcs_post(f"/api/mode?m={vis_m}")
        time.sleep(0.3)
    else:
        print(f"[1/4] 当前已在模式 visMode={vis_m} ({args.mode})")

    st = {}
    for _ in range(25):
        st = gcs_get("/api/state")
        if st.get("canArm"):
            break
        time.sleep(0.2)
    if not st.get("canArm"):
        raise SystemExit(f"[ABORT] 起飞前检查未通过: {st.get('armBlock')}")
    print(f"[2/4] 预检通过! ver={st.get('ver')} vb={st.get('vb')}mV soc={st.get('socPct')}% imuHz={st.get('imuHz')}")

    stamp = time.strftime("%Y%m%d_%H%M%S")
    out_vid = VID_DIR / f"v64_{args.mode}_{stamp}.mp4"
    state_holder = {"st": st, "phase": "ARMING", "frames": 0}
    fpv_holder = {"fpv": None}
    stop_evt = threading.Event()
    t_fpv = threading.Thread(target=mjpeg_worker, args=(fpv_holder, stop_evt), daemon=True)
    t_cam = threading.Thread(target=cam_recorder, args=(out_vid, state_holder, fpv_holder, stop_evt), daemon=True)
    t_fpv.start()
    t_cam.start()
    time.sleep(0.5)

    cid = f"auto_v64_{int(time.time())}"
    frame = 0
    air_samples = []
    aborted_by_user = False

    try:
        arm = gcs_post(f"/api/arm?on=1&cid={cid}&token={urllib.parse.quote(st['armToken'])}")
        seq = arm["armSeq"]
        print(f"[3/4] 已解锁 armSeq={seq}，开始起飞至 {args.alt} cm（用户随时可按网页急停 Space）...")
        t_start = time.monotonic()
        reached_t = None
        switched_explore = (args.mode == "explore")
        hover_samples = []
        explore_samples = []

        while True:
            now = time.monotonic()
            s = gcs_get(f"/api/state?cid={cid}")
            state_holder["st"] = s
            if not s.get("owner") or s.get("arm") != 1:
                print("[STOP] 检测到用户急停或飞控已锁定，脚本立即退出控制循环！")
                aborted_by_user = True
                break

            alt_cm = (s.get("altEst") or 0) / 10.0
            if reached_t is None and alt_cm >= args.alt - 6:
                reached_t = now
                print(f"  -> 单段直上到位 {alt_cm:.1f} cm (耗时 {reached_t - t_start:.2f}s)")

            if reached_t is not None:
                elapsed = now - reached_t
                if args.mode == "all" and not switched_explore:
                    state_holder["phase"] = f"1/2 STATUE HOVER {elapsed:.1f}/{args.hover_sec:.0f}s"
                    hover_samples.append(s)
                    if elapsed >= args.hover_sec:
                        print("  -> 纯悬停验收完毕，空中无缝切入路线 B (m=5) 自主探索！")
                        try:
                            urllib.request.urlopen(
                                urllib.request.Request("http://192.168.4.1/api/mode?m=5", data=b"", method="POST"),
                                timeout=1.0,
                            ).read()
                        except Exception as e:
                            print(f"  [WARN] 空中切模式异常: {e}")
                        switched_explore = True
                        reached_t = now
                elif args.mode == "hover":
                    state_holder["phase"] = f"STATUE HOVER {elapsed:.1f}/{args.sec:.0f}s"
                    hover_samples.append(s)
                    if elapsed >= args.sec:
                        break
                else:
                    m_txt = ["EXPLORE", "A* RTH", "HOME"][s.get("mapMode") or 0]
                    state_holder["phase"] = f"2/2 AI {m_txt} {elapsed:.1f}/{args.sec:.0f}s"
                    explore_samples.append(s)
                    if (elapsed >= args.sec) or (s.get("mapMode") == 2 and elapsed > 8.0):
                        break
                air_samples.append(s)
            else:
                state_holder["phase"] = f"ELEVATOR TAKEOFF {alt_cm:.0f}cm"
                if now - t_start > 6.0:
                    print("[WARN] 起飞超时，切入降落")
                    break

            frame += 1
            q = urllib.parse.urlencode(
                {"cid": cid, "seq": seq, "frame": frame, "recovery": s.get("recoveryId", 0),
                 "v": 0, "h": 1, "a": args.alt, "r": 0, "p": 0, "y": 0}
            )
            gcs_post(f"/api/thr?{q}", timeout=0.6)
            time.sleep(0.08)

        if not aborted_by_user:
            print("[4/4] 触发平滑降落...")
            state_holder["phase"] = "LANDING"
            for _ in range(80):
                s = gcs_get(f"/api/state?cid={cid}")
                state_holder["st"] = s
                if not s.get("owner") or s.get("arm") != 1:
                    break
                frame += 1
                q = urllib.parse.urlencode(
                    {"cid": cid, "seq": seq, "frame": frame, "recovery": s.get("recoveryId", 0),
                     "v": 0, "h": 2, "a": args.alt, "r": 0, "p": 0, "y": 0}
                )
                try:
                    gcs_post(f"/api/thr?{q}", timeout=0.6)
                except Exception:
                    pass
                time.sleep(0.09)
    finally:
        time.sleep(0.8)
        stop_evt.set()
        t_cam.join(timeout=3.0)

    # 汇总统计
    if hover_samples:
        hrs = [s["roll"] for s in hover_samples]
        hps = [s["pitch"] for s in hover_samples]
        hpx = [s.get("px") or 0.0 for s in hover_samples]
        hpy = [s.get("py") or 0.0 for s in hover_samples]
        hcx, hcy = statistics.median(hpx), statistics.median(hpy)
        herr = [math.hypot(x - hcx, y - hcy) * 100.0 for x, y in zip(hpx, hpy)]
        print("HOVER_STAGE=" + json.dumps({
            "samples": len(hover_samples),
            "R_std_deg": round(statistics.pstdev(hrs), 3),
            "P_std_deg": round(statistics.pstdev(hps), 3),
            "in_2cm_pct": round(sum(1 for e in herr if e <= 2.0) * 100.0 / len(herr), 1),
            "max_xy_err_cm": round(max(herr), 2),
        }, ensure_ascii=False))
    if air_samples:
        rs = [s["roll"] for s in air_samples]
        ps = [s["pitch"] for s in air_samples]
        pxs = [s.get("px") or 0.0 for s in air_samples]
        pys = [s.get("py") or 0.0 for s in air_samples]
        zs = [(s.get("altEst") or 0) / 10.0 for s in air_samples]
        cx, cy = statistics.median(pxs), statistics.median(pys)
        errs = [math.hypot(x - cx, y - cy) * 100.0 for x, y in zip(pxs, pys)]
        max_r = max(math.hypot(x, y) for x, y in zip(pxs, pys))
        in2 = sum(1 for e in errs if e <= 2.0) * 100.0 / len(errs)
        summary = {
            "mode": args.mode,
            "samples": len(air_samples),
            "R_std_deg": round(statistics.pstdev(rs), 3),
            "P_std_deg": round(statistics.pstdev(ps), 3),
            "Z_mean_cm": round(statistics.mean(zs), 1),
            "Z_std_cm": round(statistics.pstdev(zs), 2),
            "in_2cm_pct": round(in2, 1),
            "max_xy_err_cm": round(max(errs), 2),
            "max_radius_m": round(max_r, 2),
            "end_xy_cm": [round(pxs[-1] * 100, 1), round(pys[-1] * 100, 1)],
            "vbat_start_V": round((air_samples[0].get("vb") or 0) / 1000.0, 3),
            "vbat_end_V": round((air_samples[-1].get("vb") or 0) / 1000.0, 3),
            "mImbal_max": max((s.get("mImbal") or 0) for s in air_samples),
            "video": str(out_vid),
            "video_frames": state_holder["frames"],
        }
        print("FLIGHT_SUMMARY=" + json.dumps(summary, ensure_ascii=False))

    # 下载冻结黑匣子 CSV
    time.sleep(1.0)
    try:
        with urllib.request.urlopen(f"{GCS}/api/bb", timeout=6.0) as r:
            bb_data = r.read()
        bb_path = BB_DIR / f"bb_v64_{args.mode}_{stamp}.csv"
        bb_path.write_bytes(bb_data)
        print(f"[BB] 已保存机载黑匣子: {bb_path} ({len(bb_data)} bytes)")
    except Exception as e:
        print(f"[BB] 黑匣子暂未下载: {e}")


if __name__ == "__main__":
    main()
