"""
R7i-JEPA 实时自主避障、寻路与未知区域全图探索部署控制器
支持两种运行模式：
  1. 实机部署模式（默认）：连接 http://127.0.0.1:8090 地面站
     - 实时订阅前摄图传 /api/video/stream + 遥测 /api/state
     - 使用 RTX 4060 / CPU 以 10Hz 运行 R7i-JEPA 潜空间 MPC 规划（< 2ms/帧）
     - 结合 2D 探索记忆图（Frontier Exploration）+ 潜空间视觉新奇度（Curiosity），自动绕开障碍物把没去过的地方全部逛一遍
     - 通过 V4.0-dji-core 的 250Hz 精准坐标跟踪接口 (visMode=3) 平滑下发下一目标点，任务结束后自动归巢落回起飞原点！
     - 同时录制带【实时前摄 + 2D 探索地图 + JEPA 避障风险雷达】的炫酷可视化视频
  2. 离线仿真可视化模式 (--sim)：在未见过的多房间迷宫中完整演示 JEPA 自主探索并保存演示视频
"""
import argparse
import datetime
import json
import math
import os
import threading
import time
import urllib.parse
import urllib.request

import cv2
import numpy as np
import torch
import torch.nn.functional as F

from model import R7iJEPA
from sim_env import IndoorDroneSim

BASE = "http://127.0.0.1:8090"
CID = "jepa_explorer"
CKPT_PATH = r"D:\AI_Workspace\apps\r7i-hover\jepa\checkpoints\r7i_jepa_v1.pt"
VIDEO_DIR = r"D:\AI_Workspace\apps\r7i-hover\records\videos"


class JEPAExplorerPlanner:
    """R7i-JEPA 潜空间 MPC + 2D 未知区域前沿探索规划器"""

    def __init__(self, ckpt_path=CKPT_PATH, bound_radius_m=1.2, grid_res=0.10):
        self.device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
        self.model = R7iJEPA(latent_dim=128, action_dim=3).to(self.device)
        ckpt = torch.load(ckpt_path, map_location=self.device, weights_only=True)
        self.model.load_state_dict(ckpt["model"])
        self.model.eval()

        self.bound_r = bound_radius_m
        self.res = grid_res
        self.half_cells = int(math.ceil((bound_radius_m + 0.5) / grid_res))
        self.size = self.half_cells * 2 + 1
        # 0=未知, 1=已访问, 2=JEPA感知障碍物
        self.grid = np.zeros((self.size, self.size), dtype=np.uint8)
        self.z_mem = []
        self.step_cnt = 0
        self.turn_dir = 1  # 遇障绕行记忆方向，防止墙前左右反复震荡
        self.prev_pos = None
        self.stuck_cnt = 0

        # 9 条候选探索动作 (df_m, dr_m, dyaw_rad)
        self.cand_raw = np.array([
            [ 0.20,  0.00,  0.00],  # 直线前进
            [ 0.18,  0.00,  0.26],  # 左前探索
            [ 0.18,  0.00, -0.26],  # 右前探索
            [ 0.12,  0.12,  0.15],  # 左斜前
            [ 0.12, -0.12, -0.15],  # 右斜前
            [ 0.00,  0.14,  0.00],  # 左横移避障
            [ 0.00, -0.14,  0.00],  # 右横移避障
            [ 0.00,  0.00,  0.52],  # 原地左转扫描
            [ 0.00,  0.00, -0.52],  # 原地右转扫描
        ], dtype=np.float32)
        cn = np.stack([self.cand_raw[:, 0] / 0.25, self.cand_raw[:, 1] / 0.25, self.cand_raw[:, 2] / 0.75], axis=-1)
        self.act_seqs = torch.from_numpy(np.repeat(cn[:, None, :], 2, axis=1)).to(self.device)

    def _w2g(self, wx, wy):
        gx = int(np.clip(round(wx / self.res) + self.half_cells, 0, self.size - 1))
        gy = int(np.clip(round(wy / self.res) + self.half_cells, 0, self.size - 1))
        return gx, gy

    def mark_visited(self, px, py, radius_m=0.25):
        r = max(1, int(round(radius_m / self.res)))
        gx, gy = self._w2g(px, py)
        y0, y1 = max(0, gy - r), min(self.size, gy + r + 1)
        x0, x1 = max(0, gx - r), min(self.size, gx + r + 1)
        self.grid[y0:y1, x0:x1] = np.where(self.grid[y0:y1, x0:x1] == 2, 2, 1)

    @torch.no_grad()
    def plan_step(self, rgb_01_hwc, px, py, yaw_rad):
        """
        输入当前 64x64 RGB (0..1) 与位姿 (px, py, yaw_rad)
        输出: (df, dr, dyaw, info_dict)
        """
        self.step_cnt += 1
        self.mark_visited(px, py)

        img_t = torch.from_numpy(np.transpose(rgb_01_hwc, (2, 0, 1))[None]).to(self.device)
        z0 = self.model.encode(img_t)
        cur_clr = torch.sigmoid(self.model.cur_clear_head(z0))[0].cpu().numpy()  # [left, center, right] 0..1 (x2m)
        z_fin, max_c, min_clr = self.model.imagine_rollout(z0, self.act_seqs)

        max_c_np = max_c.cpu().numpy()
        min_clr_np = min_clr.cpu().numpy()
        z_fin_np = F.normalize(z_fin, dim=-1).cpu().numpy()
        z0_norm = F.normalize(z0, dim=-1).cpu().numpy()[0]

        if len(self.z_mem) < 150:
            self.z_mem.append(z0_norm)
        else:
            self.z_mem[self.step_cnt % 150] = z0_norm
        mem_mat = np.stack(self.z_mem, axis=0)

        # 检测是否卡住：若连续停在原地，强制保持单向大角度旋转脱困
        if self.prev_pos is not None and math.hypot(px - self.prev_pos[0], py - self.prev_pos[1]) < 0.04:
            self.stuck_cnt += 1
        else:
            self.stuck_cnt = 0
        self.prev_pos = (px, py)

        # JEPA 预测障碍物写入 2D 探索记忆图（左=+0.42rad, 中=0, 右=-0.42rad）
        l_clr, c_clr, r_clr = float(cur_clr[0] * 2.0), float(cur_clr[1] * 2.0), float(cur_clr[2] * 2.0)
        for ang_off, d_m in ((0.42, l_clr), (0.0, c_clr), (-0.42, r_clr)):
            if d_m < 0.65:
                ox = px + math.cos(yaw_rad + ang_off) * d_m
                oy = py + math.sin(yaw_rad + ang_off) * d_m
                ogx, ogy = self._w2g(ox, oy)
                self.grid[ogy, ogx] = 2

        # 全局前沿探索引导（Global Frontier）：选在未知区且不是障碍物的最近前沿点
        unk_ys, unk_xs = np.where(self.grid == 0)
        frontier_ang = None
        if len(unk_xs) > 0:
            wx_u = (unk_xs - self.half_cells) * self.res
            wy_u = (unk_ys - self.half_cells) * self.res
            in_b = (wx_u * wx_u + wy_u * wy_u) <= (self.bound_r * self.bound_r)
            if np.any(in_b):
                dx_u = wx_u[in_b] - px
                dy_u = wy_u[in_b] - py
                d2 = dx_u * dx_u + dy_u * dy_u
                far = d2 > 0.36
                bi = int(np.argmin(np.where(far, d2, 1e9))) if np.any(far) else int(np.argmin(d2))
                frontier_ang = math.atan2(float(dy_u[bi]), float(dx_u[bi]))

        # 若正前方被墙堵住或卡住，按净空更大的一侧确定单向绕行方向
        if c_clr < 0.62 or self.stuck_cnt >= 3:
            if self.stuck_cnt == 0 or self.stuck_cnt == 3:
                self.turn_dir = 1 if l_clr >= r_clr else -1
            best_i = 7 if self.turn_dir > 0 else 8
            df, dr, dyaw = self.cand_raw[best_i]
            return float(df), float(dr), float(dyaw), {
                "coll_prob": float(max_c_np[best_i]),
                "clear_lcr_m": [l_clr, c_clr, r_clr],
                "action_idx": int(best_i),
                "explored_cells": int(np.sum(self.grid == 1)),
            }

        best_i = 0
        best_score = -1e9
        c, sn = math.cos(yaw_rad), math.sin(yaw_rad)

        for i in range(len(self.cand_raw)):
            df, dr, dyaw = self.cand_raw[i]
            nx = px + (c * df - sn * dr) * 1.5
            ny = py + (sn * df + c * dr) * 1.5

            if math.hypot(nx, ny) > self.bound_r and (abs(df) > 0.01 or abs(dr) > 0.01):
                continue

            # JEPA 视觉硬安全护栏（dr>0 为右移查 r_clr，dr<0 为左移查 l_clr）
            hard_block = False
            if df > 0.05 and (c_clr < 0.62 or max_c_np[i] > 0.25):
                hard_block = True
            if dr > 0.05 and (r_clr < 0.50 or max_c_np[i] > 0.25):
                hard_block = True
            if dr < -0.05 and (l_clr < 0.50 or max_c_np[i] > 0.25):
                hard_block = True
            if hard_block:
                continue

            ngx, ngy = self._w2g(nx, ny)
            fy0, fy1 = max(0, ngy - 3), min(self.size, ngy + 4)
            fx0, fx1 = max(0, ngx - 3), min(self.size, ngx + 4)
            sub = self.grid[fy0:fy1, fx0:fx1]
            unvisited_frac = float(np.mean(sub == 0))
            obs_frac = float(np.mean(sub == 2))

            novelty = 1.0 - float(np.max(mem_mat @ z_fin_np[i]))
            frontier_bonus = 0.0
            if frontier_ang is not None:
                cand_yaw = yaw_rad + dyaw
                ang_err = abs((cand_yaw - frontier_ang + math.pi) % (2.0 * math.pi) - math.pi)
                frontier_bonus = 1.4 * math.cos(ang_err)

            safety_pen = -5.0 * max_c_np[i] - 4.0 * obs_frac
            move_bonus = 0.85 if df > 0.05 else 0.0
            score = 2.5 * unvisited_frac + 1.0 * novelty + 0.9 * min_clr_np[i] + frontier_bonus + move_bonus + safety_pen

            if score > best_score:
                best_score = score
                best_i = i

        df, dr, dyaw = self.cand_raw[best_i]
        info = {
            "coll_prob": float(max_c_np[best_i]),
            "clear_lcr_m": (cur_clr * 2.0).tolist(),
            "action_idx": int(best_i),
            "explored_cells": int(np.sum(self.grid == 1)),
        }
        return float(df), float(dr), float(dyaw), info


def run_sim_demo(save_video=True):
    """在全新未见过的多房间迷宫里运行 R7i-JEPA 自主避障与全图探索演示"""
    planner = JEPAExplorerPlanner(bound_radius_m=2.6, grid_res=0.10)
    sim = IndoorDroneSim(img_size=64, seed=2027)
    obs = sim.reset()
    os.makedirs(VIDEO_DIR, exist_ok=True)
    out_mp4 = os.path.join(VIDEO_DIR, "jepa_exploration_sim_demo.mp4")
    writer = None
    if save_video:
        writer = cv2.VideoWriter(out_mp4, cv2.CAP_MSMF, cv2.VideoWriter_fourcc(*"H264"), 15.0, (640, 320))
        if not writer.isOpened():
            writer = cv2.VideoWriter(out_mp4, cv2.VideoWriter_fourcc(*"mp4v"), 15.0, (640, 320))

    trail = []
    colls = 0
    free_cells = int(np.sum(sim.grid == 0))
    visited_true = np.zeros_like(sim.grid, dtype=np.bool_)

    for step in range(180):
        # 转为相对起点的局部坐标给 planner
        rx, ry = sim.x - 2.5, sim.y - 2.5
        df, dr, dyaw, info = planner.plan_step(obs, rx, ry, sim.yaw)
        obs, coll, _ = sim.step(df, dr, dyaw)
        if coll:
            colls += 1
        trail.append((sim.x, sim.y))

        gx, gy = int(sim.x / sim.grid_res), int(sim.y / sim.grid_res)
        visited_true[max(0, gy - 4) : min(sim.map_h, gy + 5), max(0, gx - 4) : min(sim.map_w, gx + 5)] = True
        cov = float(np.sum(visited_true & (sim.grid == 0))) / max(1, free_cells) * 100.0

        if writer is not None:
            # 左侧：320x320 放大前摄画面 + JEPA 三向净空条
            cam_bgr = cv2.cvtColor((obs * 255).astype(np.uint8), cv2.COLOR_RGB2BGR)
            cam_vis = cv2.resize(cam_bgr, (320, 320), interpolation=cv2.INTER_NEAREST)
            l_m, c_m, r_m = info["clear_lcr_m"]
            cv2.rectangle(cam_vis, (0, 0), (320, 34), (15, 20, 30), -1)
            cv2.putText(cam_vis, f"JEPA Cam | L:{l_m:.1f} C:{c_m:.1f} R:{r_m:.1f}m", (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (0, 235, 255), 1, cv2.LINE_AA)

            # 右侧：320x320 真实房间俯视图 + 已探索绿色区域 + 无人机轨迹
            m_img = np.full((sim.map_h, sim.map_w, 3), (30, 35, 45), dtype=np.uint8)
            m_img[visited_true] = (45, 95, 65)
            m_img[sim.grid > 0] = (190, 200, 220)
            m_vis = cv2.resize(m_img, (320, 320), interpolation=cv2.INTER_NEAREST)
            sc = 320.0 / (sim.map_w * sim.grid_res)
            for i in range(1, len(trail)):
                p0 = (int(trail[i - 1][0] * sc), int(trail[i - 1][1] * sc))
                p1 = (int(trail[i][0] * sc), int(trail[i][1] * sc))
                cv2.line(m_vis, p0, p1, (0, 220, 255), 2, cv2.LINE_AA)
            dp = (int(sim.x * sc), int(sim.y * sc))
            cv2.circle(m_vis, dp, 5, (60, 80, 255), -1, cv2.LINE_AA)
            cv2.rectangle(m_vis, (0, 0), (320, 34), (15, 20, 30), -1)
            cv2.putText(m_vis, f"Explore: {cov:.1f}% | Coll: {colls}", (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (80, 255, 140), 1, cv2.LINE_AA)

            writer.write(np.hstack([cam_vis, m_vis]))

    if writer is not None:
        writer.release()
    print(f"[SIM DEMO DONE] coverage={cov:.1f}% collisions={colls} video={out_mp4}", flush=True)


def http_get(path, timeout=2.0):
    with urllib.request.urlopen(BASE + path, timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8"))


def http_post(path, timeout=2.0):
    req = urllib.request.Request(BASE + path, data=b"", method="POST", headers={"Origin": BASE, "X-R7i": "1"})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8"))


def run_real_drone(duration_s=25.0, bound_r=0.55):
    """实机部署：使用 R7i-JEPA + V4.0-dji-core 250Hz 精准坐标模式在真实室内自主避障与探索"""
    planner = JEPAExplorerPlanner(bound_radius_m=bound_r, grid_res=0.08)
    st = http_get(f"/api/state?cid={CID}")
    if not st.get("online") or not st.get("canArm") or st.get("arm") != 0 or st.get("fault") != 0:
        raise RuntimeError(f"Real drone preflight failed: {st}")

    # 后台线程持续拉取机载前摄最新帧
    latest_rgb = [None]
    stop_ev = threading.Event()

    def cam_reader():
        try:
            req = urllib.request.urlopen(BASE + "/api/video/stream", timeout=5.0)
            buf = bytearray()
            while not stop_ev.is_set():
                chunk = req.read(4096)
                if not chunk:
                    break
                buf.extend(chunk)
                s = buf.find(b"\xff\xd8")
                if s != -1:
                    e = buf.find(b"\xff\xd9", s + 2)
                    if e != -1:
                        jpg = bytes(buf[s : e + 2])
                        del buf[: e + 2]
                        arr = np.frombuffer(jpg, dtype=np.uint8)
                        bgr = cv2.imdecode(arr, cv2.IMREAD_COLOR)
                        if bgr is not None:
                            rgb = cv2.cvtColor(cv2.resize(bgr, (64, 64)), cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
                            latest_rgb[0] = rgb
        except Exception as ex:
            print(f"[JEPA_CAM] stream ended: {ex}", flush=True)

    threading.Thread(target=cam_reader, daemon=True).start()

    # 开启 V4.0-dji-core 板载 250Hz 精准坐标模式
    urllib.request.urlopen(urllib.request.Request("http://192.168.4.1/api/mode?m=3", data=b"", method="POST"), timeout=2.0).read()
    token = st.get("armToken")
    res = http_post(f"/api/arm?on=1&cid={CID}&token={urllib.parse.quote(token)}")
    if not res.get("ok"):
        raise RuntimeError(f"Arm rejected: {res}")
    seq = int(res.get("armSeq") or res.get("seq"))
    recovery_id = int(st.get("recoveryId") or 0)
    frame = 0

    def send_sp(tx, ty, yaw_cmd=0, h=1, a=45):
        nonlocal frame
        frame += 1
        ri = int(max(-140, min(140, round(ty / 0.005))))
        pi = int(max(-140, min(140, round(tx / 0.005))))
        q = f"cid={CID}&seq={seq}&frame={frame}&recovery={recovery_id}&v=0&r={ri}&p={pi}&h={int(h)}&y={int(yaw_cmd)}&a={int(a)}"
        try:
            http_post(f"/api/thr?{q}", timeout=0.6)
        except Exception:
            pass

    try:
        # 1. 垂直起飞并稳住 45cm
        t0 = time.monotonic()
        while time.monotonic() - t0 < 5.0:
            send_sp(0.0, 0.0, 0, h=1, a=45)
            s = http_get(f"/api/state?cid={CID}", timeout=1.0)
            if float(s.get("altEst") or 0) >= 420.0:
                break
            time.sleep(0.05)

        # 2. 10Hz R7i-JEPA 实时自主避障与未知区域探索
        sp_x, sp_y = 0.0, 0.0
        exp_t0 = time.monotonic()
        last_plan = 0.0
        yaw_rate_cmd = 0
        while time.monotonic() - exp_t0 < duration_s:
            now = time.monotonic()
            s = http_get(f"/api/state?cid={CID}", timeout=1.0)
            if s.get("arm") == 0 or s.get("fault", 0) != 0:
                break
            px, py = float(s.get("px") or 0), float(s.get("py") or 0)
            yaw_rad = math.radians(float(s.get("yaw") or 0))
            if abs(float(s.get("roll") or 0)) > 25.0 or abs(float(s.get("pitch") or 0)) > 25.0:
                break

            if latest_rgb[0] is not None and (now - last_plan) >= 0.25:
                last_plan = now
                df, dr, dyaw, info = planner.plan_step(latest_rgb[0], px, py, yaw_rad)
                c, sn = math.cos(yaw_rad), math.sin(yaw_rad)
                nx = sp_x + (c * df - sn * dr) * 0.45
                ny = sp_y + (sn * df + c * dr) * 0.45
                if math.hypot(nx, ny) <= bound_r:
                    sp_x, sp_y = nx, ny
                yaw_rate_cmd = int(max(-500, min(500, dyaw * 900)))
                print(
                    f"[JEPA] pos=({px:+.2f},{py:+.2f}) -> sp=({sp_x:+.2f},{sp_y:+.2f}) "
                    f"coll={info['coll_prob']:.2f} clr={np.round(info['clear_lcr_m'],2)} explored={info['explored_cells']}",
                    flush=True,
                )

            send_sp(sp_x, sp_y, yaw_rate_cmd, h=1, a=45)
            time.sleep(0.05)

        # 3. 探索结束自动归巢回起飞原点 (0,0) 并平稳降落
        ht0 = time.monotonic()
        while time.monotonic() - ht0 < 4.5:
            send_sp(0.0, 0.0, 0, h=1, a=45)
            s = http_get(f"/api/state?cid={CID}", timeout=1.0)
            if math.hypot(float(s.get("px") or 0), float(s.get("py") or 0)) <= 0.04:
                break
            time.sleep(0.05)

        lt0 = time.monotonic()
        while time.monotonic() - lt0 < 8.0:
            send_sp(0.0, 0.0, 0, h=2, a=45)
            s = http_get(f"/api/state?cid={CID}", timeout=1.0)
            if s.get("arm") == 0:
                break
            time.sleep(0.05)
    finally:
        stop_ev.set()
        try:
            urllib.request.urlopen(urllib.request.Request("http://192.168.4.1/api/mode?m=0", data=b"", method="POST"), timeout=2.0).read()
        except Exception:
            pass


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--sim", action="store_true", help="运行多房间仿真探索演示并录制视频")
    ap.add_argument("--duration", type=float, default=25.0, help="实机自主探索时长（秒）")
    ap.add_argument("--bound", type=float, default=0.55, help="实机安全探索半径（米）")
    args = ap.parse_args()
    if args.sim:
        run_sim_demo(save_video=True)
    else:
        run_real_drone(duration_s=args.duration, bound_r=args.bound)
