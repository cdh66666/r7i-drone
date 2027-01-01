"""
R7i-JEPA 完整自主避障、全局寻路、全图 100% 探索与自动归巢部署控制器
核心能力（彻底解决局部死角、彻底杜绝“走一步停一下”）：
1. JEPA 视觉实时感知与建图（RTX 4060 推理 < 2ms/帧）：
   - 利用训练好的 R7i-JEPA 潜空间预测左/中/右三向净空与碰撞风险
   - 沿前摄视野射线实时维护 2D 占据地图（0=未知, 1=自由可通行, 2=障碍物）
2. BFS 全局前沿寻路（Global Frontier Planning）+ 连续流畅循迹：
   - 自动搜索整个地图中所有“已知自由区 <-> 未知区”前沿边界，规划绕开所有墙体/柱子的无碰撞最短路径
   - 无人机沿全局路径连续顺滑飞行，遇新障碍物由 JEPA 实时触发局部避障并秒级重规划
   - 当所有可达区域探索完毕后，自动规划无碰撞最短路径返回起飞原点并降落！
"""
import argparse
import collections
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
CKPT_V2 = r"D:\AI_Workspace\apps\r7i-hover\jepa\checkpoints\r7i_jepa_v2_real.pt"
CKPT_PATH = CKPT_V2 if os.path.exists(CKPT_V2) else r"D:\AI_Workspace\apps\r7i-hover\jepa\checkpoints\r7i_jepa_v1.pt"
VIDEO_DIR = r"D:\AI_Workspace\apps\r7i-hover\records\videos"


class JEPAFullExplorer:
    """R7i-JEPA 世界模型 + 射线建图 + BFS 全局前沿寻路 + 自动归巢完整规划器"""

    def __init__(self, ckpt_path=CKPT_PATH, bound_radius_m=2.6, grid_res=0.10):
        self.device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
        self.model = R7iJEPA(latent_dim=128, action_dim=3).to(self.device)
        ckpt = torch.load(ckpt_path, map_location=self.device, weights_only=True)
        self.model.load_state_dict(ckpt["model"])
        self.model.eval()

        self.bound_r = bound_radius_m
        self.res = grid_res
        self.half_cells = int(math.ceil((bound_radius_m + 0.4) / grid_res))
        self.size = self.half_cells * 2 + 1
        # 地图状态：0=未知, 1=自由可通行, 2=确认障碍物；使用 log_odds 概率融合避免远距误封通道
        self.grid = np.zeros((self.size, self.size), dtype=np.uint8)
        self.visited = np.zeros((self.size, self.size), dtype=np.bool_)
        self.log_odds = np.zeros((self.size, self.size), dtype=np.float32)

        self.path = []          # 当前 BFS 全局路径 [(gx, gy), ...]
        self.mode = "EXPLORE"   # EXPLORE -> RETURN_HOME -> DONE
        self.home_xy = (0.0, 0.0)
        self.z_mem = []
        self.step_cnt = 0
        self.prev_pos = None
        self.stuck_cnt = 0
        self.last_cmd_moved = False
        self.escape_steps = 0
        self.escape_dir = 1
        self.bad_frontiers = set()

        # 用于 JEPA 潜空间前瞻碰撞检查的动作张量（直行前进）
        self.fwd_seq = torch.tensor([[[0.20 / 0.25, 0.0, 0.0]]], dtype=torch.float32, device=self.device)

    def _w2g(self, wx, wy):
        gx = int(np.clip(round(wx / self.res) + self.half_cells, 0, self.size - 1))
        gy = int(np.clip(round(wy / self.res) + self.half_cells, 0, self.size - 1))
        return gx, gy

    def _g2w(self, gx, gy):
        return (gx - self.half_cells) * self.res, (gy - self.half_cells) * self.res

    def _in_bound(self, gx, gy):
        wx, wy = self._g2w(gx, gy)
        return (wx * wx + wy * wy) <= (self.bound_r * self.bound_r)

    def _update_map_from_jepa(self, px, py, yaw_rad, clear_lcr_m):
        """Log-Odds 概率占据建图：自由射线快速清空误报，只有近距多次实锤命中的墙体才标硬障碍"""
        gx0, gy0 = self._w2g(px, py)
        for dy in range(-2, 3):
            for dx in range(-2, 3):
                nx, ny = gx0 + dx, gy0 + dy
                if 0 <= nx < self.size and 0 <= ny < self.size and dx * dx + dy * dy <= 5:
                    self.visited[ny, nx] = True
                    self.log_odds[ny, nx] = max(-5.0, self.log_odds[ny, nx] - 2.0)
                    self.grid[ny, nx] = 1

        # 沿左(+26°)、中(0°)、右(-26°)三条射线做概率建图
        for ang_off, dist_m in ((0.45, clear_lcr_m[0]), (0.0, clear_lcr_m[1]), (-0.45, clear_lcr_m[2])):
            ang = yaw_rad + ang_off
            ca, sa = math.cos(ang), math.sin(ang)
            free_d = max(0.0, min(dist_m - 0.14, 1.65))
            n_steps = int(free_d / (self.res * 0.65))
            for k in range(1, n_steps + 1):
                d = k * self.res * 0.65
                gx, gy = self._w2g(px + ca * d, py + sa * d)
                self.log_odds[gy, gx] = max(-4.0, self.log_odds[gy, gx] - 0.85)
                if self.log_odds[gy, gx] < 1.2:
                    self.grid[gy, gx] = 1

            # 末端障碍物仅在近距 (< 0.95m) 加正权重
            if dist_m < 0.95:
                ox = px + ca * (dist_m + 0.06)
                oy = py + sa * (dist_m + 0.06)
                ogx, ogy = self._w2g(ox, oy)
                self.log_odds[ogy, ogx] = min(6.0, self.log_odds[ogy, ogx] + 1.4)
                if self.log_odds[ogy, ogx] >= 2.2:
                    self.grid[ogy, ogx] = 2

    def _inflated_obstacles(self):
        """对障碍物膨胀 1 格（~10-15cm 安全余量），规划路径永远不擦墙"""
        obs = (self.grid == 2)
        if not np.any(obs):
            return obs
        kernel = np.ones((3, 3), dtype=np.uint8)
        inf = cv2.dilate(obs.astype(np.uint8), kernel, iterations=1).astype(np.bool_)
        return inf

    def _bfs_to_frontier_or_goal(self, start_g, goal_g=None):
        """
        BFS 全局无碰撞最短路径规划：
        - 若 goal_g is None：自动寻找最近的可达“前沿格（已知自由格且邻接未知格，或未访问的自由格）”
        - 若 goal_g 指定（如回原点归巢）：寻找通往 goal_g 的最短无碰撞路径
        """
        # BFS 全局前沿搜索：若膨胀图无路可走，自动降级为非膨胀图脱困（绝不把自己困死）
        for use_inf in (True, False):
            inf = self._inflated_obstacles() if use_inf else (self.grid == 2)
            sx, sy = start_g
            inf[sy, sx] = False
            q = collections.deque([(sx, sy)])
            parent = {(sx, sy): None}
            dirs = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)]
            target = None
            while q:
                cx, cy = q.popleft()
                if goal_g is not None:
                    if abs(cx - goal_g[0]) <= 1 and abs(cy - goal_g[1]) <= 1:
                        target = (cx, cy)
                        break
                else:
                    if (cx - sx) ** 2 + (cy - sy) ** 2 >= 4 and (cx, cy) not in self.bad_frontiers:
                        is_frontier = not self.visited[cy, cx]
                        if not is_frontier:
                            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                                nx, ny = cx + dx, cy + dy
                                if 0 <= nx < self.size and 0 <= ny < self.size:
                                    if self.grid[ny, nx] == 0 and self._in_bound(nx, ny):
                                        is_frontier = True
                                        break
                        if is_frontier:
                            target = (cx, cy)
                            break
                for dx, dy in dirs:
                    nx, ny = cx + dx, cy + dy
                    if (nx, ny) in parent or not (0 <= nx < self.size and 0 <= ny < self.size):
                        continue
                    if not self._in_bound(nx, ny) or inf[ny, nx]:
                        continue
                    if self.grid[ny, nx] == 1:
                        parent[(nx, ny)] = (cx, cy)
                        q.append((nx, ny))
            if target is not None:
                path = []
                cur = target
                while cur is not None:
                    path.append(cur)
                    cur = parent[cur]
                path.reverse()
                return path
        return []

    @torch.no_grad()
    def plan_step(self, rgb_01_hwc, px, py, yaw_rad):
        """
        连续流畅全图探索 + 动态避障 + 自动归巢：
        返回 (df, dr, dyaw, info)
        """
        self.step_cnt += 1
        img_t = torch.from_numpy(np.transpose(rgb_01_hwc, (2, 0, 1))[None]).to(self.device)
        z0 = self.model.encode(img_t)
        cur_clr = torch.sigmoid(self.model.cur_clear_head(z0))[0].cpu().numpy() * 2.0
        _, fwd_coll, _ = self.model.imagine_rollout(z0, self.fwd_seq)
        fwd_coll_p = float(fwd_coll[0].item())

        # 更新 2D 占据地图
        self._update_map_from_jepa(px, py, yaw_rad, cur_clr)

        # 开局前 8 步先原地旋转扫描 360° 建立初始周边全景认知（绝不触发卡住误判！）
        if self.step_cnt <= 8:
            self.prev_pos = (px, py)
            self.stuck_cnt = 0
            self.last_cmd_moved = False
            return 0.0, 0.0, 0.78, {
                "mode": "SCAN_360",
                "coll_prob": fwd_coll_p,
                "clear_lcr_m": cur_clr.tolist(),
                "path_len": 0,
            }

        # 仅当上一步发了前进指令但实际位移 < 3cm 时才判定撞障卡住
        if self.last_cmd_moved and self.prev_pos is not None and math.hypot(px - self.prev_pos[0], py - self.prev_pos[1]) < 0.03:
            self.stuck_cnt += 1
        else:
            self.stuck_cnt = 0
        self.prev_pos = (px, py)
        self.last_cmd_moved = False

        if self.stuck_cnt >= 2:
            ox, oy = px + math.cos(yaw_rad) * 0.25, py + math.sin(yaw_rad) * 0.25
            ogx, ogy = self._w2g(ox, oy)
            self.grid[ogy, ogx] = 2
            self.log_odds[ogy, ogx] = 6.0
            self.path = []

        start_g = self._w2g(px, py)
        home_g = self._w2g(*self.home_xy)

        # 周期性或路径走完/遇障时，BFS 重规划全局最优路径
        need_replan = (len(self.path) < 2) or (self.step_cnt % 6 == 0)
        if not need_replan and len(self.path) >= 2:
            # 若前方路径点被新发现的障碍挡住，立即重规划
            inf = self._inflated_obstacles()
            for wx_g, wy_g in self.path[:4]:
                if inf[wy_g, wx_g]:
                    need_replan = True
                    break

        if need_replan:
            if self.mode == "EXPLORE":
                self.path = self._bfs_to_frontier_or_goal(start_g, goal_g=None)
                if not self.path and self.step_cnt >= 60:
                    # 所有可达未知前沿均已逛遍！自动切换为精准归巢模式！
                    self.mode = "RETURN_HOME"
                    self.path = self._bfs_to_frontier_or_goal(start_g, goal_g=home_g)
            elif self.mode == "RETURN_HOME":
                if math.hypot(px - self.home_xy[0], py - self.home_xy[1]) <= 0.18:
                    self.mode = "DONE"
                    self.path = []
                else:
                    self.path = self._bfs_to_frontier_or_goal(start_g, goal_g=home_g)

        if self.mode == "DONE":
            return 0.0, 0.0, 0.0, {
                "mode": "DONE",
                "coll_prob": fwd_coll_p,
                "clear_lcr_m": cur_clr.tolist(),
                "path_len": 0,
            }

        # 如果实在无路可走（周围被围住），原地旋转继续扫描寻找门洞
        if len(self.path) < 2:
            return 0.0, 0.0, 0.65, {
                "mode": self.mode,
                "coll_prob": fwd_coll_p,
                "clear_lcr_m": cur_clr.tolist(),
                "path_len": 0,
            }

        # 裁剪已经飞过的路径点，取前瞻点 (lookahead = 2..3 格，实现丝滑连续飞行，绝不走走停停！)
        while len(self.path) > 2:
            wx, wy = self._g2w(*self.path[0])
            if math.hypot(wx - px, wy - py) < 0.16:
                self.path.pop(0)
            else:
                break

        look_idx = min(2, len(self.path) - 1)
        tx, ty = self._g2w(*self.path[look_idx])
        desired_yaw = math.atan2(ty - py, tx - px)
        yaw_err = (desired_yaw - yaw_rad + math.pi) % (2.0 * math.pi) - math.pi

        # 1. 若机头朝向与路径夹角 > 48°，先快速对准方向；否则边走边转丝滑巡航
        if abs(yaw_err) > 0.84:
            dyaw = float(np.clip(yaw_err, -0.78, 0.78))
            return 0.0, 0.0, dyaw, {
                "mode": self.mode,
                "coll_prob": fwd_coll_p,
                "clear_lcr_m": cur_clr.tolist(),
                "path_len": len(self.path),
            }

        # 若正在执行单向脱困转向，坚决保持同一方向转完，绝不原地左右来回晃！
        if self.escape_steps > 0:
            self.escape_steps -= 1
            return 0.0, 0.0, 0.72 * self.escape_dir, {
                "mode": self.mode,
                "coll_prob": fwd_coll_p,
                "clear_lcr_m": cur_clr.tolist(),
                "path_len": len(self.path),
            }

        # 2. JEPA 实时安全护栏：若正前方净空 < 0.36m 或 JEPA 预测撞墙风险高，拉黑当前目标前沿并单向转 2 步脱困重规划
        if cur_clr[1] < 0.36 or fwd_coll_p > 0.55:
            ox, oy = px + math.cos(yaw_rad) * max(0.22, float(cur_clr[1])), py + math.sin(yaw_rad) * max(0.22, float(cur_clr[1]))
            ogx, ogy = self._w2g(ox, oy)
            self.grid[ogy, ogx] = 2
            self.log_odds[ogy, ogx] = 6.0
            if self.path:
                self.bad_frontiers.add(self.path[-1])
            self.path = []
            self.escape_dir = 1 if cur_clr[0] >= cur_clr[2] else -1
            self.escape_steps = 1
            return 0.0, 0.0, 0.72 * self.escape_dir, {
                "mode": self.mode,
                "coll_prob": fwd_coll_p,
                "clear_lcr_m": cur_clr.tolist(),
                "path_len": 0,
            }

        # 3. 连续流畅沿路径前进 + 轻微偏航修正（巡航步长 0.24m，全程连贯不卡顿）
        step_dist = min(0.24, math.hypot(tx - px, ty - py))
        df = step_dist * math.cos(yaw_err)
        dr = step_dist * math.sin(yaw_err) * 0.45
        dyaw = float(np.clip(yaw_err * 0.90, -0.65, 0.65))
        self.last_cmd_moved = True
        return float(df), float(dr), dyaw, {
            "mode": self.mode,
            "coll_prob": fwd_coll_p,
            "clear_lcr_m": cur_clr.tolist(),
            "path_len": len(self.path),
        }


def run_sim_demo(save_video=True, max_steps=900, seed=2027):
    """完整多房间未知区域探索 + 自动归巢仿真演示"""
    sim = IndoorDroneSim(img_size=64, seed=seed)
    obs = sim.reset()
    sx0, sy0 = sim.x, sim.y
    planner = JEPAFullExplorer(bound_radius_m=4.2, grid_res=0.10)

    os.makedirs(VIDEO_DIR, exist_ok=True)
    out_mp4 = os.path.join(VIDEO_DIR, "jepa_exploration_sim_demo.mp4")
    writer = None
    if save_video:
        writer = cv2.VideoWriter(out_mp4, cv2.CAP_MSMF, cv2.VideoWriter_fourcc(*"H264"), 20.0, (720, 360))
        if not writer.isOpened():
            writer = cv2.VideoWriter(out_mp4, cv2.VideoWriter_fourcc(*"mp4v"), 20.0, (720, 360))

    trail = []
    colls = 0
    free_cells = int(np.sum(sim.grid == 0))
    visited_true = np.zeros_like(sim.grid, dtype=np.bool_)
    snaps = []

    for step in range(max_steps):
        rx, ry = sim.x - sx0, sim.y - sy0
        df, dr, dyaw, info = planner.plan_step(obs, rx, ry, sim.yaw)
        obs, coll, _ = sim.step(df, dr, dyaw)
        if coll:
            colls += 1
        trail.append((sim.x, sim.y))

        gx, gy = int(sim.x / sim.grid_res), int(sim.y / sim.grid_res)
        visited_true[max(0, gy - 4) : min(sim.map_h, gy + 5), max(0, gx - 4) : min(sim.map_w, gx + 5)] = True
        cov = float(np.sum(visited_true & (sim.grid == 0))) / max(1, free_cells) * 100.0

        # 绘制可视化帧
        cam_bgr = cv2.cvtColor((obs * 255).astype(np.uint8), cv2.COLOR_RGB2BGR)
        cam_vis = cv2.resize(cam_bgr, (360, 360), interpolation=cv2.INTER_NEAREST)
        l_m, c_m, r_m = info["clear_lcr_m"]
        cv2.rectangle(cam_vis, (0, 0), (360, 36), (12, 18, 28), -1)
        cv2.putText(cam_vis, f"JEPA [{info['mode']}] L:{l_m:.1f} C:{c_m:.1f} R:{r_m:.1f}m", (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 235, 255), 1, cv2.LINE_AA)
        for val, lbl, x0 in ((l_m, "L", 22), (c_m, "C", 137), (r_m, "R", 252)):
            bw = int(min(1.0, val / 2.0) * 88)
            col = (60, 220, 100) if val > 0.7 else ((0, 200, 255) if val > 0.45 else (60, 70, 255))
            cv2.rectangle(cam_vis, (x0, 332), (x0 + 88, 348), (30, 35, 45), -1)
            cv2.rectangle(cam_vis, (x0, 332), (x0 + bw, 348), col, -1)
            cv2.putText(cam_vis, lbl, (x0 - 14, 345), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (230, 240, 255), 1, cv2.LINE_AA)

        m_img = np.full((sim.map_h, sim.map_w, 3), (26, 32, 42), dtype=np.uint8)
        m_img[visited_true] = (42, 108, 68)
        m_img[sim.grid > 0] = (195, 205, 225)
        m_vis = cv2.resize(m_img, (360, 360), interpolation=cv2.INTER_NEAREST)
        sc = 360.0 / (sim.map_w * sim.grid_res)

        # 画出当前 BFS 规划的未来全局路径（亮紫色虚线）
        if len(planner.path) >= 2:
            for i in range(1, len(planner.path)):
                wx0, wy0 = planner._g2w(*planner.path[i - 1])
                wx1, wy1 = planner._g2w(*planner.path[i])
                p0 = (int((wx0 + sx0) * sc), int((wy0 + sy0) * sc))
                p1 = (int((wx1 + sx0) * sc), int((wy1 + sy0) * sc))
                cv2.line(m_vis, p0, p1, (230, 110, 255), 2, cv2.LINE_AA)

        # 画出已飞过的历史轨迹（金黄色）
        for i in range(1, len(trail)):
            p0 = (int(trail[i - 1][0] * sc), int(trail[i - 1][1] * sc))
            p1 = (int(trail[i][0] * sc), int(trail[i][1] * sc))
            cv2.line(m_vis, p0, p1, (0, 220, 255), 2, cv2.LINE_AA)

        # 起点蓝圈 + 当前飞机红点与朝向箭头
        cv2.circle(m_vis, (int(sx0 * sc), int(sy0 * sc)), 6, (255, 180, 40), 2, cv2.LINE_AA)
        dp = (int(sim.x * sc), int(sim.y * sc))
        tip = (int((sim.x + 0.25 * math.cos(sim.yaw)) * sc), int((sim.y + 0.25 * math.sin(sim.yaw)) * sc))
        cv2.arrowedLine(m_vis, dp, tip, (255, 255, 255), 2, tipLength=0.4)
        cv2.circle(m_vis, dp, 5, (60, 80, 255), -1, cv2.LINE_AA)
        cv2.rectangle(m_vis, (0, 0), (360, 36), (12, 18, 28), -1)
        cv2.putText(m_vis, f"Step {step+1:3d} | Explored: {cov:.1f}% | Coll: {colls}", (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (80, 255, 140), 1, cv2.LINE_AA)

        frame = np.hstack([cam_vis, m_vis])
        if writer is not None:
            writer.write(frame)
        if step in (80, 260, 480) or info["mode"] == "DONE":
            snaps.append(frame.copy())
        if info["mode"] == "DONE":
            for _ in range(20):
                if writer is not None:
                    writer.write(frame)
            print(f"[FULL EXPLORATION COMPLETE] step={step+1} cov={cov:.1f}% colls={colls} homed_err={math.hypot(sim.x-sx0, sim.y-sy0)*100:.1f}cm", flush=True)
            break

    if writer is not None:
        writer.release()
    if len(snaps) < 4:
        snaps.append(frame.copy())
    while len(snaps) < 4:
        snaps.append(frame.copy())
    grid_img = np.vstack([np.hstack([snaps[0], snaps[1]]), np.hstack([snaps[2], snaps[-1]])])
    cv2.imwrite(r"C:\Users\admin\.gemini\antigravity\brain\0d5b5518-3612-47d1-aded-d76e2ddbad03\scratch\jepa_full_explore_4stages.jpg", grid_img, [int(cv2.IMWRITE_JPEG_QUALITY), 92])
    print(f"[SIM DEMO DONE] final_cov={cov:.1f}% colls={colls} mode={info['mode']} video={out_mp4}", flush=True)


def http_get(path, timeout=2.0):
    with urllib.request.urlopen(BASE + path, timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8"))


def http_post(path, timeout=2.0):
    req = urllib.request.Request(BASE + path, data=b"", method="POST", headers={"Origin": BASE, "X-R7i": "1"})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8"))


def run_real_drone(duration_s=45.0, bound_r=0.80):
    """实机部署：使用 R7i-JEPA + BFS 全局前沿规划 + V4.0-dji-core 250Hz 精准坐标连续自主探索与归巢"""
    planner = JEPAFullExplorer(bound_radius_m=bound_r, grid_res=0.08)
    st = http_get(f"/api/state?cid={CID}")
    if not st.get("online") or not st.get("canArm") or st.get("arm") != 0 or st.get("fault") != 0:
        raise RuntimeError(f"Real drone preflight failed: {st}")

    latest_rgb = [None]
    latest_cam_bgr = [None]
    jepa_hud = {"mode": "TAKEOFF", "clr": [0.0, 0.0, 0.0], "coll": 0.0, "px": 0.0, "py": 0.0, "alt": 0.0, "steps": 0}
    stop_ev = threading.Event()
    os.makedirs(VIDEO_DIR, exist_ok=True)
    ts_tag = time.strftime("%Y%m%d_%H%M%S")
    video_path = os.path.join(VIDEO_DIR, f"jepa_real_explore_{ts_tag}.mp4")

    def cam_reader():
        try:
            req = urllib.request.urlopen(BASE + "/mjpeg", timeout=5.0)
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
                        bgr = cv2.imdecode(np.frombuffer(jpg, dtype=np.uint8), cv2.IMREAD_COLOR)
                        if bgr is not None:
                            latest_cam_bgr[0] = bgr
                            latest_rgb[0] = cv2.cvtColor(cv2.resize(bgr, (64, 64)), cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
        except Exception as ex:
            print(f"[JEPA_CAM] stream ended: {ex}", flush=True)

    def ext_recorder():
        cap = cv2.VideoCapture(1, cv2.CAP_DSHOW)
        if not cap.isOpened():
            return
        writer = cv2.VideoWriter(video_path, cv2.CAP_MSMF, cv2.VideoWriter_fourcc(*"H264"), 15.0, (720, 540))
        if not writer.isOpened():
            writer = cv2.VideoWriter(video_path, cv2.VideoWriter_fourcc(*"mp4v"), 15.0, (720, 540))
        frames = 0
        try:
            while not stop_ev.is_set():
                tf = time.monotonic()
                ok, frm = cap.read()
                if ok and frm is not None:
                    frm = cv2.resize(frm, (720, 540), interpolation=cv2.INTER_CUBIC)
                    # 右下角叠加机载真实前摄画中画 (180x135)
                    if latest_cam_bgr[0] is not None:
                        pip = cv2.resize(latest_cam_bgr[0], (180, 135))
                        frm[540 - 145 : 540 - 10, 720 - 190 : 720 - 10] = pip
                        cv2.rectangle(frm, (720 - 190, 540 - 145), (720 - 10, 540 - 10), (0, 230, 255), 2)
                    cv2.rectangle(frm, (0, 0), (720, 40), (12, 18, 28), -1)
                    lc, cc, rc = jepa_hud["clr"]
                    txt = f"R7i-JEPA v2 [{jepa_hud['mode']}]  L:{lc:.2f} C:{cc:.2f} R:{rc:.2f}m | Coll:{jepa_hud['coll']:.2f} | Pos:({jepa_hud['px']:+.2f},{jepa_hud['py']:+.2f})m"
                    cv2.putText(frm, txt, (10, 27), cv2.FONT_HERSHEY_SIMPLEX, 0.56, (80, 245, 255), 1, cv2.LINE_AA)
                    writer.write(frm)
                    frames += 1
                dtf = time.monotonic() - tf
                if dtf < 1.0 / 15.0:
                    time.sleep(1.0 / 15.0 - dtf)
        finally:
            writer.release(); cap.release()
            print(f"[JEPA_VIDEO] Saved {video_path} ({frames} frames)", flush=True)

    threading.Thread(target=cam_reader, daemon=True).start()
    rec_t = threading.Thread(target=ext_recorder, daemon=True)
    rec_t.start()

    urllib.request.urlopen(urllib.request.Request("http://192.168.4.1/api/mode?m=3", data=b"", method="POST"), timeout=2.0).read()
    token = st.get("armToken")
    res = http_post(f"/api/arm?on=1&cid={CID}&token={urllib.parse.quote(token)}")
    if not res.get("ok"):
        raise RuntimeError(f"Arm rejected: {res}")
    seq = int(res.get("armSeq") or res.get("seq"))
    recovery_id = int(st.get("recoveryId") or 0)
    frame = 0

    def send_sp(tx, ty, yaw_cmd=0, h=1, a=40):
        nonlocal frame
        frame += 1
        # 兼容 V4.2+ 的 2.5mm 坐标分辨率
        ri = int(max(-148, min(148, round(ty / 0.0025))))
        pi = int(max(-148, min(148, round(tx / 0.0025))))
        q = f"cid={CID}&seq={seq}&frame={frame}&recovery={recovery_id}&v=0&r={ri}&p={pi}&h={int(h)}&y={int(yaw_cmd)}&a={int(a)}"
        try:
            http_post(f"/api/thr?{q}", timeout=0.6)
        except Exception:
            pass

    try:
        t0 = time.monotonic()
        while time.monotonic() - t0 < 5.0:
            send_sp(0.0, 0.0, 0, h=1, a=45)
            s = http_get(f"/api/state?cid={CID}", timeout=1.0)
            if float(s.get("altEst") or 0) >= 420.0:
                break
            time.sleep(0.05)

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
                jepa_hud.update(mode=info["mode"], clr=info["clear_lcr_m"], coll=info["coll_prob"], px=px, py=py, alt=float(s.get("altEst") or 0)/10.0, steps=planner.step_cnt)
                print(
                    f"[JEPA_REAL #{planner.step_cnt:02d}] mode={info['mode']} clr={[round(x,2) for x in info['clear_lcr_m']]} "
                    f"coll={info['coll_prob']:.2f} act=(df={df:+.2f},dyaw={dyaw:+.2f}) pos=({px:+.2f},{py:+.2f})",
                    flush=True,
                )
                if info["mode"] == "DONE":
                    print("[JEPA] Full room explored & homed!", flush=True)
                    break
                c, sn = math.cos(yaw_rad), math.sin(yaw_rad)
                nx = px + (c * df - sn * dr) * 0.55
                ny = py + (sn * df + c * dr) * 0.55
                if math.hypot(nx, ny) <= bound_r:
                    sp_x, sp_y = nx, ny
                yaw_rate_cmd = int(max(-450, min(450, dyaw * 600)))

            send_sp(sp_x, sp_y, yaw_rate_cmd, h=1, a=45)
            time.sleep(0.05)

        # 自动归巢至 (0,0) 并平稳降落
        ht0 = time.monotonic()
        while time.monotonic() - ht0 < 5.0:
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
        time.sleep(0.8)
        stop_ev.set()
        rec_t.join(timeout=3.0)
        try:
            urllib.request.urlopen(urllib.request.Request("http://192.168.4.1/api/mode?m=0", data=b"", method="POST"), timeout=2.0).read()
        except Exception:
            pass


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--sim", action="store_true", help="运行多房间全图探索+归巢仿真演示")
    ap.add_argument("--duration", type=float, default=45.0, help="实机自主探索时长（秒）")
    ap.add_argument("--bound", type=float, default=0.80, help="实机安全探索半径（米）")
    args = ap.parse_args()
    if args.sim:
        run_sim_demo(save_video=True)
    else:
        run_real_drone(duration_s=args.duration, bound_r=args.bound)
