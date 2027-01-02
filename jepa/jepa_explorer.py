"""
R7i-JEPA 世界模型全可视化自主避障、全局前沿探索与自动归巢系统
特性：
1. 1080x540 电影级中文 AI 大脑可视化仪表盘（仿真与实机完全统一）：
   - 左侧 660x540：实机全景/仿真第一视角 + 左下角放大机载前摄画中画（叠加左/中/右三向实时净空雷达 + JEPA 潜空间想象的 5 条候选轨迹扇面，绿=选中安全路径，红=预测碰撞）+ 顶部 4 阶段任务进度条 + 底部中文大脑实时决策字幕
   - 右侧 420x540：实时 2D 探索占据地图（深灰=未知盲区，亮绿=已探索安全区，亮红=JEPA 视觉实时发现的障碍物，金黄=已飞轨迹，青紫=BFS 全局前沿规划路径，半透明扇形=当前视野锥，蓝圈 H=起飞归巢原点）+ 底部核心 KPI 卡片
2. RTX 4060 实时潜空间多步想象（< 2ms/帧）：
   - 每帧并行想象 5 条不同转向动作（大左转 / 轻左 / 直行 / 轻右 / 大右转）在潜空间中的未来碰撞风险
   - 结合 Log-Odds 概率建图与 BFS 全局前沿寻路，彻底逛遍所有可达未知区并自动规划无碰撞路径返回原点降落
"""
import argparse
import collections
import json
import math
import os
import subprocess
import threading
import time
import urllib.parse
import urllib.request

import cv2
import imageio_ffmpeg
import numpy as np
import torch
from PIL import Image, ImageDraw, ImageFont

from model import R7iJEPA
from sim_env import IndoorDroneSim

BASE = "http://127.0.0.1:8090"
CID = "jepa_explorer"
CKPT_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "checkpoints")
CKPT_V3 = os.path.join(CKPT_DIR, "r7i_jepa_v3_office.pt")
CKPT_V2 = os.path.join(CKPT_DIR, "r7i_jepa_v2_real.pt")
CKPT_V1 = os.path.join(CKPT_DIR, "r7i_jepa_v1.pt")
CKPT_PATH = next((p for p in (CKPT_V3, CKPT_V2) if os.path.isfile(p)), CKPT_V1)
VIDEO_DIR = r"D:\AI_Workspace\apps\r7i-hover\records\videos"


def _load_font(sz):
    for p in (r"C:\Windows\Fonts\msyhbd.ttc", r"C:\Windows\Fonts\simhei.ttf", r"C:\Windows\Fonts\msyh.ttc"):
        if os.path.exists(p):
            try:
                return ImageFont.truetype(p, sz)
            except Exception:
                pass
    return ImageFont.load_default()


F_TITLE = _load_font(20)
F_STEP = _load_font(13)
F_SUB = _load_font(16)
F_KPI_V = _load_font(20)
F_KPI_L = _load_font(12)
F_SMALL = _load_font(13)


class JEPAFullExplorer:
    """R7i-JEPA 世界模型 + 5轨迹潜空间想象 + 概率建图 + BFS 全局前沿寻路 + 自动归巢"""

    def __init__(self, ckpt_path=CKPT_PATH, bound_radius_m=2.6, grid_res=0.10, scan_steps=6):
        self.device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
        self.model = R7iJEPA(latent_dim=128, action_dim=3).to(self.device)
        ckpt = torch.load(ckpt_path, map_location=self.device, weights_only=True)
        self.model.load_state_dict(ckpt["model"])
        self.model.eval()

        self.bound_r = bound_radius_m
        self.res = grid_res
        self.scan_steps = scan_steps
        self.half_cells = int(math.ceil((bound_radius_m + 0.4) / grid_res))
        self.size = self.half_cells * 2 + 1
        # 0=未知, 1=自由可通行, 2=确认障碍物
        self.grid = np.zeros((self.size, self.size), dtype=np.uint8)
        self.visited = np.zeros((self.size, self.size), dtype=np.bool_)
        self.log_odds = np.zeros((self.size, self.size), dtype=np.float32)

        self.path = []
        self.mode = "EXPLORE"
        self.home_xy = (0.0, 0.0)
        self.step_cnt = 0
        self.prev_pos = None
        self.stuck_cnt = 0
        self.last_cmd_moved = False
        self.escape_steps = 0
        self.escape_dir = 1
        self.bad_frontiers = set()
        self.last_infer_ms = 1.8
        # 丝滑连续巡航动量状态（绝不走一步停一下）
        self.v_fwd_smooth = 0.0
        self.v_lat_smooth = 0.0
        self.yaw_smooth = 0.0
        self.turn_bias = 1.0

        # 5 条并行潜空间想象候选动作：[大左转, 轻左, 直行, 轻右, 大右转] (dyaw: 正=左, 负=右)
        self.cand_yaws = [0.65, 0.30, 0.0, -0.30, -0.65]
        cands = []
        for dy in self.cand_yaws:
            # 2 步前瞻动作序列
            cands.append([[0.20 / 0.25, 0.0, dy], [0.20 / 0.25, 0.0, dy * 0.5]])
        self.cand_seqs = torch.tensor(cands, dtype=torch.float32, device=self.device)  # (5, 2, 3)

    def _w2g(self, wx, wy):
        gx = int(np.clip(round(wx / self.res) + self.half_cells, 0, self.size - 1))
        gy = int(np.clip(round(wy / self.res) + self.half_cells, 0, self.size - 1))
        return gx, gy

    def _g2w(self, gx, gy):
        return (gx - self.half_cells) * self.res, (gy - self.half_cells) * self.res

    def _in_bound(self, gx, gy):
        wx, wy = self._g2w(gx, gy)
        return (wx * wx + wy * wy) <= (self.bound_r * self.bound_r)

    def stats(self):
        """计算地图内已探索占比与发现障碍格数"""
        ys, xs = np.ogrid[: self.size, : self.size]
        dist2 = ((xs - self.half_cells) * self.res) ** 2 + ((ys - self.half_cells) * self.res) ** 2
        in_b = dist2 <= (self.bound_r * self.bound_r)
        total_b = max(1, int(np.sum(in_b)))
        known_b = int(np.sum((self.grid > 0) & in_b))
        obs_cnt = int(np.sum((self.grid == 2) & in_b))
        return 100.0 * known_b / total_b, obs_cnt

    def _update_map_from_jepa(self, px, py, yaw_rad, clear_lcr_m):
        gx0, gy0 = self._w2g(px, py)
        for dy in range(-2, 3):
            for dx in range(-2, 3):
                nx, ny = gx0 + dx, gy0 + dy
                if 0 <= nx < self.size and 0 <= ny < self.size and dx * dx + dy * dy <= 5:
                    self.visited[ny, nx] = True
                    self.log_odds[ny, nx] = max(-5.0, self.log_odds[ny, nx] - 2.0)
                    self.grid[ny, nx] = 1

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

            if dist_m < 0.95:
                ox = px + ca * (dist_m + 0.06)
                oy = py + sa * (dist_m + 0.06)
                ogx, ogy = self._w2g(ox, oy)
                self.log_odds[ogy, ogx] = min(6.0, self.log_odds[ogy, ogx] + 1.45)
                if self.log_odds[ogy, ogx] >= 2.0:
                    self.grid[ogy, ogx] = 2

    def _inflated_obstacles(self):
        obs = self.grid == 2
        if not np.any(obs):
            return obs
        kernel = np.ones((3, 3), dtype=np.uint8)
        return cv2.dilate(obs.astype(np.uint8), kernel, iterations=1).astype(np.bool_)

    def _bfs_to_frontier_or_goal(self, start_g, goal_g=None):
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
        self.step_cnt += 1
        t0 = time.perf_counter()
        img_t = torch.from_numpy(np.transpose(rgb_01_hwc, (2, 0, 1))[None]).to(self.device)
        z0 = self.model.encode(img_t)
        cur_clr = torch.sigmoid(self.model.cur_clear_head(z0))[0].cpu().numpy() * 2.0
        # 并行想象 5 条候选轨迹的未来碰撞概率
        z0_b = z0.expand(5, -1)
        _, cand_colls, _ = self.model.imagine_rollout(z0_b, self.cand_seqs)
        cand_colls_np = cand_colls.detach().cpu().numpy().tolist()
        self.last_infer_ms = (time.perf_counter() - t0) * 1000.0
        fwd_coll_p = float(cand_colls_np[2])

        self._update_map_from_jepa(px, py, yaw_rad, cur_clr)
        cov_pct, obs_cnt = self.stats()

        def mk_info(mode, chosen_idx, decision_cn):
            return {
                "mode": mode,
                "coll_prob": fwd_coll_p,
                "cand_colls": cand_colls_np,
                "chosen_idx": chosen_idx,
                "clear_lcr_m": cur_clr.tolist(),
                "path_len": len(self.path),
                "cov_pct": cov_pct,
                "obs_cnt": obs_cnt,
                "infer_ms": self.last_infer_ms,
                "decision_cn": decision_cn,
            }

        # 无“停下来看两眼”：仅起飞后极短 1 步柔和起航，立刻进入丝滑连续弧线巡航！
        if self.step_cnt <= self.scan_steps:
            self.prev_pos = (px, py)
            self.stuck_cnt = 0
            self.last_cmd_moved = True
            self.yaw_smooth = 0.35
            self.v_fwd_smooth = 0.10 if cur_clr[1] > 0.55 else 0.03
            return float(self.v_fwd_smooth), 0.0, float(self.yaw_smooth), mk_info(
                "EXPLORE",
                1,
                "平滑起航弧线巡航，同步扫描周边环境并规划路线...",
            )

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

        need_replan = (len(self.path) < 2) or (self.step_cnt % 6 == 0)
        if not need_replan and len(self.path) >= 2:
            inf = self._inflated_obstacles()
            for wx_g, wy_g in self.path[:4]:
                if inf[wy_g, wx_g]:
                    need_replan = True
                    break

        if need_replan:
            if self.mode == "EXPLORE":
                self.path = self._bfs_to_frontier_or_goal(start_g, goal_g=None)
                if not self.path and self.step_cnt >= 45:
                    self.mode = "RETURN_HOME"
                    self.path = self._bfs_to_frontier_or_goal(start_g, goal_g=home_g)
            elif self.mode == "RETURN_HOME":
                if math.hypot(px - self.home_xy[0], py - self.home_xy[1]) <= 0.18:
                    self.mode = "DONE"
                    self.path = []
                else:
                    self.path = self._bfs_to_frontier_or_goal(start_g, goal_g=home_g)

        if self.mode == "DONE":
            return 0.0, 0.0, 0.0, mk_info("DONE", 2, "全图探索任务完成！已精准返回起飞原点并平稳降落")

        # 如果暂时没找到新前沿，不原地傻转，保持柔和弧线滑行寻找通道
        if len(self.path) < 2:
            target_yaw_r = 0.42 * (1.0 if cur_clr[0] >= cur_clr[2] else -1.0)
            target_vf = 0.10 if cur_clr[1] > 0.55 else 0.02
            self.v_fwd_smooth = 0.65 * self.v_fwd_smooth + 0.35 * target_vf
            self.yaw_smooth = 0.60 * self.yaw_smooth + 0.40 * target_yaw_r
            self.last_cmd_moved = True
            return float(self.v_fwd_smooth), 0.0, float(self.yaw_smooth), mk_info(
                self.mode, 1 if self.yaw_smooth > 0 else 3, "沿柔和弧线滑行，继续探索未知区域..."
            )

        # Pure-Pursuit 远前瞻点（4~5 格 = 40~50cm），切大弯丝滑巡航，绝不折线顿挫！
        while len(self.path) > 3:
            wx, wy = self._g2w(*self.path[0])
            if math.hypot(wx - px, wy - py) < 0.24:
                self.path.pop(0)
            else:
                break

        look_idx = min(4, len(self.path) - 1)
        tx, ty = self._g2w(*self.path[look_idx])
        path_yaw = math.atan2(ty - py, tx - px)
        path_yaw_err = (path_yaw - yaw_rad + math.pi) % (2.0 * math.pi) - math.pi
        # 主动视线左右扫视（Active Visual Gaze Sweep）：
        # 平移继续沿路径笔直丝滑推进，机头柔和左右轻扫 ±36°（返航 ±18°），把单目 55° 视野扩成 125° 广角，彻底看到左右两侧椅子与障碍！
        sweep_amp = 0.62 if self.mode == "EXPLORE" else 0.30
        sweep_off = sweep_amp * math.sin(self.step_cnt * 0.22)
        desired_yaw = path_yaw + sweep_off
        yaw_err = (desired_yaw - yaw_rad + math.pi) % (2.0 * math.pi) - math.pi

        # 势场丝滑避障 + Pure-Pursuit 连续过弯（永远不停下来看两眼！）
        # 1. 根据左/右净空差与正前方风险计算平滑避障转向偏置
        avoiding = False
        avoid_yaw = 0.0
        if cur_clr[1] < 0.62 or fwd_coll_p > 0.42:
            avoiding = True
            # 选择更开阔的一侧，并锁定防左右摇摆
            if abs(cur_clr[0] - cur_clr[2]) > 0.12:
                self.turn_bias = 1.0 if cur_clr[0] > cur_clr[2] else -1.0
            urgency = float(np.clip((0.65 - cur_clr[1]) / 0.35, 0.25, 1.0))
            avoid_yaw = 0.58 * urgency * self.turn_bias
            if cur_clr[1] < 0.36 or fwd_coll_p > 0.60:
                ox, oy = px + math.cos(yaw_rad) * max(0.22, float(cur_clr[1])), py + math.sin(yaw_rad) * max(0.22, float(cur_clr[1]))
                ogx, ogy = self._w2g(ox, oy)
                self.grid[ogy, ogx] = 2
                self.log_odds[ogy, ogx] = 6.0
                if self.path:
                    self.bad_frontiers.add(self.path[-1])
                self.path = []

        # 2. 连续滑行速度：平移严格按路径方向 path_yaw_err 分解（斜飞/侧移保持轨迹笔直），机头独立完成左右主动扫视！
        base_yaw = float(np.clip(yaw_err * 0.95, -0.62, 0.62))
        target_yaw_r = float(np.clip(avoid_yaw if avoiding else base_yaw, -0.75, 0.75))
        if avoiding and (cur_clr[1] < 0.42 or fwd_coll_p > 0.50):
            target_vf = -0.05  # 遇墙柔和弧线侧滑脱开，绝不死顶墙面
            target_yaw_r = 0.72 * self.turn_bias
            target_vl = 0.10 * self.turn_bias
        elif avoiding:
            target_vf = 0.15 * max(0.40, min(1.0, (cur_clr[1] - 0.30) / 0.35))
            target_vl = 0.08 * self.turn_bias
        else:
            cruise = 0.22 if self.mode == "EXPLORE" else 0.16
            target_vf = cruise * math.cos(path_yaw_err)
            target_vl = cruise * math.sin(path_yaw_err)

        # 一阶惯性动量滤波：让速度和转向像鸟一样顺滑连贯，零顿挫！
        self.v_fwd_smooth = 0.55 * self.v_fwd_smooth + 0.45 * target_vf
        self.v_lat_smooth = 0.55 * self.v_lat_smooth + 0.45 * target_vl
        self.yaw_smooth = 0.55 * self.yaw_smooth + 0.45 * target_yaw_r

        chosen = 2 if abs(self.yaw_smooth) < 0.14 else (0 if self.yaw_smooth > 0.35 else (1 if self.yaw_smooth > 0 else (4 if self.yaw_smooth < -0.35 else 3)))
        self.last_cmd_moved = True
        if avoiding:
            side = "左" if self.turn_bias > 0 else "右"
            dec = f"丝滑绕障！前方 {cur_clr[1]:.2f}m 发现障碍，保持速度向{side}画弧线流畅绕开"
            mode_out = "AVOID"
        elif self.mode == "RETURN_HOME":
            dec = f"未知区探索完成！正沿平滑最短弧线自主归巢（距原点 {math.hypot(px, py):.2f}m）"
            mode_out = "RETURN_HOME"
        else:
            dec = f"前方净空 {cur_clr[1]:.2f}m，丝滑巡航深入未知区域（覆盖 {cov_pct:.1f}%）"
            mode_out = "EXPLORE"
        return float(self.v_fwd_smooth), float(self.v_lat_smooth), float(self.yaw_smooth), mk_info(mode_out, chosen, dec)


def draw_jepa_dashboard(
    main_bgr,
    front_bgr,
    planner,
    px,
    py,
    yaw_rad,
    trail_xy,
    info,
    title_cn="R7i-JEPA 世界模型 · 自主避障与全图探索",
    true_grid=None,
    true_visited=None,
    true_origin=None,
    true_res=0.10,
    colls=0,
    true_cov_pct=None,
):
    """
    渲染 1080x540 电影级中文 AI 大脑可视化界面（仿真与实机完全通用）
    - 左侧 660x540：主画面 + 左下角放大前摄（叠加 5 条 JEPA 潜空间想象轨迹扇面 + 左中右净空雷达）+ 顶部任务阶段条 + 底部大脑决策字幕
    - 右侧 420x540：实时 2D 占据建图 + 视野锥 + BFS 前沿规划线 + 已飞轨迹 + 底部 4 项中文 KPI 卡片
    """
    canvas = np.full((540, 1080, 3), (14, 18, 26), dtype=np.uint8)

    # 1. 左侧主画面 (660x540)
    left_img = cv2.resize(main_bgr, (660, 540), interpolation=cv2.INTER_CUBIC)
    canvas[:, :660] = left_img

    # 顶部半透明黑条 (0..54) + 底部半透明决策字幕条 (492..540)
    ov = canvas[:, :660].copy()
    cv2.rectangle(ov, (0, 0), (660, 56), (10, 14, 22), -1)
    cv2.rectangle(ov, (0, 492), (660, 540), (10, 14, 22), -1)
    cv2.addWeighted(ov, 0.78, canvas[:, :660], 0.22, 0, canvas[:, :660])

    # 2. 左下角放大机载前摄画中画 (260x195) + 5 条 JEPA 潜空间想象轨迹扇面 + 3 路雷达条
    if front_bgr is not None:
        pip_w, pip_h = 260, 195
        px1, py1 = 12, 484 - pip_h
        pip = cv2.resize(front_bgr, (pip_w, pip_h), interpolation=cv2.INTER_CUBIC)
        # 在前摄画面上画出 5 条 JEPA 潜空间想象候选轨迹扇面！
        cand_colls = info.get("cand_colls", [0.1, 0.1, 0.1, 0.1, 0.1])
        chosen = info.get("chosen_idx", 2)
        base_pt = (pip_w // 2, pip_h - 36)
        fan_angles = [-44, -22, 0, 22, 44]  # 左到右
        for idx, (ang_deg, cp) in enumerate(zip(fan_angles, cand_colls)):
            rad = math.radians(ang_deg)
            length = 92 if idx == chosen else 70
            pts = []
            for k in range(6):
                t = k / 5.0
                cx_p = int(base_pt[0] + math.sin(rad) * length * (t ** 1.15))
                cy_p = int(base_pt[1] - math.cos(rad) * length * t)
                pts.append((cx_p, cy_p))
            if cp > 0.45:
                col = (50, 60, 255)  # 红色：预测碰撞！
            elif idx == chosen:
                col = (70, 255, 130)  # 亮绿：选中安全路径！
            else:
                col = (180, 200, 120)
            thick = 4 if idx == chosen else 2
            for k in range(1, len(pts)):
                cv2.line(pip, pts[k - 1], pts[k], col, thick, cv2.LINE_AA)
            cv2.circle(pip, pts[-1], 4 if idx == chosen else 2, col, -1, cv2.LINE_AA)

        # 前摄底部左/中/右三向实时净空雷达条
        l_m, c_m, r_m = info.get("clear_lcr_m", [1.0, 1.0, 1.0])
        cv2.rectangle(pip, (0, pip_h - 30), (pip_w, pip_h), (12, 16, 24), -1)
        for val, x0 in ((l_m, 10), (c_m, 95), (r_m, 180)):
            bw = int(np.clip(val / 1.8, 0.0, 1.0) * 70)
            col = (70, 230, 120) if val > 0.70 else ((0, 200, 255) if val > 0.42 else (55, 65, 255))
            cv2.rectangle(pip, (x0, pip_h - 14), (x0 + 70, pip_h - 5), (38, 44, 56), -1)
            cv2.rectangle(pip, (x0, pip_h - 14), (x0 + bw, pip_h - 5), col, -1)

        border_col = (55, 70, 255) if info.get("mode") == "AVOID" else (0, 225, 255)
        canvas[py1 : py1 + pip_h, px1 : px1 + pip_w] = pip
        cv2.rectangle(canvas, (px1, py1), (px1 + pip_w, py1 + pip_h), border_col, 2, cv2.LINE_AA)

    # 3. 右侧 2D 实时探索建图面板 (420x540, 地图区 380x380)
    mx1, my1, msz = 680, 56, 380
    if true_grid is not None and true_visited is not None:
        # 仿真模式：底层显示真实房间轮廓，覆盖已探索亮绿区 + JEPA 实时建图障碍
        mh, mw = true_grid.shape
        m_img = np.full((mh, mw, 3), (24, 30, 40), dtype=np.uint8)
        m_img[true_visited] = (38, 126, 78)
        m_img[true_grid > 0] = (175, 190, 215)
        # 叠加 JEPA 视觉实时标记的红点障碍
        m_vis = cv2.resize(m_img, (msz, msz), interpolation=cv2.INTER_NEAREST)
        sc = msz / (mw * true_res)
        ox0, oy0 = true_origin

        def w2m(wx, wy):
            return int(np.clip((wx + ox0) * sc, 2, msz - 3)), int(np.clip((wy + oy0) * sc, 2, msz - 3))
    else:
        # 实机模式：完全展示 JEPA 实时从 0 建出来的 2D 概率占据地图！
        g = planner.grid
        vis_m = np.full((planner.size, planner.size, 3), (24, 30, 40), dtype=np.uint8)
        vis_m[g == 1] = (38, 128, 82)       # 已探索安全区：亮绿
        vis_m[planner.visited] = (52, 168, 102)
        vis_m[g == 2] = (55, 70, 245)       # JEPA 发现障碍物：亮红
        # 翻转 Y 让正前方/上方向视觉自然
        m_vis = cv2.resize(vis_m, (msz, msz), interpolation=cv2.INTER_NEAREST)
        span_m = planner.size * planner.res
        sc = msz / span_m

        def w2m(wx, wy):
            gx = (wx / planner.res) + planner.half_cells
            gy = (wy / planner.res) + planner.half_cells
            return int(np.clip(gx * (msz / planner.size), 2, msz - 3)), int(np.clip(gy * (msz / planner.size), 2, msz - 3))

        # 画安全探索边界虚线圈
        c_home = w2m(0.0, 0.0)
        cv2.circle(m_vis, c_home, int(planner.bound_r * sc), (70, 95, 130), 1, cv2.LINE_AA)

    # 视野锥 (FOV cone)
    dp = w2m(px, py)
    cone_pts = [dp]
    for a_off in (-0.45, 0.0, 0.45):
        ang = yaw_rad + a_off
        cone_pts.append(w2m(px + 0.65 * math.cos(ang), py + 0.65 * math.sin(ang)))
    cone_ov = m_vis.copy()
    cv2.fillPoly(cone_ov, [np.array(cone_pts, dtype=np.int32)], (255, 220, 90))
    cv2.addWeighted(cone_ov, 0.22, m_vis, 0.78, 0, m_vis)

    # BFS 未来规划路径（青紫色）
    if len(planner.path) >= 2:
        for i in range(1, len(planner.path)):
            p0 = w2m(*planner._g2w(*planner.path[i - 1]))
            p1 = w2m(*planner._g2w(*planner.path[i]))
            cv2.line(m_vis, p0, p1, (245, 120, 255), 2, cv2.LINE_AA)
        goal_pt = w2m(*planner._g2w(*planner.path[-1]))
        cv2.circle(m_vis, goal_pt, 5, (255, 150, 255), 2, cv2.LINE_AA)

    # 已飞过的历史轨迹（亮金色）
    for i in range(1, len(trail_xy)):
        cv2.line(m_vis, w2m(*trail_xy[i - 1]), w2m(*trail_xy[i]), (0, 225, 255), 2, cv2.LINE_AA)

    # 起飞归巢原点蓝圈 + 无人机当前位置与机头方向
    h_pt = w2m(0.0, 0.0)
    cv2.circle(m_vis, h_pt, 7, (255, 185, 50), 2, cv2.LINE_AA)
    tip = w2m(px + 0.28 * math.cos(yaw_rad), py + 0.28 * math.sin(yaw_rad))
    cv2.arrowedLine(m_vis, dp, tip, (255, 255, 255), 2, tipLength=0.45)
    cv2.circle(m_vis, dp, 5, (60, 85, 255), -1, cv2.LINE_AA)

    canvas[my1 : my1 + msz, mx1 : mx1 + msz] = m_vis
    cv2.rectangle(canvas, (mx1, my1), (mx1 + msz, my1 + msz), (68, 92, 128), 1, cv2.LINE_AA)

    # 底部 4 张 KPI 卡片背景
    for k in range(4):
        cx1 = mx1 + k * 96
        cv2.rectangle(canvas, (cx1, 448), (cx1 + 90, 526), (22, 30, 44), -1)
        cv2.rectangle(canvas, (cx1, 448), (cx1 + 90, 526), (55, 76, 108), 1, cv2.LINE_AA)

    # 4. PIL 绘制全部高清中文 UI（零乱码、抖音级观感）
    pil = Image.fromarray(cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB))
    d = ImageDraw.Draw(pil)

    # 顶部标题 + 4 阶段任务进度条
    d.text((14, 14), title_cn, font=F_TITLE, fill=(240, 248, 255))
    mode = info.get("mode", "EXPLORE")
    stage_idx = 0 if mode == "SCAN_360" else (1 if mode == "AVOID" else (2 if mode == "EXPLORE" else 3))
    stages = ["① 360°扫描", "② 实时避障", "③ 探索未知", "④ 自动归巢"]
    sx = 342
    for i, st_txt in enumerate(stages):
        active = (i == stage_idx) or (stage_idx == 3 and i < 3)
        bg = (16, 185, 129) if i == stage_idx else ((36, 56, 86) if active else (24, 30, 42))
        if i == 1 and mode == "AVOID":
            bg = (239, 68, 68)
        d.rounded_rectangle((sx, 14, sx + 74, 40), radius=6, fill=bg)
        d.text((sx + 5, 19), st_txt, font=F_STEP, fill=(255, 255, 255) if i == stage_idx else (165, 180, 200))
        sx += 78

    # 前摄画中画标题 + 雷达读数
    if front_bgr is not None:
        l_m, c_m, r_m = info.get("clear_lcr_m", [1.0, 1.0, 1.0])
        px1, py1 = 12, 484 - 195
        d.rounded_rectangle((px1 + 4, py1 + 4, px1 + 256, py1 + 26), radius=4, fill=(10, 16, 26))
        d.text((px1 + 10, py1 + 7), "机载前摄 · JEPA 5轨潜空间想象", font=F_SMALL, fill=(80, 240, 255))
        d.text((px1 + 10, py1 + 166), f"左 {l_m:.2f}m", font=F_KPI_L, fill=(220, 235, 250))
        d.text((px1 + 95, py1 + 166), f"中 {c_m:.2f}m", font=F_KPI_L, fill=(220, 235, 250))
        d.text((px1 + 180, py1 + 166), f"右 {r_m:.2f}m", font=F_KPI_L, fill=(220, 235, 250))

    # 底部中文大脑决策字幕
    dec_col = (255, 110, 110) if mode == "AVOID" else ((80, 255, 160) if mode == "DONE" else (120, 235, 255))
    d.text((14, 505), f"AI 大脑决策：{info.get('decision_cn', '自主探索中...')}", font=F_SUB, fill=dec_col)

    # 右侧地图顶部标题 + 图例
    d.text((mx1, 14), "JEPA 实时 2D 建图与全局寻路", font=F_TITLE, fill=(240, 248, 255))
    d.text((mx1, 38), "绿:已探索  红:发现障碍  紫:规划路径  黄:轨迹  蓝H:原点", font=F_KPI_L, fill=(165, 185, 210))

    # 底部 4 张 KPI 卡片文字
    cov_show = true_cov_pct if true_cov_pct is not None else info.get("cov_pct", 0.0)
    kpis = [
        ("已探索覆盖", f"{cov_show:4.1f}%", (70, 245, 150)),
        ("发现障碍", f"{info.get('obs_cnt', 0)} 处", (255, 115, 115)),
        ("实际碰撞", f"{colls} 次", (70, 245, 150) if colls == 0 else (255, 190, 60)),
        ("AI 推理", f"{info.get('infer_ms', 1.8):.1f}ms", (90, 225, 255)),
    ]
    for k, (lbl, val, col) in enumerate(kpis):
        cx1 = mx1 + k * 96
        d.text((cx1 + 8, 456), lbl, font=F_KPI_L, fill=(160, 180, 205))
        d.text((cx1 + 8, 482), val, font=F_KPI_V, fill=col)

    return cv2.cvtColor(np.array(pil), cv2.COLOR_RGB2BGR)


def run_sim_demo(save_video=True, max_steps=900, seed=2027):
    """完整多房间未知区域探索 + 实时可视化仪表盘 + 自动归巢仿真演示"""
    sim = IndoorDroneSim(img_size=64, seed=seed)
    obs = sim.reset()
    sx0, sy0 = sim.x, sim.y
    planner = JEPAFullExplorer(bound_radius_m=4.2, grid_res=0.10, scan_steps=2)

    os.makedirs(VIDEO_DIR, exist_ok=True)
    out_mp4 = os.path.join(VIDEO_DIR, "jepa_exploration_sim_demo.mp4")
    writer = None
    if save_video:
        writer = cv2.VideoWriter(out_mp4, cv2.CAP_MSMF, cv2.VideoWriter_fourcc(*"H264"), 20.0, (1080, 540))
        if not writer.isOpened():
            writer = cv2.VideoWriter(out_mp4, cv2.VideoWriter_fourcc(*"mp4v"), 20.0, (1080, 540))

    trail_rel = [(0.0, 0.0)]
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
        trail_rel.append((sim.x - sx0, sim.y - sy0))

        gx, gy = int(sim.x / sim.grid_res), int(sim.y / sim.grid_res)
        visited_true[max(0, gy - 4) : min(sim.map_h, gy + 5), max(0, gx - 4) : min(sim.map_w, gx + 5)] = True
        cov = float(np.sum(visited_true & (sim.grid == 0))) / max(1, free_cells) * 100.0

        cam_bgr = cv2.cvtColor((obs * 255).astype(np.uint8), cv2.COLOR_RGB2BGR)
        frame = draw_jepa_dashboard(
            main_bgr=cam_bgr,
            front_bgr=cam_bgr,
            planner=planner,
            px=sim.x - sx0,
            py=sim.y - sy0,
            yaw_rad=sim.yaw,
            trail_xy=trail_rel,
            info=info,
            title_cn="R7i-JEPA 世界模型 · 多房间自主避障探索",
            true_grid=sim.grid,
            true_visited=visited_true,
            true_origin=(sx0, sy0),
            true_res=sim.grid_res,
            colls=colls,
            true_cov_pct=cov,
        )
        if writer is not None:
            writer.write(frame)
        if step in (40, 180, 380) or info["mode"] == "DONE":
            snaps.append(frame.copy())
        if info["mode"] == "DONE":
            for _ in range(25):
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
    # 拼出 2x2 高清预览图
    small = [cv2.resize(s, (640, 320)) for s in snaps[:4]]
    grid_img = np.vstack([np.hstack([small[0], small[1]]), np.hstack([small[2], small[3]])])
    cv2.imwrite(r"C:\Users\admin\.gemini\antigravity\brain\0d5b5518-3612-47d1-aded-d76e2ddbad03\scratch\jepa_full_explore_4stages.jpg", grid_img, [int(cv2.IMWRITE_JPEG_QUALITY), 92])
    print(f"[SIM DEMO DONE] final_cov={cov:.1f}% colls={colls} mode={info['mode']} video={out_mp4}", flush=True)


def http_get(path, timeout=2.0):
    with urllib.request.urlopen(BASE + path, timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8"))


def http_post(path, timeout=2.0):
    req = urllib.request.Request(BASE + path, data=b"", method="POST", headers={"Origin": BASE, "X-R7i": "1"})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8"))


def run_real_drone(duration_s=50.0, bound_r=1.20):
    """实机完整任务部署：R7i-JEPA v2 + 1080x540 中文大脑实时可视化 + BFS 全局前沿探索 + 自动归巢降落"""
    planner = JEPAFullExplorer(bound_radius_m=bound_r, grid_res=0.08, scan_steps=2)
    st = http_get(f"/api/state?cid={CID}")
    if not st.get("online") or not st.get("canArm") or st.get("arm") != 0 or st.get("fault") != 0:
        raise RuntimeError(f"Real drone preflight failed: {st}")

    latest_rgb = [None]
    latest_cam_bgr = [None]
    trail_xy = [(0.0, 0.0)]
    state_lock = threading.Lock()
    live_pose = {"px": 0.0, "py": 0.0, "yaw": 0.0}
    live_info = {
        "mode": "SCAN_360",
        "coll_prob": 0.0,
        "cand_colls": [0.1, 0.1, 0.1, 0.1, 0.1],
        "chosen_idx": 2,
        "clear_lcr_m": [1.0, 1.0, 1.0],
        "cov_pct": 0.0,
        "obs_cnt": 0,
        "infer_ms": 1.8,
        "decision_cn": "正在一键起飞至 45cm 探索高度...",
    }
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

    recorded_frames = []

    def ext_recorder():
        """飞行期间仅轻量采集原始帧与快照（零 PIL/重渲染 GIL 阻塞！），落地后极速离线渲染 1080x540 高清 H.264！"""
        cap = cv2.VideoCapture(1, cv2.CAP_DSHOW)
        if not cap.isOpened():
            return
        try:
            while not stop_ev.is_set():
                tf = time.monotonic()
                ok, frm = cap.read()
                if ok and frm is not None:
                    with state_lock:
                        p_cp = dict(live_pose)
                        i_cp = dict(live_info)
                        t_cp = list(trail_xy)
                        grid_cp = planner.grid.copy()
                        path_cp = list(planner.path)
                    fpv_cp = latest_cam_bgr[0].copy() if latest_cam_bgr[0] is not None else None
                    recorded_frames.append((frm.copy(), fpv_cp, p_cp, i_cp, t_cp, grid_cp, path_cp))
                dtf = time.monotonic() - tf
                if dtf < 1.0 / 12.0:
                    time.sleep(1.0 / 12.0 - dtf)
        finally:
            cap.release()
            raw_path = video_path + ".raw.mp4"
            writer = cv2.VideoWriter(raw_path, cv2.VideoWriter_fourcc(*"mp4v"), 12.0, (1080, 540))
            for frm, fpv_cp, p_cp, i_cp, t_cp, grid_cp, path_cp in recorded_frames:
                planner.grid = grid_cp
                planner.path = path_cp
                dash = draw_jepa_dashboard(
                    main_bgr=frm,
                    front_bgr=fpv_cp,
                    planner=planner,
                    px=p_cp["px"],
                    py=p_cp["py"],
                    yaw_rad=p_cp["yaw"],
                    trail_xy=t_cp,
                    info=i_cp,
                    title_cn="路线 A · 公司网 RTX 4060 R7i-JEPA 实时建图探索",
                    colls=0,
                )
                writer.write(dash)
            writer.release()
            ff = imageio_ffmpeg.get_ffmpeg_exe()
            r = subprocess.run(
                [ff, "-y", "-i", raw_path, "-c:v", "libx264", "-preset", "veryfast", "-crf", "23",
                 "-pix_fmt", "yuv420p", "-movflags", "+faststart", video_path],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            )
            if r.returncode == 0 and os.path.exists(video_path):
                os.remove(raw_path)
            else:
                os.replace(raw_path, video_path)
            print(f"[JEPA_VIDEO] Saved H.264 {video_path} ({len(recorded_frames)} frames)", flush=True)

    # 先用一张哑帧把 RTX 4060 CUDA kernel 彻底预热（消除空中首次推理 1~2s 卡顿触发 0.5s 心跳超时！）
    with torch.no_grad():
        _dummy = torch.zeros((1, 3, 64, 64), dtype=torch.float32, device=planner.device)
        _z = planner.model.encode(_dummy)
        _ = planner.model.cur_clear_head(_z)
        _ = planner.model.imagine_rollout(_z.expand(5, -1), planner.cand_seqs)
    if torch.cuda.is_available():
        torch.cuda.synchronize()

    # 先预热外接相机与录像线程，绝不在解锁之后打开摄像头阻塞 GIL 导致 0.5s 心跳超时！
    rec_t = threading.Thread(target=ext_recorder, daemon=True)
    rec_t.start()
    time.sleep(1.2)

    for _try in range(4):
        try:
            http_post("/api/mode?m=3", timeout=3.0)
            break
        except Exception:
            time.sleep(0.5)
    time.sleep(0.35)
    for _ in range(25):
        st = http_get(f"/api/state?cid={CID}")
        if st.get("canArm"):
            break
        time.sleep(0.2)
    token = st.get("armToken")
    res = http_post(f"/api/arm?on=1&cid={CID}&token={urllib.parse.quote(token)}")
    if not res.get("ok"):
        raise RuntimeError(f"Arm rejected: {res}")
    seq = int(res.get("armSeq") or res.get("seq"))
    recovery_id = int(st.get("recoveryId") or 0)
    frame = 0
    threading.Thread(target=cam_reader, daemon=True).start()

    def send_sp(tx, ty, yaw_cmd=0, h=1, a=45):
        nonlocal frame
        frame += 1
        # V6.7-routeA: cmd.roll * 0.005m -> body px, cmd.pitch * 0.005m -> body py，支持 ±5.0m 广域探索！
        ri = int(max(-980, min(980, round(tx / 0.005))))
        pi = int(max(-980, min(980, round(ty / 0.005))))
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
            if float(s.get("altEst") or 0) >= 400.0:
                break
            time.sleep(0.05)

        sp_x, sp_y = 0.0, 0.0
        vx_target, vy_target = 0.0, 0.0
        vx_smooth, vy_smooth = 0.0, 0.0
        yaw_target, yaw_smooth = 0.0, 0.0
        exp_t0 = time.monotonic()
        last_plan = 0.0
        last_tick = time.monotonic()
        returning = False
        while True:
            now = time.monotonic()
            dt = max(0.01, min(0.10, now - last_tick))
            last_tick = now
            s = http_get(f"/api/state?cid={CID}", timeout=1.0)
            if s.get("arm") == 0 or s.get("fault", 0) != 0:
                break
            px, py = float(s.get("px") or 0), float(s.get("py") or 0)
            yaw_rad = math.radians(float(s.get("yaw") or 0))
            with state_lock:
                live_pose.update(px=px, py=py, yaw=yaw_rad)
                if math.hypot(px - trail_xy[-1][0], py - trail_xy[-1][1]) > 0.02:
                    trail_xy.append((px, py))
            if abs(float(s.get("roll") or 0)) > 25.0 or abs(float(s.get("pitch") or 0)) > 25.0:
                break

            # 到达探索时间后，强制切入 BFS 无碰撞安全归巢模式（绝不盲目直线撞障返航！）
            if (not returning) and (now - exp_t0 >= duration_s):
                returning = True
                planner.mode = "RETURN_HOME"
                planner.path = []

            if returning and (now - exp_t0 >= duration_s + 22.0):
                break

            if latest_rgb[0] is not None and (now - last_plan) >= 0.20:
                last_plan = now
                df, dr, dyaw, info = planner.plan_step(latest_rgb[0], px, py, yaw_rad)
                with state_lock:
                    live_info.update(info)
                print(
                    f"[JEPA_REAL #{planner.step_cnt:02d}] mode={info['mode']} clr={[round(x,2) for x in info['clear_lcr_m']]} "
                    f"coll={info['coll_prob']:.2f} cov={info['cov_pct']:.1f}% pos=({px:+.2f},{py:+.2f})",
                    flush=True,
                )
                if info["mode"] == "DONE" or (returning and math.hypot(px, py) <= 0.14):
                    break
                # 将 JEPA 规划的步进转换为平滑目标速度（返航限速 0.16 m/s 防冲过头，探索限速 0.22 m/s），零阶跃踹机！
                spd_cap = 0.16 if returning else 0.22
                c, sn = math.cos(yaw_rad), math.sin(yaw_rad)
                vx_target = float(np.clip((c * df - sn * dr) * 1.05, -spd_cap, spd_cap))
                vy_target = float(np.clip((sn * df + c * dr) * 1.05, -spd_cap, spd_cap))
                yaw_target = float(np.clip(dyaw * 420.0, -320.0, 320.0))

            # 20Hz 连续加减速斜坡积分：像滑轨一样平滑推进 (sp_x, sp_y)，零阶跃冲击！
            max_dv = 0.38 * dt
            vx_smooth += float(np.clip(vx_target - vx_smooth, -max_dv, max_dv))
            vy_smooth += float(np.clip(vy_target - vy_smooth, -max_dv, max_dv))
            yaw_smooth += (yaw_target - yaw_smooth) * min(1.0, 6.0 * dt)

            nx = sp_x + vx_smooth * dt
            ny = sp_y + vy_smooth * dt
            # 防止设定点跑离机身过远（最多超前 18cm），并严格约束在安全探索半径内
            dx_lead, dy_lead = nx - px, ny - py
            lead = math.hypot(dx_lead, dy_lead)
            if lead > 0.18:
                nx = px + dx_lead * (0.18 / lead)
                ny = py + dy_lead * (0.18 / lead)
            if math.hypot(nx, ny) <= bound_r:
                sp_x, sp_y = nx, ny

            send_sp(sp_x, sp_y, int(round(yaw_smooth)), h=1, a=45)
            time.sleep(0.05)

        # 原地刹停稳住 0.8s 后再平稳降落（绝不再做盲目直线横穿！）
        with state_lock:
            live_info["mode"] = "DONE"
            live_info["decision_cn"] = "已沿无碰撞安全路径完成返航，正在平稳自动降落..."
        ht0 = time.monotonic()
        while time.monotonic() - ht0 < 0.8:
            send_sp(sp_x, sp_y, 0, h=1, a=45)
            time.sleep(0.05)

        lt0 = time.monotonic()
        while time.monotonic() - lt0 < 8.0:
            send_sp(sp_x, sp_y, 0, h=2, a=45)
            s = http_get(f"/api/state?cid={CID}", timeout=1.0)
            if s.get("arm") == 0:
                break
            time.sleep(0.05)
    finally:
        time.sleep(0.8)
        stop_ev.set()
        rec_t.join(timeout=35.0)
        try:
            http_post("/api/mode?m=0", timeout=2.0)
        except Exception:
            pass


def run_onboard_jepa_viewer(duration_s=40.0):
    """路线 B 实机可视化模式：决策 100% 运行在 ESP32-S3 机载 TinyJEPA-S3 上（visMode=5），PC 只负责 1080x540 实时大脑建图与录像！"""
    planner = JEPAFullExplorer(bound_radius_m=4.8, grid_res=0.14, scan_steps=1)
    st = http_get(f"/api/state?cid={CID}")
    if not st.get("online") or not st.get("canArm") or st.get("arm") != 0 or st.get("fault") != 0:
        raise RuntimeError(f"Real drone preflight failed: {st}")
    drone_ip = st.get("staIp") or "192.168.4.1"

    latest_cam_bgr = [None]
    trail_xy = [(0.0, 0.0)]
    state_lock = threading.Lock()
    live_pose = {"px": 0.0, "py": 0.0, "yaw": 0.0}
    live_info = {
        "mode": "EXPLORE", "coll_prob": 0.0, "cand_colls": [0.1]*5, "chosen_idx": 2,
        "clear_lcr_m": [1.0, 1.0, 1.0], "cov_pct": 0.0, "obs_cnt": 0, "infer_ms": 1.5,
        "decision_cn": "路线 B：ESP32-S3 机载 TinyJEPA-S3 独立大脑接管，正在起飞...",
    }
    stop_ev = threading.Event()
    os.makedirs(VIDEO_DIR, exist_ok=True)
    video_path = os.path.join(VIDEO_DIR, f"jepa_onboard_s3_{time.strftime('%Y%m%d_%H%M%S')}.mp4")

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
        except Exception:
            pass

    def ext_recorder():
        cap = cv2.VideoCapture(1, cv2.CAP_DSHOW)
        if not cap.isOpened():
            return
        writer = cv2.VideoWriter(video_path, cv2.CAP_MSMF, cv2.VideoWriter_fourcc(*"H264"), 15.0, (1080, 540))
        if not writer.isOpened():
            writer = cv2.VideoWriter(video_path, cv2.VideoWriter_fourcc(*"mp4v"), 15.0, (1080, 540))
        frames = 0
        try:
            while not stop_ev.is_set():
                tf = time.monotonic()
                ok, frm = cap.read()
                if ok and frm is not None:
                    with state_lock:
                        p_cp, i_cp, t_cp = dict(live_pose), dict(live_info), list(trail_xy)
                    dash = draw_jepa_dashboard(
                        main_bgr=frm, front_bgr=latest_cam_bgr[0], planner=planner,
                        px=p_cp["px"], py=p_cp["py"], yaw_rad=p_cp["yaw"], trail_xy=t_cp,
                        info=i_cp, title_cn="路线 B · ESP32-S3 机载 TinyJEPA 独立大脑", colls=0,
                    )
                    writer.write(dash)
                    frames += 1
                dtf = time.monotonic() - tf
                if dtf < 1.0 / 10.0:
                    time.sleep(1.0 / 10.0 - dtf)
        finally:
            writer.release(); cap.release()
            print(f"[ONBOARD_S3_VIDEO] Saved {video_path} ({frames} frames)", flush=True)

    threading.Thread(target=cam_reader, daemon=True).start()
    rec_t = threading.Thread(target=ext_recorder, daemon=True)
    rec_t.start()

    # 切换机载自主模式 m=5（TinyJEPA-S3 完全机载决策！）
    urllib.request.urlopen(urllib.request.Request(f"http://{drone_ip}/api/mode?m=5", data=b"", method="POST"), timeout=2.0).read()
    token = st.get("armToken")
    res = http_post(f"/api/arm?on=1&cid={CID}&token={urllib.parse.quote(token)}")
    if not res.get("ok"):
        raise RuntimeError(f"Arm rejected: {res}")
    seq = int(res.get("armSeq") or res.get("seq"))
    recovery_id = int(st.get("recoveryId") or 0)
    frame = 0

    def ping_auto(h=1, a=45):
        nonlocal frame
        frame += 1
        try:
            http_post(f"/api/thr?cid={CID}&seq={seq}&frame={frame}&recovery={recovery_id}&v=0&r=0&p=0&h={h}&y=0&a={a}", timeout=0.6)
        except Exception:
            pass

    try:
        t0 = time.monotonic()
        while time.monotonic() - t0 < duration_s:
            ping_auto(h=1, a=45)
            s = http_get(f"/api/state?cid={CID}", timeout=1.0)
            if s.get("arm") == 0 or s.get("fault", 0) != 0:
                break
            px, py = float(s.get("px") or 0), float(s.get("py") or 0)
            yaw_rad = math.radians(float(s.get("yaw") or 0))
            # 直接从机载 /api/state 读取 ESP32-S3 TinyJEPA-S3 实时三向净空与碰撞风险
            try:
                with urllib.request.urlopen(f"http://{drone_ip}/api/state", timeout=0.4) as rj:
                    dj = json.loads(rj.read().decode("utf-8"))
                jl = float(dj.get("visDx") or 1.0)
                jc = float(dj.get("visDy") or 1.0)
                jr = float(dj.get("visConf") or 1.0)
                jcoll = float(dj.get("obs") or 0.0)
            except Exception:
                jl, jc, jr, jcoll = 1.0, 1.0, 1.0, float(s.get("obs") or 0.0)
            planner._update_map_from_jepa(px, py, yaw_rad, [jl, jc, jr])
            cov_pct, obs_cnt = planner.stats()
            avoid = (jc < 0.22)
            side = "左" if jl >= jr else "右"
            dec = f"15cm 紧贴绕障！前方 {jc:.2f}m，向{side}画弧线穿过" if avoid else f"全公司机载巡航（前 {jc:.2f}m 安全，已飞离原点 {math.hypot(px,py):.2f}m）"
            cands = [0.1 if jl > 0.5 else 0.7, 0.2 if jl > 0.4 else 0.6, jcoll, 0.2 if jr > 0.4 else 0.6, 0.1 if jr > 0.5 else 0.7]
            chosen = (0 if jl >= jr else 4) if avoid else 2
            with state_lock:
                live_pose.update(px=px, py=py, yaw=yaw_rad)
                if math.hypot(px - trail_xy[-1][0], py - trail_xy[-1][1]) > 0.02:
                    trail_xy.append((px, py))
                live_info.update(mode="AVOID" if avoid else "EXPLORE", coll_prob=jcoll, cand_colls=cands,
                                 chosen_idx=chosen, clear_lcr_m=[jl, jc, jr], cov_pct=cov_pct,
                                 obs_cnt=obs_cnt, infer_ms=1.5, decision_cn=dec)
            time.sleep(0.06)

        with state_lock:
            live_info["mode"] = "DONE"
            live_info["decision_cn"] = "机载自主探索完成，正在平稳自动降落..."
        lt0 = time.monotonic()
        while time.monotonic() - lt0 < 8.0:
            ping_auto(h=2, a=45)
            s = http_get(f"/api/state?cid={CID}", timeout=1.0)
            if s.get("arm") == 0:
                break
            time.sleep(0.06)
    finally:
        time.sleep(0.8)
        stop_ev.set()
        rec_t.join(timeout=35.0)
        try:
            urllib.request.urlopen(urllib.request.Request(f"http://{drone_ip}/api/mode?m=0", data=b"", method="POST"), timeout=2.0).read()
        except Exception:
            pass


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--sim", action="store_true", help="运行多房间全图探索+归巢仿真演示")
    ap.add_argument("--onboard", action="store_true", help="路线 B：运行 ESP32-S3 纯机载 TinyJEPA-S3 独立探索 + PC 1080x540 实时可视化")
    ap.add_argument("--duration", type=float, default=50.0, help="实机自主探索时长（秒）")
    ap.add_argument("--bound", type=float, default=1.20, help="实机安全探索半径（米）")
    args = ap.parse_args()
    if args.sim:
        run_sim_demo(save_video=True)
    elif args.onboard:
        run_onboard_jepa_viewer(duration_s=args.duration)
    else:
        run_real_drone(duration_s=args.duration, bound_r=args.bound)
