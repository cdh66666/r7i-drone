"""在公司仿真栅格上运行 R7i-JEPA v3，生成可离线复核的轨迹与中文录像。

使用已知平面图提供碰撞约束和可见性，网络根据带噪前视图给探索候选路线打分。
直接运行 python -B jepa/office_demo.py。不导入含实机控制的探索器。
"""
import hashlib
import json
import math
import os
import subprocess
from collections import deque
from functools import lru_cache
from pathlib import Path

import cv2
import imageio_ffmpeg
import numpy as np
import torch
from PIL import Image, ImageDraw, ImageFont
from scipy.ndimage import distance_transform_edt

if __package__:
    from .model import R7iJEPA
    from .office_sim import OfficeCompanySim
else:
    from model import R7iJEPA
    from office_sim import OfficeCompanySim


HERE = Path(__file__).resolve().parent
CACHE = HERE / "office_data"
WEIGHTS = HERE / "checkpoints/r7i_jepa_v3_office.pt"
VIDEO = HERE.parent / "records/videos/jepa_office_v3_sim_demo.mp4"
SEED, FPS, WIDTH, HEIGHT = 70102, 24, 1600, 900
RADIUS, DEPTH, HORIZON = 0.18, 2.0, 4


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def wrap(angle):
    return (angle + math.pi) % math.tau - math.pi


class SafeGraph:
    """先给机身留出余量，再从起点搜索真正连通的八邻域。"""

    def __init__(self, sim):
        self.res = r = sim.grid_res
        self.home = self.cell(sim.x, sim.y)
        if math.dist(self.xy(self.home), (sim.x, sim.y)) > 1e-6:
            raise ValueError("起点须在栅格中心")
        self.free = sim.grid == 0
        self.seen = np.zeros_like(self.free)
        # 从障碍格中心扣去障碍半对角线。线段内部再按最大半边长计算保守界。
        margin = r / math.sqrt(2)
        d = distance_transform_edt(self.free) * r
        allowed = d >= math.hypot(RADIUS + margin, margin)
        self.nodes = {}
        for y, x in np.argwhere(allowed).tolist():
            neighbors = []
            for dy, dx in ((0, 1), (1, 0), (-1, 0), (0, -1),
                           (1, 1), (1, -1), (-1, 1), (-1, -1)):
                if allowed[y+dy, x+dx] and allowed[y, x+dx] and allowed[y+dy, x]:
                    neighbors.append((y+dy, x+dx))
            # 在同层优先向空旷处扩展，斜线两侧都必须能通过。
            self.nodes[(y, x)] = sorted(neighbors, key=lambda p: -d[p])
        if self.home not in self.nodes:
            raise ValueError("起点未满足机身净空")
        _, depths = self.bfs(self.home)
        self.reachable = depths >= 0
        self.total = int(self.reachable.sum())
        self.yy, self.xx = (np.indices(sim.grid.shape) + 0.5) * r
        self.samples = np.linspace(0, 1, math.ceil(DEPTH / (r/5))+1)

    def cell(self, x, y):
        return int(y/self.res), int(x/self.res)

    def xy(self, cell):
        y, x = cell
        return (x+0.5)*self.res, (y+0.5)*self.res

    def observe(self, sim):
        """可见性按格心验算，视线间隔至多 2 厘米，墙后不算覆盖。"""
        dx, dy = self.xx - sim.x, self.yy - sim.y
        dist = np.hypot(dx, dy)
        forward = dx * math.cos(sim.yaw) + dy * math.sin(sim.yaw)
        mask = self.free & (dist <= DEPTH) & (forward >= dist * math.cos(sim.fov/2)-1e-9)
        ys, xs = np.nonzero(mask)
        yy = ((sim.y + dy[mask, None] * self.samples) / self.res).astype(np.int32)
        xx = ((sim.x + dx[mask, None] * self.samples) / self.res).astype(np.int32)
        visible = self.free[yy, xx].all(axis=1)
        cone = np.zeros_like(self.free)
        cone[ys[visible], xs[visible]] = True
        self.seen |= cone
        return cone

    def bfs(self, start, goal=None):
        queue = deque([start])
        prev = {start: None}
        depth = np.full(self.free.shape, -1, dtype=np.int32)
        depth[start] = 0
        while queue:
            p = queue.popleft()
            if p == goal:
                break
            n = depth[p]+1
            for q in self.nodes[p]:
                if q not in prev:
                    prev[q] = p
                    depth[q] = n
                    queue.append(q)
        return prev, depth

    @staticmethod
    def path(prev, goal):
        result = []
        while goal is not None:
            result.append(goal)
            goal = prev[goal]
        return result[::-1]

    def candidates(self, sim):
        """按方位分组，兼顾未知格密度、航程和机头朝向。"""
        start = self.cell(sim.x, sim.y)
        prev, depth = self.bfs(start)
        unseen = self.reachable & ~self.seen
        ys, xs = np.nonzero(unseen)
        heading = np.arctan2(ys-start[0], xs-start[1]) - sim.yaw
        sector = np.floor(heading * 12 / math.tau + 0.5).astype(int) % 12
        window = 2 * round(0.8 / self.res) + 1
        density = cv2.blur(unseen.astype(np.float32), (window, window),
                           borderType=cv2.BORDER_CONSTANT)[ys, xs]
        distance = depth[ys, xs] * self.res
        score = density + 0.26*np.cos(heading) - 0.26*np.abs(distance-1.7)
        paths, base = [], []
        for group in np.unique(sector):
            i = int(np.argmax(np.where(sector == group, score, -np.inf)))
            paths.append(self.path(prev, (int(ys[i]), int(xs[i]))))
            base.append(float(score[i]))
        return paths, base

    def commands(self, path, yaw):
        """沿八邻接线段跟踪。用前方四格确定视线，大转弯先原地调整。"""
        points = [self.xy(p) for p in path]
        for i, (x, y) in enumerate(points[:-1]):
            tx, ty = points[min(i+4, len(points)-1)]
            diff = wrap(math.atan2(ty-y, tx-x) - yaw)
            while abs(diff) > 0.42:
                turn = math.copysign(0.21, diff)
                yield 0.0, 0.0, turn
                yaw += turn
                diff -= turn
            turn = float(np.clip(diff, -0.14, 0.14))
            dx, dy = points[i+1][0]-x, points[i+1][1]-y
            c, s = math.cos(yaw), math.sin(yaw)
            yield c*dx+s*dy, -s*dx+c*dy, turn
            yaw += turn


def split_command(df, dr, turn):
    """将规划动作拆成录像帧，机体系随偏航更新，世界坐标位移保持不变。"""
    count = max(2, math.ceil(abs(turn)/0.075))
    for j in range(count):
        c = math.cos(j*turn/count)/count
        s = math.sin(j*turn/count)/count
        yield df*c + dr*s, -df*s + dr*c, turn/count


class Mission:
    """真实调用仿真器逐步推进，保存每帧实际动作和模型预测用于回放。"""

    def __init__(self, checkpoint):
        self.model = R7iJEPA(latent_dim=128, action_dim=3).eval()
        self.model.load_state_dict(torch.load(checkpoint, map_location="cpu",
                                              weights_only=True)["model"])
        self.sim = OfficeCompanySim(img_size=64, seed=SEED)
        self.initial = self.sim.reset(home=True)
        self.graph = SafeGraph(self.sim)
        self.states, self.cones, self.decisions, self.routes = [], [], [], []
        self.inputs = []
        self.collisions, self.length, self.changed = 0, 0.0, 0
        self.probe = torch.tensor([[0.20 / 0.25, 0.0, 0.0]])

    def record(self, rgb, action, route):
        image = torch.from_numpy(np.ascontiguousarray(rgb)).permute(2, 0, 1)[None]
        self.z = self.model.encode(image)
        lcr = (2 * torch.sigmoid(self.model.cur_clear_head(self.z)))[0].tolist()
        _, logit, _ = self.model.predictor(self.z, self.probe)
        risk = torch.sigmoid(logit).item()
        sim, g = self.sim, self.graph
        self.cones.append(g.observe(sim))
        self.inputs.append(np.rint(rgb * 255).astype(np.uint8))
        covered = np.count_nonzero(g.seen & g.reachable)
        self.states.append((sim.x, sim.y, sim.yaw, *action, self.length,
                            *lcr, risk, int(covered), route))

    def choose(self):
        """把真实可执行的候选动作送入潜空间想象，记录与仅用几何排序的差异。"""
        paths, base = self.graph.candidates(self.sim)
        seq = []
        for path in paths:
            cmds = list(self.graph.commands(path, self.sim.yaw))
            seq.append((cmds + [(0., 0., 0.)] * HORIZON)[:HORIZON])
        norm = torch.tensor(seq, dtype=torch.float32) / torch.tensor([0.25, 0.25, 0.75])
        _, risk, clear = self.model.imagine_rollout(self.z, norm)
        score = np.array(base) + 0.8 * clear.numpy() - 1.5 * risk.numpy()
        selected = int(np.argmax(score))
        baseline = int(np.argmax(base))
        self.changed += int(paths[baseline][-1] != paths[selected][-1])
        self.decisions.append(dict(frame=len(self.states)-1, goals=[p[-1] for p in paths],
                                   geometric=base, actions=seq, max_risk=risk.tolist(),
                                   min_center=clear.tolist(), score=score.tolist(),
                                   chosen=selected, geometry_only=baseline))
        return paths[selected]

    def execute(self, path, returning=False):
        self.routes.append([self.graph.xy(p) for p in path])
        start = self.length
        for command in self.graph.commands(path, self.sim.yaw):
            for action in split_command(*command):
                xy = self.sim.x, self.sim.y
                rgb, hit, _ = self.sim.step(*action)
                self.collisions += int(hit)
                self.length += math.dist(xy, (self.sim.x, self.sim.y))
                self.record(rgb, action, len(self.routes)-1)
                if hit:
                    raise RuntimeError(f"第 {len(self.states)} 帧碰撞，终止本次验收")
            if not returning and self.graph.seen[path[-1]] and self.length-start >= 0.75:
                break
        if not self.graph.seen[path[-1]]:
            raise RuntimeError("执行完毕仍未观测所选目标格")

    def check_trace(self):
        """从落盘前的轨迹独立复算运动学，并给出机身扫掠净空下界。"""
        log = np.asarray(self.states)
        if not np.isfinite(log).all():
            raise RuntimeError("轨迹或预测出现非有限值")
        poses = log[:, :3]
        c, s = np.cos(poses[:-1, 2]), np.sin(poses[:-1, 2])
        df, dr, turn = log[1:, 3:6].T
        dx, dy, da = np.diff(poses, axis=0).T
        error = np.array([dx - c*df + s*dr, dy - s*df - c*dr, wrap(da - turn)])
        if np.abs(error).max() > 1e-8:
            raise RuntimeError("轨迹与实际控制指令不一致")
        g = self.graph
        ox, oy = g.xx[~g.free], g.yy[~g.free]
        closest = float("inf")
        for x, y in poses[:, :2]:
            ux = np.maximum(np.abs(ox - x) - g.res/2, 0)
            uy = np.maximum(np.abs(oy - y) - g.res/2, 0)
            closest = min(closest, float(np.min(ux*ux + uy*uy)))
        # 若线段最近点在内部，最近端点距投影不超过半段长，可用勾股关系作保守估计。
        max_step = float(np.hypot(dx, dy).max())
        bound = math.sqrt(max(0., closest - (max_step/2)**2)) - RADIUS
        if bound <= 0:
            raise RuntimeError("轨迹未通过独立机身扫掠校核")
        return dict(max_step_m=max_step, min_sample_center_to_obstacle_m=math.sqrt(closest),
                    swept_body_margin_lower_bound_m=bound)

    @torch.inference_mode()
    def run(self):
        g = self.graph
        self.record(self.initial, (0, 0, 0), 0)
        while self.states[-1][-2] < g.total:
            self.execute(self.choose())
        self.switch = len(self.states)
        self.outbound = self.length
        start = g.cell(self.sim.x, self.sim.y)
        prev, depth = g.bfs(start, g.home)
        path = g.path(prev, g.home)
        self.execute(path, returning=True)
        home_error = math.dist((self.sim.x, self.sim.y), g.xy(g.home))
        if home_error > 1e-6 or not self.length > self.outbound:
            raise RuntimeError("没有完成独立的返航航段")
        self.stats = dict(seed=SEED, sim_steps=len(self.states)-1,
                          home_xy=g.xy(g.home), outbound_m=self.outbound,
                          return_m=self.length-self.outbound, total_m=self.length,
                          return_bfs_edges=int(depth[g.home]), home_error_m=home_error,
                          collisions=self.collisions, reachable_cells=g.total,
                          seen_reachable_cells=int((g.reachable & g.seen).sum()),
                          free_cells=int(g.free.sum()), seen_free_cells=int(g.seen.sum()),
                          decisions=len(self.decisions), changed_choices=self.changed,
                          changed_rollouts=sum(d["actions"][d["chosen"]] != d["actions"][d["geometry_only"]]
                                               for d in self.decisions),
                          return_start=self.switch, fps=FPS, size=[WIDTH, HEIGHT])
        self.stats.update(self.check_trace())
        return self.stats


# 画面为 RGB，平面图朝右为 +x，朝下为 +y，保留仿真器的顺时针角度。
BG = (12, 23, 34)
TEXT = (240, 246, 250)
DIM = (159, 179, 196)
LINE = (45, 63, 80)
MINT = (94, 231, 186)
BLUE = (26, 107, 208)
GOLD = (255, 191, 94)
RETURN = (204, 80, 17)


@lru_cache(maxsize=None)
def font(size, face):
    names = {"cn": "msyh.ttc", "bold": "msyhbd.ttc", "num": "consolab.ttf"}
    root = Path(os.environ.get("WINDIR", "C:/Windows")) / "Fonts"
    return ImageFont.truetype(str(root / names[face]), size)


def label(draw, x, y, value, size=20, color=TEXT, face="cn", anchor="lm"):
    draw.text((x, y), str(value), fill=color, font=font(size, face), anchor=anchor)


def stamp(frames):
    seconds = frames // FPS
    return f"{seconds//60:02d}:{seconds%60:02d}"


class Dashboard:
    """大画面用同一位姿无噪重绘，左下角保留网络真正看到的带噪图。"""

    def __init__(self, mission):
        self.m = mission
        self.view = OfficeCompanySim(img_size=384, seed=SEED)
        self.view.reset(home=True)
        if not np.array_equal(self.view.grid, mission.sim.grid):
            raise ValueError("高清回放与模型所在地图不一致")
        self.total = len(mission.states)
        self.seen = np.zeros_like(mission.graph.free)
        self.track = []
        self.sx = 768 / (self.view.map_w*self.view.grid_res)
        self.sy = 512 / (self.view.map_h*self.view.grid_res)
        plan = cv2.resize(self.view.floor_plan(10), (768, 512), interpolation=cv2.INTER_AREA)
        self.dark = cv2.convertScaleAbs(plan, alpha=0.50, beta=7)
        self.lit = cv2.addWeighted(plan, 0.68, np.full_like(plan, (133, 250, 218)), 0.32, 0)
        self.fov = cv2.addWeighted(plan, 0.22, np.full_like(plan, (253, 219, 106)), 0.78, 0)
        self.base = self.static()

    def static(self):
        canvas = Image.new("RGB", (WIDTH, HEIGHT), BG)
        draw = ImageDraw.Draw(canvas)
        for dx in (-12, 12):
            for dy in (-12, 12):
                x, y = 72+dx, 51+dy
                draw.line((72, 51, x, y), MINT, 3)
                draw.ellipse((x-9, y-9, x+9, y+9), outline=MINT, width=3)
        label(draw, 116, 48, "R7i-JEPA v3", 38, TEXT, "bold")
        draw.line((377, 30, 377, 72), LINE, 2)
        label(draw, 405, 49, "公司环境探索与返航", 31, TEXT, "bold")
        label(draw, 1538, 50, f"/ {stamp(self.total)}", 26, DIM, "num", "rm")
        draw.line((50, 94, 1550, 94), LINE, 2)
        label(draw, 50, 127, "仿真前视", 22, TEXT, "bold")
        label(draw, 734, 127, "同位姿重绘   /   水平视场 72°", 18, DIM, anchor="rm")
        label(draw, 782, 127, "平面轨迹", 22, TEXT, "bold")
        label(draw, 895, 127, "12 × 8 m", 19, DIM)
        for x, color, word in ((1124, (177, 233, 220), "已观测"), (1243, GOLD, "视野"),
                               (1346, (72, 151, 255), "探索"), (1452, (252, 128, 68), "返航")):
            draw.rounded_rectangle((x, 121, x+23, 132), 3, fill=color)
            label(draw, x+33, 126, word, 18, DIM)
        label(draw, 50, 701, "模型输入", 18, DIM)
        label(draw, 178, 701, "三向净空估计", 18, DIM)
        label(draw, 527, 701, "直行 20 cm 风险", 18, DIM)
        for i, word in enumerate("左中右"):
            label(draw, 178, 739 + i*32, word, 18, DIM)
        for x, word in ((782, "可达区覆盖"), (1016, "累计航程"), (1220, "距起点"), (1426, "碰撞")):
            label(draw, x, 701, word, 18, DIM)
        draw.line((50, 838, 1550, 838), LINE, 4)
        return canvas

    def uv(self, xy):
        return round(xy[0]*self.sx), round(xy[1]*self.sy)

    def map_image(self, idx, route):
        cone = self.m.cones[idx]
        self.seen |= cone
        buf = self.dark.copy()
        for mask, color in ((self.seen, self.lit), (cone, self.fov)):
            pixels = cv2.resize(mask.astype(np.uint8), (768, 512), interpolation=cv2.INTER_NEAREST)
            cv2.copyTo(color, pixels, buf)
        p = self.uv((self.view.x, self.view.y))
        self.track.append(p)
        if idx < self.total-1:
            path = self.m.routes[route]
            last = self.uv(path[-1])
            for pt in path[::2]:
                cv2.circle(buf, self.uv(pt), 2, BG, -1, cv2.LINE_AA)
            cv2.circle(buf, last, 6, BG, 2, cv2.LINE_AA)
        for seq, color in ((self.track[:self.m.switch], BLUE),
                           (self.track[self.m.switch-1:], RETURN)):
            if len(seq) > 1:
                line = np.array(seq, np.int32)
                cv2.polylines(buf, [line], False, TEXT, 6, cv2.LINE_AA)
                cv2.polylines(buf, [line], False, color, 3, cv2.LINE_AA)
        home = self.uv(self.m.stats["home_xy"])
        cv2.circle(buf, home, 15, TEXT, -1, cv2.LINE_AA)
        cv2.circle(buf, home, 13, BG, -1, cv2.LINE_AA)
        cv2.putText(buf, "H", (home[0]-7, home[1]+7), cv2.FONT_HERSHEY_DUPLEX,
                    .60, TEXT, 1, cv2.LINE_AA)
        c, s = math.cos(self.view.yaw), math.sin(self.view.yaw)
        arrow = np.array([(p[0]+round(x*c-y*s), p[1]+round(x*s+y*c))
                          for x, y in [(19, 0), (-11, -12), (-6, 0), (-11, 12)]], np.int32)
        cv2.polylines(buf, [arrow], True, TEXT, 6, cv2.LINE_AA)
        cv2.fillPoly(buf, [arrow], BG, cv2.LINE_AA)
        cv2.circle(buf, p, 3, MINT, -1, cv2.LINE_AA)
        return Image.fromarray(buf)

    def draw(self, idx):
        state = self.m.states[idx]
        x, y, yaw = state[:3]
        length = state[6]
        lcr = state[7:10]
        risk, covered, route = state[10:]
        returning, done = idx >= self.m.switch, idx == self.total-1
        self.view.x, self.view.y, self.view.yaw = x, y, yaw
        rgb = self.view.render(add_noise=False)
        crop = np.rint(rgb[48:336] * 255).astype(np.uint8)
        canvas = self.base.copy()
        canvas.paste(Image.fromarray(cv2.resize(crop, (684, 512))), (50, 155))
        canvas.paste(self.map_image(idx, route), (782, 155))
        canvas.paste(Image.fromarray(cv2.resize(self.m.inputs[idx], (90, 90),
                                                interpolation=cv2.INTER_NEAREST)), (50, 727))
        draw = ImageDraw.Draw(canvas)
        mode = "任务完成" if done else ("BFS 返航" if returning else "自主探索")
        color = GOLD if returning and not done else MINT
        draw.ellipse((1160, 44, 1174, 58), fill=color)
        label(draw, 1191, 50, mode, 25, color, "bold")
        label(draw, 1430, 50, stamp(idx), 28, TEXT, "num", "rm")
        for i, value in enumerate(lcr):
            cy = 739+i*32
            bar_color = MINT if value >= 0.6 else GOLD
            draw.rounded_rectangle((210, cy-5, 365, cy+5), 4, fill=LINE)
            draw.rounded_rectangle((210, cy-5, 210+round(155*value/2), cy+5), 4, fill=bar_color)
            label(draw, 472, cy, f"{value:.2f} m", 21, TEXT, "num", "rm")
        error = math.dist((x, y), self.m.stats["home_xy"])
        n = self.m.graph.total
        for px, value, tint in ((527, f"{risk*100:4.1f}%", GOLD if risk > .35 else TEXT),
                                (782, f"{(covered*1000//n)/10:.1f}%", MINT),
                                (1016, f"{length:.2f} m", TEXT),
                                (1220, f"{error:.2f} m", TEXT),
                                (1426, self.m.collisions, MINT)):
            label(draw, px, 760, value, 37, tint, "num")
        label(draw, 782, 801, f"{covered} / {n} 格", 17, DIM)
        label(draw, 527, 801, "模型预测", 17, DIM)
        label(draw, 1016, 801, "含返航" if returning else "探索中", 17, DIM)
        label(draw, 1220, 801, "直线距离", 17, DIM)
        label(draw, 1426, 801, "次", 17, DIM)
        if done:
            details = f"已回到起点    /    探索 {self.m.outbound:.2f} m    /    返航 {length-self.m.outbound:.2f} m"
        elif returning:
            details = f"八邻域 BFS 返航    /    剩余航程 {self.m.length-length:.2f} m"
        else:
            options = len(self.m.decisions[route]["goals"])
            details = f"第 {route+1:02d} 次选路    /    {options} 条候选路径    /    潜空间前瞻 {HORIZON} 步"
        label(draw, 50, 869, details, 20, color)
        label(draw, 1550, 869, "离线仿真    /    已知平面图约束    /    2 m 视距统计", 18, DIM, anchor="rm")
        draw.line((50, 838, 50+round(idx*1500/(self.total-1)), 838), color, 4)
        return canvas


def encode(mission):
    hud = Dashboard(mission)
    temp = CACHE / "demo_encoding.mp4"
    command = [imageio_ffmpeg.get_ffmpeg_exe(), "-nostdin", "-v", "error", "-y",
               "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{WIDTH}x{HEIGHT}",
               "-r", str(FPS), "-i", "pipe:0", "-an", "-c:v", "libx264",
               "-threads", "4", "-preset", "veryfast", "-crf", "17",
               "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(temp)]
    count = len(mission.states)
    hold = FPS*3
    with subprocess.Popen(command, stdin=subprocess.PIPE) as proc:
        for i in range(count):
            frame = hud.draw(i)
            if i == 0:
                frame.save(CACHE/"demo_preview.jpg", quality=95)
            if i % 300 == 0:
                print(f"编码进度 {i}/{count}", flush=True)
            raw = frame.tobytes()
            proc.stdin.write(raw)
        for _ in range(hold):
            proc.stdin.write(raw)
    if proc.returncode:
        raise RuntimeError(f"编码失败，退出码 {proc.returncode}")
    frames, seconds = imageio_ffmpeg.count_frames_and_secs(str(temp))
    if frames != count + hold:
        raise RuntimeError(f"解码帧数不符：{frames}")
    VIDEO.parent.mkdir(parents=True, exist_ok=True)
    temp.replace(VIDEO)
    mission.stats.update(frames=frames, seconds=seconds, hold_frames=hold,
                         video_sha256=digest(VIDEO))


def main():
    CACHE.mkdir(parents=True, exist_ok=True)
    torch.set_num_threads(1)
    cv2.setNumThreads(1)
    mission = Mission(WEIGHTS)
    stats = mission.run()
    stats["weights_sha256"] = digest(WEIGHTS)
    print(json.dumps(stats, ensure_ascii=False), flush=True)
    encode(mission)
    np.savez_compressed(CACHE/"demo_trace.npz", states=np.array(mission.states),
                        columns="x y yaw df dr dyaw distance left center right risk visible route".split(),
                        visible=np.packbits(np.array(mission.cones), axis=-1),
                        reachable=mission.graph.reachable, grid=mission.sim.grid)
    for name, data in (("demo_decisions", mission.decisions), ("demo_metrics", stats)):
        (CACHE/f"{name}.json").write_text(json.dumps(data, ensure_ascii=False, indent=2),
                                           encoding="utf-8")
    print(json.dumps(stats, ensure_ascii=False), flush=True)


if __name__ == "__main__":
    main()
