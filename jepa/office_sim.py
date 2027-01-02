"""公司低空前视仿真。平面关系按训练段估计，所有长度是仿真假设，无实测图纸。

沿用 IndoorDroneSim 的米制坐标，+x 向右、+y 向下、航向角顺时针为正。
视觉使用带高度的静态几何体，碰撞和扇区净空统一使用其保守的平面占用。
"""
from pathlib import Path
import math

import cv2
import numpy as np

if __package__:
    from .sim_env import IndoorDroneSim
else:
    from sim_env import IndoorDroneSim

# 训练段 4:3 原始裁切缩小到 240×180 后手选区域，参数为序号、左、上、宽、高。
# 颜色取各区域合并的 RGB 中位数。无须原视频或标注数据就能离线运行。
REGIONS = {
    "地毯": [(43, 0, 24, 185, 154), (57, 110, 32, 126, 145), (285, 107, 69, 122, 108)],
    "墙面": [(271, 24, 72, 32, 41)], "黑椅": [(370, 132, 53, 58, 15)],
    "金属": [(57, 58, 102, 8, 8)], "纸箱": [(28, 156, 21, 38, 37), (328, 201, 64, 26, 18)],
    "百叶": [(199, 189, 34, 26, 21)], "绿叶": [(370, 2, 42, 30, 71)],
    "木门": [(199, 51, 28, 100, 65)], "挡板": [(256, 89, 164, 132, 14)],
    "桌面": [(242, 45, 120, 16, 8)], "黄椅": [(313, 180, 39, 11, 23)]}
FLOOR, WALL, BLACK = (164, 159, 159), (209, 214, 217), (31, 33, 38)
METAL, PAPER, GLASS = (112, 118, 118), (180, 134, 94), (142, 146, 142)
LEAF, WOOD, ORANGE = (29, 44, 26), (113, 77, 54), (188, 90, 49)
PINE, YELLOW = (226, 188, 161), (215, 148, 25)


def measure_colors():
    """仅用训练段复核色板。每项打印 RGB 十分位数、中位数和九十分位数。"""
    path = Path(__file__).with_name("office_data") / "train_frames.npz"
    with np.load(path) as samples:
        data = samples["portrait"][:, 284:608]
        for name, regions in REGIONS.items():
            pixels = np.concatenate([
                cv2.resize(data[k], (240, 180), interpolation=cv2.INTER_AREA)[y:y+h, x:x+w].reshape(-1, 3)
                for k, x, y, w, h in regions])
            print(name, np.percentile(pixels, [10, 50, 90], axis=0).round().astype(int).tolist())


def _shade(rgb, factor):
    return tuple(max(0, min(255, round(x * factor))) for x in rgb)


class OfficeCompanySim(IndoorDroneSim):
    """同一空间内随机出生。调用 reset(home=True) 从走廊固定起点出发。"""

    def __init__(self, img_size=64, fov_deg=72.0, seed=None):
        self.img_size = img_size
        self.fov = math.radians(fov_deg)
        self.rng = np.random.default_rng(seed)
        self.grid_res = 0.10
        self.map_w, self.map_h = 120, 80
        self.home = (1.55, 4.05, 0.0)
        self.grid = np.zeros((self.map_h, self.map_w), np.uint8)
        self._faces = []
        self._plan = np.full((self.map_h * 10, self.map_w * 10, 3), (223, 228, 230), np.uint8)
        self._layout()
        vertices, normals, colors, alphas = zip(*self._faces)
        self._vertices = np.array(vertices, np.float32)
        self._centers = self._vertices.mean(axis=1)
        normals = np.array(normals, np.float32)
        self._nx, self._ny = normals[:, 0], normals[:, 1]
        self._z0 = 0.32
        self._bias = self._z0 * normals[:, 2] - np.sum(normals * self._centers, axis=1)
        self._colors, self._alphas = colors, alphas
        del self._faces
        self._spawn = np.argwhere(cv2.dilate(self.grid, np.ones((7, 7), np.uint8)) == 0)
        self._focal = 0.5 * img_size / math.tan(self.fov * 0.5)
        self._horizon = img_size * 0.40
        u = (np.arange(img_size, dtype=np.float32) + 0.5 - 0.5 * img_size) / self._focal
        self.ray_offsets = np.arctan(u)
        self.cos_offsets = np.cos(self.ray_offsets)
        self._columns = np.arange(img_size)
        self._samples = np.arange(0.02, math.hypot(self.map_w, self.map_h) * self.grid_res,
                                  0.04, dtype=np.float32)[:, None]
        self._floor_texture(u)
        self.reset()

    def _floor_texture(self, u):
        """世界坐标固定的地面纹理和接触阴影，随机数发生器独立于训练采样。"""
        generator = np.random.default_rng(7901)
        h, w = self._plan.shape[:2]
        y, x = np.ogrid[:h, :w]
        occ = cv2.resize((self.grid > 0).astype(np.float32), (w, h), interpolation=cv2.INTER_NEAREST)
        ambient = 1.0 - 0.6 * cv2.GaussianBlur(occ, (0, 0), 11.0)
        ambient *= 0.91 + 0.12 * x / w + 0.06 * np.sin(y * 0.024 + x * 0.01)
        ambient *= 1.0 - 0.045 * ((x % 60 == 0) | (y % 60 == 0))
        # 沿主通道铺设的短条纹地毯。
        ambient += cv2.resize(generator.normal(0, .054, (h // 3, w // 34)).astype(np.float32), (w, h))
        ambient += generator.normal(0, 0.046, (h, w))
        self._floor = np.clip(ambient[..., None] * np.array(FLOOR, np.float32), 0, 255).astype(np.uint8)
        row = int(math.ceil(self._horizon))
        depths = self._z0 * self._focal / (np.arange(row, self.img_size, dtype=np.float32) + 0.5 - self._horizon)
        self._ground_d = depths[:, None] * 100.0
        self._ground_r = self._ground_d * u[None, :]

    def floor_plan(self, scale=5):
        """导出带家具细节的俯视图。每个 10 cm 网格对应 scale 个像素。"""
        return cv2.resize(self._plan, (self.map_w * scale, self.map_h * scale), interpolation=cv2.INTER_AREA)

    def _occupy(self, x, y, w, h, category):
        self.grid[y:y + h, x:x + w] = category

    def _box(self, x, y, w, h, z0, z1, rgb, angle=0.0, alpha=1.0, plan=True):
        """水平坐标和宽深用格，竖向用米。长方体绕自身中心旋转。"""
        c, s = math.cos(angle), math.sin(angle)
        xy = [(x + w/2 + c*i*w - s*j*h, y + h/2 + s*i*w + c*j*h)
              for i, j in ((-.5, -.5), (.5, -.5), (.5, .5), (-.5, .5))]
        if plan:
            outline = np.rint(np.array(xy) * 10).astype(np.int32)
            cv2.fillConvexPoly(self._plan, outline, rgb)
            cv2.polylines(self._plan, [outline], True, _shade(rgb, 0.67), 1, cv2.LINE_AA)
        lower = [(a * self.grid_res, b * self.grid_res, z0) for a, b in xy]
        upper = [(a * self.grid_res, b * self.grid_res, z1) for a, b in xy]
        for i, (nx, ny, f) in enumerate(((s, -c, .96), (c, s, .84), (-s, c, 1.0), (-c, -s, .90))):
            j = (i + 1) % 4
            self._faces.append(([lower[i], lower[j], upper[j], upper[i]], (nx, ny, 0), _shade(rgb, f), alpha))
        self._faces.append((upper, (0, 0, 1), _shade(rgb, 1.12), alpha))
        self._faces.append((lower, (0, 0, -1), _shade(rgb, .66), alpha))

    def _desk(self, x, y, side):
        # 机身高度可能触及台沿。整张桌子的投影禁止飞入，显示桌下间隙及细脚。
        self._occupy(x, y, 13, 7, 6)
        edge = y if side == 1 else y + 6.6
        for a in (x + .35, x + 12):
            for b in (y + .35, y + 6):
                self._box(a, b, .6, .6, 0, .72, WALL)
        self._box(x, y, 13, 7, .72, .76, PINE)
        self._box(x + .1, edge, 12.8, .4, .30, 1.06, ORANGE)
        self._box(x + 6, edge + side * 2, 1, .5, .76, .91, METAL)
        self._box(x + 3.5, edge + side * 2, 6, .45, .90, 1.24, BLACK)
        self._chair(x + 6, y + (11 if side == 1 else -4), -side * math.pi / 2)

    def _layout(self):
        """12×8 米近似拓扑。位置按训练段功能分区重排，不代表测绘结果。"""
        self.grid[[0, -1], :] = 1
        self.grid[:, [0, -1]] = 1
        for x in range(0, 120, 10):
            for y in (0, 79):
                self._box(x, y, 10, 1, 0, 2.8, WALL)
                self._box(x, y - .05, 10, 1.10, 0, .095, METAL)
        for y in range(0, 80, 10):
            for x in (0, 119):
                self._box(x, y, 1, 10, 0, 2.8, WALL)
                self._box(x - .05, y, 1.10, 10, 0, .095, METAL)
        # 工程物料区：长工作台、黑框货架、蓝色零件盒、纸箱与透明箱。
        for x in (2, 15):
            self._desk(x, 2, 1)
        for y in (20, 26):
            self._occupy(1, y, 4, 6, 8)
            self._box(1, y, 4, 6, 0, 1.85, BLACK)
            for i in range(5):
                self._box(1, y + .2, 4.2, 5.6, .35*i + .05, .35*i + .31, (39, 86, 139))
                self._box(1, y, 4.25, 6, .35*i, .35*i + .04, YELLOW)
        self._parcel(8, 25)
        self._parcel(14, 25, True)
        self._occupy(32, 1, 1, 24, 1)
        for y in (1, 9, 17):
            self._box(32, y, 1, 8, 0, 2.8, WALL)
        # 两排工位，中间留主走廊与侧通道。
        for x in (45, 58, 71):
            self._desk(x, 12, 1)
            self._desk(x, 61, -1)
        for x, y in ((34, 29), (88, 22), (40, 58), (88, 53), (16, 66)):
            self._plant(x, y)
        self._parcel(77, 49)
        self._parcel(39, 13, True)
        # 木门与百叶玻璃，用半透明面片、深色门框和横向标识带近似。
        for x in (1, 11, 21):
            self._occupy(x, 57, 10, 1, 2)
            self._box(x, 57, 10, 1, 0, 2.55, GLASS, alpha=.54)
            self._box(x, 56.9, .5, 1.2, 0, 2.55, BLACK)
            for z in (.0, .88, 1.00, 2.45):
                self._box(x, 56.9, 10, 1.2, z, z+.05, METAL if z else BLACK, plan=False)
        for y in (58, 68):
            self._occupy(1, y, 1, 10, 8)
            self._box(1, y, 1, 10, 0, 2.5, WOOD)
            self._box(2, y + 8, .4, .5, .86, 1.06, BLACK)
        # 黄椅洽谈区和沿墙包裹。
        self._occupy(100, 10, 9, 9, 6)
        self._box(103, 13, 3, 3, 0, .72, BLACK)
        self._box(100, 10, 9, 9, .72, .78, WALL)
        for x in (95, 109):
            self._occupy(x, 12, 5, 5, 4)
            for y in (12, 16):
                self._box(x+2, y, .5, .5, 0, .45, BLACK)
            self._box(x, 12, 5, 5, .43, .50, YELLOW)
            self._box(x if x == 95 else x+4, 12, 1, 5, .48, .92, YELLOW)
        for i, x in enumerate((93, 99, 105, 111)):
            self._parcel(x, 75, clear=i == 1)
        self._occupy(113, 49, 6, 10, 8)
        self._box(113, 49, 6, 10, 0, .86, WALL)

    def _chair(self, cx, cy, facing):
        """椅背、坐垫、气柱、五根径向脚和脚轮。占用取整个旋转包络。"""
        self._occupy(cx - 3, cy - 3, 6, 6, 4)
        for i in range(5):
            theta = facing + i * (2 * math.pi / 5)
            a, b = 2.6 * math.cos(theta), 2.6 * math.sin(theta)
            self._box(cx + a - .35, cy + b - .35, .7, .7, 0, .076, BLACK)
            self._box(cx + a/2 - 1.3, cy + b/2 - .21, 2.6, .42, .07, .11, BLACK, theta)
        self._box(cx - .32, cy - .32, .64, .64, .07, .44, METAL)
        self._box(cx - 2.2, cy - 2.2, 4.4, 4.4, .41, .485, BLACK)
        self._box(cx - 2.05 * math.cos(facing) - .35, cy - 2.05 * math.sin(facing) - 2.24,
                  .70, 4.48, .48, 1.08, _shade(BLACK, 1.23), facing)

    def _plant(self, cx, cy):
        self._occupy(cx - 2, cy - 2, 4, 4, 7)
        self._box(cx - 1.6, cy - 1.6, 3.2, 3.2, 0, .31, WALL)
        self._box(cx - 1.8, cy - 1.8, 3.6, 3.6, .30, .35, _shade(WALL, .87))
        self._box(cx - .22, cy - .22, .44, .44, .35, 1.02, LEAF)
        for i in range(14):
            angle = i * 2.4
            a, b = math.cos(angle), math.sin(angle)
            width = .63
            z = .41 + i * .046
            r = 2.4 if i < 10 else 1.6
            leaf = [(cx, cy, z), (cx + a - width*b, cy + b + width*a, z + .16),
                    (cx + r*a, cy + r*b, z + .07), (cx + a + width*b, cy + b - width*a, z + .16)]
            vertices = [(x * self.grid_res, y * self.grid_res, h) for x, y, h in leaf]
            rgb = _shade(LEAF, .72 + (i % 5) * .14)
            self._faces.append((vertices, (0, 0, -1), rgb, 1.0))
            cv2.fillConvexPoly(self._plan, np.rint(np.array(leaf)[:, :2] * 10).astype(np.int32), rgb, cv2.LINE_AA)

    def _parcel(self, x, y, clear=False):
        self._occupy(x, y, 5, 4, 5 if clear else 3)
        if clear:
            self._box(x, y, 5, 4, 0, .39, (176, 188, 202), alpha=.35)
            self._box(x-.05, y-.05, 5.1, 4.1, .39, .43, WALL)
            self._box(x-.02, y-.02, 5.04, 4.04, .025, .050, METAL)
        else:
            self._box(x, y, 5, 4, 0, .38, PAPER)
            for edge in (y - .02, y + 4):
                self._box(x + 2.2, edge, .6, .02, 0, .385, _shade(PAPER, 1.17))

    def reset(self, home=False):
        if home:
            self.x, self.y, self.yaw = self.home
        else:
            i, j = self._spawn[self.rng.integers(len(self._spawn))]
            self.x = (float(j) + .5) * self.grid_res
            self.y = (float(i) + .5) * self.grid_res
            self.yaw = float(self.rng.uniform(-math.pi, math.pi))
        return self.render()

    def _is_blocked(self, wx, wy, radius=0.18):
        """用圆心到占用方格的最近距离判断，保留边角处的机身余量。"""
        r = self.grid_res
        x0, y0 = math.floor((wx - radius) / r), math.floor((wy - radius) / r)
        x1, y1 = math.floor((wx + radius) / r), math.floor((wy + radius) / r)
        if x0 < 0 or x1 >= self.map_w or y0 < 0 or y1 >= self.map_h:
            return True
        patch = self.grid[y0:y1+1, x0:x1+1]
        if not patch.any():
            return False
        for i, j in zip(*patch.nonzero()):
            dx = max(0, abs((x0 + int(j) + .5) * r - wx) - .5 * r)
            dy = max(0, abs((y0 + int(i) + .5) * r - wy) - .5 * r)
            if dx * dx + dy * dy <= radius * radius:
                return True
        return False

    def step(self, df, dr, dyaw):
        """沿机体系位移采样，每段不超过 3 cm，以弦中点最大弓高补偿拐角。"""
        # 接受从 NumPy 数组解包的双精度动作，防止其提升 OpenCV 重映射坐标的精度。
        df, dr, dyaw = float(df), float(dr), float(dyaw)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        dx, dy = c * df - s * dr, s * df + c * dr
        dist = math.hypot(dx, dy)
        n = max(1, math.ceil(dist / .03))
        radius = math.hypot(.18, dist / (2 * n))
        hit = any(self._is_blocked(self.x + dx * k / n, self.y + dy * k / n, radius)
                  for k in range(n + 1))
        if not hit:
            self.x += dx
            self.y += dy
        self.yaw = (self.yaw + dyaw + math.pi) % (2 * math.pi) - math.pi
        return self.render(), hit, self.get_clearances()

    def _cast_rays(self):
        angles = self.yaw + self.ray_offsets
        ix = ((self.x + self._samples * np.cos(angles)) / self.grid_res).astype(np.int32)
        iy = ((self.y + self._samples * np.sin(angles)) / self.grid_res).astype(np.int32)
        hits = self.grid[iy.clip(0, self.map_h - 1), ix.clip(0, self.map_w - 1)]
        first = (hits > 0).argmax(axis=0)
        return self._samples[first, 0] * self.cos_offsets, hits[first, self._columns]

    def render(self, add_noise=True):
        """针孔投影、多面体背面剔除及由远到近混合。输出方形 RGB float32。"""
        n = self.img_size
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        rgb = np.empty((n, n, 3), np.uint8)
        row = int(math.ceil(self._horizon))
        rgb[:row] = (215, 220, 222)
        cv2.remap(self._floor, float(self.x) * 100 + c * self._ground_d - s * self._ground_r,
                  float(self.y) * 100 + s * self._ground_d + c * self._ground_r, cv2.INTER_LINEAR,
                  dst=rgb[row:], borderMode=cv2.BORDER_REPLICATE)
        front = np.flatnonzero(self._nx * self.x + self._ny * self.y + self._bias > 0)
        faces = self._vertices[front]
        dx = faces[:, :, 0] - self.x
        dy = faces[:, :, 1] - self.y
        z = c * dx + s * dy
        u = c * dy - s * dx
        v = self._z0 - faces[:, :, 2]
        focal = self._focal
        # 先以裁剪空间筛选，避免投影相机后方的远端面片。
        visible = ((z > .01).any(1) & (focal * u + n * .5 * z >= 0).any(1)
                   & (focal * u - n * .5 * z < 0).any(1)
                   & (focal * v + self._horizon * z >= 0).any(1)
                   & (focal * v - (n - self._horizon) * z < 0).any(1))
        ids = np.flatnonzero(visible)
        ids = ids[np.argsort(-z[ids].mean(axis=1))]
        inv_d = focal / np.maximum(.01, z[ids])
        xy = np.stack((n * .5 + u[ids] * inv_d, self._horizon + v[ids] * inv_d), axis=2)
        screen = np.rint(xy * 16).astype(np.int32)
        line = cv2.LINE_AA if n >= 180 else cv2.LINE_8
        for i, poly in zip(front[ids], screen):
            alpha = self._alphas[i]
            if alpha == 1:
                cv2.fillConvexPoly(rgb, poly, self._colors[i], line, 4)
            else:
                overlay = rgb.copy()
                cv2.fillConvexPoly(overlay, poly, self._colors[i], line, 4)
                cv2.addWeighted(overlay, alpha, rgb, 1 - alpha, 0, dst=rgb)
        out = rgb.astype(np.float32) / 255
        if add_noise:
            out *= self.rng.uniform(.88, 1.12)
            out += self.rng.uniform(-.04, .04)
            out += self.rng.standard_normal(out.shape, dtype=np.float32) * .020
            np.clip(out, 0, 1, out=out)
        return out


def save_preview():
    """高分辨率前视与同坐标地图。使用仿真器本身渲染，不读取实拍或模型。"""
    from PIL import Image, ImageDraw, ImageFont

    sim = OfficeCompanySim(img_size=592, seed=7)
    views = [
        ("主走廊 · 起点", sim.home), ("工程物料区", (2.25, 4.05, -2.18)),
        ("工位与五星椅", (5.85, 3.55, -1.30)), ("玻璃隔断", (3.55, 4.35, 2.50)),
        ("绿植与纸箱", (7.25, 4.05, 1.15)), ("洽谈区", (10.05, 3.65, -1.45))]
    ink, muted, teal, paper = "#172C3B", "#546975", "#007966", "#F5F7F6"
    sheet = Image.new("RGB", (1984, 1040), paper)
    draw = ImageDraw.Draw(sheet)

    def label(x, y, text, size, color=ink, bold=False, anchor="lm"):
        path = "C:/Windows/Fonts/msyhbd.ttc" if bold else "C:/Windows/Fonts/msyh.ttc"
        font = ImageFont.truetype(path, size)
        draw.text((x, y), text, color, font, anchor=anchor)

    label(40, 50, "公司低空前视仿真", 39, bold=True)
    label(403, 55, "R7i  /  OfficeCompanySim", 25, teal, True)
    label(1944, 54, "训练段取色与场景复现   ·   尺寸和相邻关系为估计值", 22, muted, anchor="rm")
    draw.line((40, 97, 1944, 97), "#C4CECE", 2)
    label(40, 139, "俯视布局", 26, bold=True)
    label(1000, 139, "12 × 8 m     /     每格 10 cm", 21, muted, anchor="rm")
    label(1040, 139, "第一视角", 26, bold=True)
    label(1944, 139, "镜头高 32 cm    /    水平视场 72°", 21, muted, anchor="rm")
    sheet.paste(Image.fromarray(sim.floor_plan(8)), (40, 172))
    for i, (name, pose) in enumerate(views):
        sim.x, sim.y, sim.yaw = pose
        assert not sim._is_blocked(sim.x, sim.y)
        x = round(40 + sim.x * 80)
        y = round(172 + sim.y * 80)
        color = "#00518B" if i == 0 else teal
        angle = sim.yaw
        points = [(x + d * math.cos(a), y + d * math.sin(a))
                  for a, d in ((angle-.85, 15), (angle, 31), (angle+.85, 15))]
        draw.polygon(points, color)
        draw.ellipse((x-15, y-15, x+15, y+15), fill=color, outline=paper, width=2)
        label(x, y-1, str(i+1), 17, "white", True, "mm")
        tx, ty = 1040 + (i % 3) * 306, 172 + (i // 3) * 368
        rgb = np.rint(sim.render(add_noise=False) * 255).astype(np.uint8)
        sheet.paste(Image.fromarray(cv2.resize(rgb, (292, 292), interpolation=cv2.INTER_AREA)), (tx, ty))
        label(tx, ty+316, f"{i+1}   {name}", 21, color, True)
        distances = "  /  ".join(f"{c * 2:.2f}" for c in sim.get_clearances())
        label(tx, ty+344, f"{distances}  m", 18, muted)
    draw.line((40, 842, 120, 842), ink, 4)
    label(130, 841, "1 m", 18, muted)
    label(1000, 841, "圆点标注拍摄位置，尖角指向镜头朝向", 19, muted, anchor="rm")
    label(40, 879, "前视图下方为左、中、右仿真净空，按 2 m 截断。", 20, ink)
    draw.line((40, 919, 1944, 919), "#C4CECE", 2)
    label(40, 974, "实拍色板", 24, bold=True)
    for i, (name, rgb) in enumerate(zip(REGIONS, (FLOOR, WALL, BLACK, METAL, PAPER, GLASS, LEAF,
                                                 WOOD, ORANGE, PINE, YELLOW))):
        x = 215 + i * 157
        draw.rectangle((x, 954, x+43, 997), fill=rgb)
        label(x+55, 960, name, 18, ink, True)
        label(x+55, 987, "#%02X%02X%02X" % rgb, 16, muted)
    dest = Path(__file__).with_name("office_data") / "office_map_preview.jpg"
    dest.parent.mkdir(exist_ok=True)
    sheet.save(dest, quality=95, subsampling=0)
    print(dest)


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--measure", action="store_true", help="读取训练段复核取色区域和分位数")
    if parser.parse_args().measure:
        measure_colors()
    save_preview()
