"""
高速 3D 室内多房间光线投射仿真环境（用于 R7i-JEPA 世界模型预训练与闭环探索验证）
特点：
- 随机生成多房间、走廊、储物箱、柱子、门洞等室内布局（4m x 4m ~ 6m x 6m）
- 渲染 64x64 RGB 前置摄像头画面（带地板条纹纹理、墙壁明暗、距离雾化、随机光照与镜头噪声，贴近真实 R7i 前摄）
- 精确输出连续动作转移 (img_t, action_t, img_{t+1}, collision, clearance_lcr)
"""
import math
import numpy as np


class IndoorDroneSim:
    def __init__(self, img_size=64, fov_deg=72.0, seed=None):
        self.img_size = img_size
        self.fov = math.radians(fov_deg)
        self.rng = np.random.default_rng(seed)
        self.grid_res = 0.10  # 10cm/格
        self.map_w = 50       # 5.0m x 5.0m
        self.map_h = 50
        self.grid = np.zeros((self.map_h, self.map_w), dtype=np.uint8)
        self.wall_colors = None
        self.x = 2.5
        self.y = 2.5
        self.yaw = 0.0
        # 预计算每列射线的相对角度
        u = np.linspace(-0.5, 0.5, img_size, dtype=np.float32)
        self.ray_offsets = np.arctan(u * 2.0 * math.tan(self.fov * 0.5))
        self.cos_offsets = np.cos(self.ray_offsets)
        self.reset()

    def reset(self):
        """随机生成一个新的多房间/障碍物室内环境并放置无人机"""
        self.grid.fill(0)
        # 四周外墙
        self.grid[0, :] = 1
        self.grid[-1, :] = 1
        self.grid[:, 0] = 1
        self.grid[:, -1] = 1

        # 随机添加 1-2 道带门洞的隔断墙（模拟多房间/走廊探索）
        if self.rng.random() < 0.75:
            wx = int(self.rng.integers(16, 34))
            door_y = int(self.rng.integers(10, 40))
            door_w = int(self.rng.integers(7, 11))
            self.grid[:, wx] = 2
            self.grid[max(2, door_y - door_w // 2) : min(self.map_h - 2, door_y + door_w // 2), wx] = 0

        if self.rng.random() < 0.5:
            wy = int(self.rng.integers(16, 34))
            door_x = int(self.rng.integers(10, 40))
            door_w = int(self.rng.integers(7, 11))
            self.grid[wy, :] = 2
            self.grid[wy, max(2, door_x - door_w // 2) : min(self.map_w - 2, door_x + door_w // 2)] = 0

        # 随机放置 5-10 个箱子/椅子/柱子障碍物（颜色编号 3, 4, 5）
        n_obs = int(self.rng.integers(5, 11))
        for _ in range(n_obs):
            ow = int(self.rng.integers(2, 6))
            oh = int(self.rng.integers(2, 6))
            ox = int(self.rng.integers(4, self.map_w - ow - 4))
            oy = int(self.rng.integers(4, self.map_h - oh - 4))
            cid = int(self.rng.integers(3, 6))
            self.grid[oy : oy + oh, ox : ox + ow] = cid

        # 随机主题配色（模拟不同房间地毯、白墙、纸箱、黑椅、透明箱）
        self.floor_col = self.rng.uniform(0.45, 0.72, size=3).astype(np.float32)
        self.ceil_col = self.rng.uniform(0.55, 0.85, size=3).astype(np.float32)
        self.palette = {
            1: self.rng.uniform(0.60, 0.88, size=3).astype(np.float32),  # 外墙
            2: self.rng.uniform(0.50, 0.80, size=3).astype(np.float32),  # 隔墙
            3: np.array([0.65, 0.50, 0.35], dtype=np.float32) * self.rng.uniform(0.8, 1.2),  # 纸箱
            4: np.array([0.22, 0.24, 0.28], dtype=np.float32) * self.rng.uniform(0.8, 1.2),  # 椅子/深色障碍
            5: np.array([0.75, 0.80, 0.86], dtype=np.float32) * self.rng.uniform(0.85, 1.15), # 储物箱
        }

        # 找一个安全出生点（离所有障碍物 >= 0.35m）
        for _ in range(200):
            gx = int(self.rng.integers(5, self.map_w - 5))
            gy = int(self.rng.integers(5, self.map_h - 5))
            if np.all(self.grid[gy - 3 : gy + 4, gx - 3 : gx + 4] == 0):
                self.x = (gx + 0.5) * self.grid_res
                self.y = (gy + 0.5) * self.grid_res
                self.yaw = float(self.rng.uniform(-math.pi, math.pi))
                break
        return self.render()

    def _is_blocked(self, wx, wy, radius=0.18):
        """检查圆形机身 (半径 18cm) 是否碰撞"""
        r_cells = int(math.ceil(radius / self.grid_res))
        gx = int(wx / self.grid_res)
        gy = int(wy / self.grid_res)
        for dy in range(-r_cells, r_cells + 1):
            for dx in range(-r_cells, r_cells + 1):
                nx, ny = gx + dx, gy + dy
                if nx < 0 or ny < 0 or nx >= self.map_w or ny >= self.map_h:
                    return True
                if self.grid[ny, nx] > 0:
                    cx = (nx + 0.5) * self.grid_res
                    cy = (ny + 0.5) * self.grid_res
                    if math.hypot(cx - wx, cy - wy) < radius + self.grid_res * 0.5:
                        return True
        return False

    def _cast_rays(self):
        """向量化光线投射：返回每列命中距离 (m) 与物体材质编号"""
        S = self.img_size
        angles = self.yaw + self.ray_offsets
        dx = np.cos(angles)
        dy = np.sin(angles)
        max_d = 4.0
        steps = 80
        t_vals = np.linspace(0.08, max_d, steps, dtype=np.float32)[:, None]  # (steps, 1)
        rx = self.x + t_vals * dx[None, :]
        ry = self.y + t_vals * dy[None, :]
        gx = np.clip((rx / self.grid_res).astype(np.int32), 0, self.map_w - 1)
        gy = np.clip((ry / self.grid_res).astype(np.int32), 0, self.map_h - 1)
        hits = self.grid[gy, gx]  # (steps, S)
        hit_mask = hits > 0
        first_idx = np.argmax(hit_mask, axis=0)
        any_hit = np.any(hit_mask, axis=0)
        dists = np.where(any_hit, t_vals[first_idx, 0], max_d)
        mats = np.where(any_hit, hits[first_idx, np.arange(S)], 1)
        # 校正鱼眼畸变得到垂直投影深度
        perp_dists = np.maximum(0.10, dists * self.cos_offsets)
        return perp_dists, mats

    def get_clearances(self):
        """返回左、中、右三个扇区的最小安全净空距离 (归一化到 0..1，对应 0..2.0m)"""
        dists, _ = self._cast_rays()
        S = self.img_size
        l_d = float(np.percentile(dists[: S // 3], 15))
        c_d = float(np.percentile(dists[S // 3 : 2 * S // 3], 15))
        r_d = float(np.percentile(dists[2 * S // 3 :], 15))
        return np.clip(np.array([l_d, c_d, r_d], dtype=np.float32) / 2.0, 0.0, 1.0)

    def render(self, add_noise=True):
        """渲染 64x64 RGB 图像 (float32, 0..1)"""
        S = self.img_size
        dists, mats = self._cast_rays()
        img = np.zeros((S, S, 3), dtype=np.float32)
        half = S // 2
        # 天花板与地板（带距离渐变）
        y_top = np.linspace(0.85, 1.05, half, dtype=np.float32)[:, None, None]
        y_bot = np.linspace(1.05, 0.72, S - half, dtype=np.float32)[:, None, None]
        img[:half] = self.ceil_col * y_top
        img[half:] = self.floor_col * y_bot

        # 逐列画墙体/箱子/障碍物
        wall_h = (S * 0.68 / dists).astype(np.int32)
        for col in range(S):
            wh = wall_h[col]
            y0 = max(0, half - wh // 2)
            y1 = min(S, half + wh // 2)
            shade = max(0.28, min(1.0, 1.15 - dists[col] * 0.24))
            base_c = self.palette.get(int(mats[col]), self.palette[1])
            img[y0:y1, col] = base_c * shade

        if add_noise:
            # 模拟真实 R7i 摄像头亮度抖动与轻微传感噪声
            gain = float(self.rng.uniform(0.88, 1.12))
            bias = float(self.rng.uniform(-0.04, 0.04))
            noise = self.rng.normal(0.0, 0.025, size=img.shape).astype(np.float32)
            img = np.clip(img * gain + bias + noise, 0.0, 1.0)
        return img

    def step(self, df, dr, dyaw):
        """
        执行机体系动作 (df: 前进米, dr: 右移米, dyaw: 偏航弧度)
        返回 (next_img, collided, clearances_lcr)
        """
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        nx = self.x + c * df - s * dr
        ny = self.y + s * df + c * dr
        nyaw = (self.yaw + dyaw + math.pi) % (2.0 * math.pi) - math.pi

        # 沿路径插值检查碰撞
        collided = False
        for alpha in (0.33, 0.67, 1.0):
            tx = self.x + (nx - self.x) * alpha
            ty = self.y + (ny - self.y) * alpha
            if self._is_blocked(tx, ty):
                collided = True
                break

        if not collided:
            self.x, self.y = nx, ny
        self.yaw = nyaw
        return self.render(), collided, self.get_clearances()
