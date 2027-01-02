"""采集公司仿真动作，以及只来自实拍训练段的视觉转移。"""
import math
import json

import cv2
import numpy as np

from office_frames import DATA
from office_labels import clearances
from office_sim import OfficeCompanySim


def camera(rgb, rng):
    """缩放到世界模型输入分辨率，模拟机载前摄色偏、曝光、运动拖影和 JPEG。"""
    x = cv2.resize(rgb, (64, 64), interpolation=cv2.INTER_AREA)
    if rng.random() < .88:
        gain = rng.uniform(.88, 1.12, (1, 1, 3)).astype(np.float32)
        x = np.clip((x.astype(np.float32)-128)*rng.uniform(.85, 1.15)*gain + rng.uniform(111, 145), 0, 255).astype(np.uint8)
        if rng.random() < .36:
            kernel = np.zeros((3, 3), np.float32)
            kernel[1] = 1/3
            x = cv2.filter2D(x, -1, kernel if rng.random() < .8 else kernel.T)
        ok, buf = cv2.imencode(".jpg", x[..., ::-1], [cv2.IMWRITE_JPEG_QUALITY, int(rng.integers(20, 56))])
        if ok:
            x = cv2.imdecode(buf, cv2.IMREAD_COLOR)[..., ::-1]
    return x


def save(name, rows):
    now, nxt, labels = zip(*rows)
    np.savez(DATA / (name + ".npz"), x=np.stack(now), y=np.stack(nxt), targets=np.array(labels, np.float32))


def collect(name, seed, episodes):
    rng = np.random.default_rng(seed)
    sim = OfficeCompanySim(img_size=64, seed=seed)
    rows = []
    for _ in range(episodes):
        obs = camera(np.uint8(sim.reset()*255), rng)
        cc = sim.get_clearances()
        for _ in range(40):
            p = rng.random()
            if p < .16:
                f, r, yaw = 0., 0., rng.uniform(-.75, .75)
            elif p < .74:
                f, r, yaw = rng.uniform(.08, .25), rng.uniform(-.07, .07), rng.uniform(-.45, .45)
            else:
                f, r, yaw = rng.uniform(-.1, .2), rng.uniform(-.22, .22), rng.uniform(-.67, .67)
            img, hit, cn = sim.step(f, r, yaw)
            nxt = camera(np.uint8(img*255), rng)
            rows.append((obs, nxt, [f/.25, r/.25, yaw/.75, float(hit), *cc, *cn]))
            obs, cc = nxt, cn
    save(name, rows)
    print(name, len(rows), "碰撞数", sum(row[2][3] for row in rows), flush=True)


def optical_action(a, b, meters):
    """由稀疏双向光流估计平移和膨胀。横移与转向难分解，固定侧移为零。"""
    a, b = [cv2.cvtColor(img, cv2.COLOR_RGB2GRAY) for img in (a, b)]
    p = cv2.goodFeaturesToTrack(a, 140, .01, 5)
    if p is None or len(p) < 10:
        return None
    q, ok, _ = cv2.calcOpticalFlowPyrLK(a, b, p, None)
    back, ok2, _ = cv2.calcOpticalFlowPyrLK(b, a, q, None)
    mask = (ok[:, 0] * ok2[:, 0] > 0) & (np.linalg.norm((p-back)[:, 0], axis=1) < 1.5)
    if mask.sum() < 10:
        return None
    m, inliers = cv2.estimateAffinePartial2D(p[mask], q[mask], ransacReprojThreshold=2.4)
    if m is None or inliers.sum() < 9 or inliers.mean() < .48:
        return None
    u, v = m @ [95.5, 71.5, 1] - [95.5, 71.5]
    zoom = math.hypot(m[0, 0], m[1, 0])
    if abs(v) > 20 or abs(u) > 53 or not .83 < zoom < 1.20:
        return None
    # 图像向左漂移对应相机向右偏航。动作是方向代理量，不作里程计。
    return [np.clip(meters * (1 - 1/zoom) / .25, -1, 1), 0., -math.atan(u / 155.) / .75]


def real():
    src = np.load(DATA / "train.npz")
    rgb, depth, clear = src["rgb"], src["depth_mm"].astype(np.float32)/1000, src["clear"]
    times, scales = src["time"], src["scale"]
    assert times.max() < json.loads((DATA / "split.json").read_text())["cut"]
    rng = np.random.default_rng(7003)
    rows, paired = [], 0
    for i, img in enumerate(rgb):
        s = int(scales[i])
        j = i + 3
        # 相邻时窗同一尺度，使用各自独立的净空伪标签。-1 表示无物理碰撞真值。
        if j < len(rgb) and scales[j] == s and 0 < times[j]-times[i] <= .25:
            act = optical_action(img, rgb[j], 2*clear[i, 1])
            if act is not None:
                paired += 1
                rows.append((camera(img, rng), camera(rgb[j], rng), [*act, -1, *clear[i], *clear[j]]))
        # 从同一张原图中截两扇视窗，收窄视窗模拟前进，中心右移模拟右偏航。
        for _ in range(3):
            x = int(rng.integers(-11, 12))
            width = int(rng.choice([128, 136, 144, 160, 168]))
            start = img[15:129, 20:172]
            roi = np.s_[72-3*width//8:72+3*width//8, 96+x-width//2:96+x+width//2]
            cc = clearances(cv2.resize(depth[i, 15:129, 20:172], (192, 144)), s)
            f = np.clip(2*cc[1]*(1-width/152), -.25, .25)
            cn = clearances(np.maximum(.03, cv2.resize(depth[i][roi], (192, 144))-f), s)
            rows.append((camera(start, rng), camera(img[roi], rng),
                         [f/.25, 0., math.atan(x/155.)/.75, -1., *cc, *cn]))
    save("world_real", rows)
    print("真实光流对", paired, "模拟动作对", len(rows)-paired, flush=True)


if __name__ == "__main__":
    cv2.setNumThreads(2)
    collect("world_sim", 7001, 384)
    collect("world_val", 7002, 32)
    real()
