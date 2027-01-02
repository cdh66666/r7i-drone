"""TinyJEPA-S3 v6 的历史样本与仿真样本。此模块不读取公司手机视频。"""

import argparse
import sys
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
DATA = HERE / "office_data"
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
from sim_env import IndoorDroneSim
from train_tiny_s3_v5_zeroshot import estimate_real_floor_clearance

SEEN = ("收纳箱", "转椅脚", "纸箱", "桌腿", "行人", "垃圾桶",
        "挡板", "盆栽", "玻璃", "条纹杂物", "电源线", "抽屉柜")
UNSEEN = ("荧光绿桶", "棋盘格障碍", "紫红背包", "交叉斜杆")
EXAMS = {"184516": (0.68, "透明塑料箱"), "201314": (0.50, "空旷灰地毯"),
         "203248": (0.88, "银色转椅腿")}


def target(meters):
    """所有几何与合成标签先按米比较阈值，然后仅归一化一次。"""
    l, c, r = meters
    return np.array([l / 2, c / 2, r / 2, c < 0.42 or min(meters) < 0.30],
                    dtype=np.float32).clip(0, 1)


def shrink(rgb):
    return cv2.resize(rgb, (24, 18), interpolation=cv2.INTER_AREA).transpose(2, 0, 1)


def history():
    """固定 v5 当天已有录像，避免读取主线当前录制的文件。"""
    base = HERE.parent / "records" / "videos"
    images, labels, exams, ids = [], [], {}, {}
    videos = sorted(base.glob("jepa_onboard_s3_20270101_*.mp4"))
    videos += sorted(base.glob("jepa_real_explore_20270101_*.mp4"))
    for path in videos:
        code = path.stem[-6:]
        cap = cv2.VideoCapture(str(path))
        n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
        if n < 20:
            raise ValueError(f"无法解码历史录像 {path}")
        # 沿用 v5 的偶数帧采样和 ±2 帧窗口，最后命中的帧为回归题。
        exam = -100
        if code in EXAMS:
            exam = (int(n * EXAMS[code][0]) + 2) // 2 * 2
        for idx in range(n):
            ok, frame = cap.read()
            if not ok:
                raise ValueError(f"录像提前结束 {path}，帧号 {idx}")
            if idx % 2:
                continue
            if frame.shape[:2] == (540, 1080):
                bgr = frame[317:452, 16:268]
            elif frame.shape[:2] == (540, 720):
                bgr = frame[397:528, 532:708]
            else:
                raise ValueError(f"未知画中画尺寸 {frame.shape}")
            x = shrink(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)).astype(np.float32) / 255
            if idx == exam:
                exams[code], ids[code] = x, idx
            # v5 已见同源帧，三题只作回归检查。v6 微调仍剔除题帧及其邻域。
            if abs(idx - exam) <= 12:
                continue
            if code == "201314":
                m = [1.25, 1.35, 1.25]
            else:
                m = estimate_real_floor_clearance(bgr)
                if code == "203248" and idx >= int(n * 0.78):
                    m = np.minimum(m, [0.4, 0.22, 0.28])
            images.append(x)
            labels.append(target(m))
        cap.release()
    np.savez(DATA / "tiny_history.npz", x=np.array(images), y=np.array(labels),
             exams=np.stack([exams[k] for k in EXAMS]), ids=[ids[k] for k in EXAMS],
             videos=[p.name for p in videos])
    print(f"历史录像 {len(videos)} 段，训练帧 {len(images)} 张，回归帧号 {ids}", flush=True)


def draw_object(im, meters, rng, kind, held_out):
    """近物注入沿用 v5 的扇区和高度分布。类别通过参数显式指定，便于逐类核算。"""
    sector = int(rng.integers(4))
    dist = rng.uniform(0.14, 0.48)
    b = int(63 - (dist - 0.14) * 55)
    t = max(4, b - int(rng.integers(18, 42)))
    l = int(rng.integers(*[(0, 1), (16, 22), (36, 44), (0, 8)][sector]))
    r = int(rng.integers(*[(20, 28), (42, 48), (64, 65), (56, 64)][sector]))
    m, h = (l + r) // 2, (b + t) // 2
    sel = slice(None) if sector == 3 else sector
    meters[sel] = np.minimum(meters[sel], dist)
    patch = im[t:b, l:r]
    if held_out:
        if kind == 0:
            patch[:] = (0.15, 0.92, 0.25)
        elif kind == 1:
            yy, xx = np.mgrid[t:b, l:r]
            patch[:] = 0.1 + 0.85 * (((yy // 4 + xx // 4) % 2)[:, :, None])
        elif kind == 2:
            patch[:] = (0.78, 0.12, 0.65)
        else:
            cv2.line(im, (l, b - 1), (r - 1, t), (0.85, 0.88, 0.92), 3)
            cv2.line(im, (r - 1, b - 1), (l, t), (0.20, 0.22, 0.25), 3)
    elif kind == 0:
        alpha = rng.uniform(0.35, 0.72)
        patch[:] = (1 - alpha) * patch + alpha * rng.uniform(0.68, 0.95, 3)
        patch[:2] += 0.20
    elif kind == 1:
        col = (float(rng.choice([0.10, 0.16, 0.76, 0.88])),) * 3
        cv2.line(im, (m, t), (m, b - 9), col, 3)
        for x in np.linspace(l + 2, r - 3, 5, dtype=int):
            y = b - 2 - abs(int(x) - m) % 5
            cv2.line(im, (m, b - 9), (int(x), y), col, 2)
            cv2.circle(im, (int(x), y), 1, (0.08, 0.08, 0.08), -1)
    elif kind == 2:
        patch[:] = rng.uniform([0.55, 0.42, 0.28], [0.75, 0.58, 0.42])
        im[t:b, m - 1:m + 2] *= 0.78
    elif kind == 3:
        for x in (l + 2, r - 6):
            im[t:b, x:x + 4] = rng.uniform(0.10, 0.32, 3)
    elif kind == 4:
        pant, shoe = rng.uniform(0.08, 0.35, 3), rng.choice([0.1, 0.8])
        for x in (l, m + 1):
            w = (r - l) // 2 - 1
            im[t:b - 5, x + 2:x + w] = pant
            im[b - 5:b, x:x + w] = shoe
    elif kind == 5:
        patch[:] = rng.uniform(0.06, 0.24, 3)
        patch[:3] *= 1.65
    elif kind == 6:
        patch[:] = rng.uniform(0.72, 0.92, 3)
        cv2.rectangle(im, (l, t), (r - 1, b - 1), (0.35, 0.38, 0.42), 1)
    elif kind == 7:
        im[t:h, l:r] = rng.uniform([0.08, 0.30, 0.1], [0.25, 0.55, 0.25])
        im[h:b, l + 3:r - 3] = (0.75, 0.72, 0.68)
    elif kind == 8:
        patch[:] = 0.72 * patch + 0.28 * np.array([0.75, 0.85, 0.92])
        cv2.line(im, (l + 2, t + 2), (r - 2, b - 2), (0.95, 0.98, 1.0), 2)
    elif kind == 9:
        stripes = (np.arange(t, b) // int(rng.integers(2, 6))) % 2
        patch[:] = rng.uniform(0.05, 0.95, (2, 3))[stripes, None, :]
    elif kind == 10:
        cv2.line(im, (l, b - 1), (m, b - 6), (0.08, 0.08, 0.08), 2)
        cv2.rectangle(im, (m - 2, b - 8), (r - 1, b - 1), (0.78, 0.78, 0.8), -1)
    elif kind == 11:
        patch[:] = rng.uniform(0.36, 0.69, 3)
        im[h:h + 1, l:r] *= 0.3
        for y in (t + 3, h + 3):
            im[y:y + 2, m - 4:m + 4] = 0.2
    else:
        raise ValueError("未登记的障碍物类别")


def simulate(mode, n):
    """输出 24×18 RGB、归一化标签和每帧注入的类别编号。"""
    held_out = mode == "unseen"
    seed = {"indoor": 614, "office": 729, "unseen": 810}[mode]
    if mode == "office":
        from office_sim import OfficeCompanySim
        sim = OfficeCompanySim(img_size=64, seed=seed)
    else:
        sim = IndoorDroneSim(img_size=64, seed=seed)
    rng = np.random.default_rng(seed + 100)
    x, y = np.empty((n, 3, 18, 24), np.float32), np.empty((n, 4), np.float32)
    kinds = np.full(n, -1, dtype=np.int8)
    injected = 0
    for i in range(n):
        if i % 24 == 0:
            im = sim.reset()
            clear = sim.get_clearances()
        else:
            im, _, clear = sim.step(rng.uniform(0.04, 0.20), 0., rng.uniform(-0.92, 0.92))
        meters = np.asarray(clear, np.float32) * 2
        if rng.random() < 0.35:
            im = (im * rng.uniform(0.75, 1.25, (1, 1, 3))).astype(np.float32).clip(0, 1)
        if held_out or rng.random() < 0.49:
            kind = injected % len(UNSEEN if held_out else SEEN)
            kinds[i] = kind
            draw_object(im, meters, rng, kind, held_out)
            injected += 1
        im += rng.normal(0, 0.022, im.shape).astype(np.float32)
        x[i] = shrink(im.clip(0, 1))
        y[i] = target(meters)
    print(f"{mode} 共 {n} 帧，注入 {injected} 次", flush=True)
    if held_out:
        return x, y, kinds
    np.savez(DATA / f"tiny_{mode}.npz", x=x, y=y, kinds=kinds)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", choices=["history", "indoor", "office", "all"], default="all", nargs="?")
    src = parser.parse_args().source
    cv2.setNumThreads(1)
    DATA.mkdir(exist_ok=True)
    if src in ("all", "history"):
        history()
    if src in ("all", "indoor"):
        simulate("indoor", 12000)
    if src in ("all", "office"):
        simulate("office", 8000)
