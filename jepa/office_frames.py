"""对实拍按显示时间先分段、再选帧。仅训练段产生可供建模的拼图。"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

DATA = Path(__file__).resolve().parent / "office_data"
SOURCE = Path(r"D:\HONOR Share\Honor Share\VID_20270102_154044.mp4")
# 在等比缩小后的 432×768 图上定义中心横向、略向下的三组视窗。
WINDOWS = [(432, 446), (384, 477), (320, 502)]


def crop(portrait, scale):
    width, cy = WINDOWS[scale]
    left = (432 - width) // 2
    top = cy - 3 * width // 8
    return portrait[top:top + width * 3 // 4, left:left + width]


def extract(source):
    cv2.setNumThreads(2)
    DATA.mkdir(parents=True, exist_ok=True)
    video = cv2.VideoCapture(str(source))
    if not video.isOpened():
        raise FileNotFoundError(source)
    count, fps = int(video.get(7)), video.get(5)
    duration = count / fps
    cut = 0.8 * duration
    selected = {"train": {}, "blind": {}}
    all_times = []
    last = prev = None
    for i in range(count):
        ok, bgr = video.read()
        if not ok:
            raise IOError(f"源文件在第 {i} 帧提前结束")
        t = video.get(cv2.CAP_PROP_POS_MSEC) / 1000
        if all_times and t <= all_times[-1]:
            raise ValueError("时间戳没有严格递增，停止抽帧")
        all_times.append(t)
        part = "train" if t < cut else "blind"
        if part != last:
            prev = None
            last = part
        elapsed = t if part == "train" else t - cut
        bucket = int(elapsed * 8)
        portrait = cv2.resize(bgr, (432, 768), interpolation=cv2.INTER_AREA)
        gray = cv2.cvtColor(crop(portrait, 0), cv2.COLOR_BGR2GRAY)
        sharp = float(cv2.Laplacian(gray, cv2.CV_32F).var())
        small = cv2.resize(gray, (96, 72), interpolation=cv2.INTER_AREA)
        diff = float(cv2.absdiff(small, prev).mean()) if prev is not None else 0.
        prev = small
        # 对运动奖励封顶，避免追逐快速摇摄。窗内清晰度优先，整窗模糊仍保留最佳帧。
        score = np.log1p(sharp) + 0.32 * np.log1p(min(diff, 12.0))
        pool = selected[part]
        if bucket not in pool or score > pool[bucket][0]:
            pool[bucket] = (score, i, t, sharp, diff, portrait)
    video.release()
    split = int(np.searchsorted(all_times, cut))
    stats = dict(frames=count, fps=fps, duration=duration, cut=cut, first_blind=split,
                 train_end=all_times[split-1], blind_start=all_times[split])
    for part, pool in selected.items():
        _, ids, times, sharp, diffs, images = zip(*pool.values())
        np.savez(DATA / f"{part}_frames.npz", frame=ids, time=times, sharp=sharp,
                 diff=diffs, portrait=np.stack(images)[..., ::-1].copy())
        stats[part] = dict(count=len(ids), first=ids[0], last=ids[-1],
                           start=times[0], end=times[-1], max_gap=float(np.diff(times).max()),
                           sharp_median=float(np.median(sharp)), diff_median=float(np.median(diffs)))
        if part == "train":
            cells = []
            for k in np.linspace(0, len(ids)-1, 30).round().astype(int):
                cell = cv2.resize(crop(images[k], 0), (240, 180), interpolation=cv2.INTER_AREA)
                cv2.putText(cell, f"{k} / {times[k]:.2f}s", (6, 18), 0, .48, (30, 210, 255), 1, cv2.LINE_AA)
                cells.append(cell)
            cv2.imwrite(str(DATA / "train_sheet.jpg"), np.vstack(
                [np.hstack(cells[i:i+5]) for i in range(0, 30, 5)]))
    (DATA / "split.json").write_text(json.dumps(stats, indent=2), encoding="utf-8")
    print(stats)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=SOURCE)
    extract(parser.parse_args().source)
