"""训练段锚点校准、逐帧伪深度、地面抑制和左右净空。评估段只读固定标尺。"""
import argparse
import json

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from office_frames import DATA, WINDOWS, crop
from office_teacher import TOP

# 对训练段人工量取宽度，米值为物品常见尺寸假设，绝非测距真值。
# 时间窗序号、中心坐标、像素宽、假定实宽（米）。坐标相对教师的 432 正方形。
ANCHORS = [(0, 294, 245, 39, .066), (57, 70, 78, 140, .46),
           (185, 365, 293, 71, .24), (313, 264, 87, 146, .80),
           (370, 266, 71, 101, .46), (342, 130, 300, 175, .33)]


def calibrate(mm):
    ratios = []
    for k, x, y, width, meters in ANCHORS:
        region = mm[k, :, y-5:y+5, x-7:x+7]
        z = np.median(region.mean(0)) / 1000
        ratios.append(float(440 * meters / (width * z)))
    result = dict(scale=float(np.median(ratios)), ratios=ratios)
    (DATA / "calibration.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    return result["scale"]


def clearances(depth, scale):
    """用近水平法向与深度梯度剔除疑似地面，避免将脚下地毯直接当成前方障碍。"""
    w, cy = WINDOWS[scale]
    z = cv2.GaussianBlur(depth, (5, 5), 1.5)
    dz_y, dz_x = np.gradient(z)
    y = np.arange(144, dtype=np.float32)[:, None]
    x = np.arange(192, dtype=np.float32)[None, :]
    f = 440 * 192 / w
    nx, ny = -dz_x * f, -dz_y * f
    nz = z + dz_x * (x - 95.5) + dz_y * (y - 71.5 + (cy - 384) * 192 / w)
    floor = (y > 54) & (ny > .74 * np.sqrt(nx**2 + ny**2 + nz**2))
    floor = cv2.morphologyEx(floor.astype("uint8"), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    # 仅统计前方带。每列有效点的下五分位近似最近竖面，随后按仿真口径聚合。
    band = np.where(floor[31:117], np.inf, depth[31:117])
    n = np.isfinite(band).sum(axis=0)
    near = np.sort(band, axis=0)[n // 5, np.arange(192)]
    # 全是疑似地面的列采用上部观测，避免以缺失值给出完全畅通的标签。
    near = np.where(n < 8, np.median(depth[31:55], axis=0), near)
    return np.clip(np.percentile(near.reshape(3, 64), 15, axis=1) / 2., 0, 1).astype(np.float32)


def preview(rows):
    im = Image.new("RGB", (1200, 88 + len(rows) * 197 + 41), "#101c2b")
    pen = ImageDraw.Draw(im)
    fonts = {sz: ImageFont.truetype("C:/Windows/Fonts/msyh.ttc", sz) for sz in (16, 18, 21, 29)}
    pen.text((30, 12), "R7i   /   公司实拍 · 伪深度与净空核验", font=fonts[29], fill="#f3f6fb")
    pen.text((30, 57), "标准裁切   4∶3", font=fonts[16], fill="#a2bacb")
    pen.text((300, 57), "伪深度   暖近冷远   0 – 3 m", font=fonts[16], fill="#a2bacb")
    pen.text((587, 57), "三扇区净空   0 – 2 m", font=fonts[16], fill="#a2bacb")
    pen.text((981, 57), "训练时间 / 风险标签", font=fonts[16], fill="#a2bacb")
    for j, (rgb, depth, clr, risk, t) in enumerate(rows):
        y = 89 + j*197
        heat = cv2.applyColorMap(np.uint8(255 * np.clip(1 - depth / 3, 0, 1)), cv2.COLORMAP_TURBO)
        im.paste(Image.fromarray(rgb).resize((240, 180)), (30, y))
        im.paste(Image.fromarray(heat[..., ::-1]).resize((240, 180)), (300, y))
        for col in (380, 460):
            for yy in range(y+4, y+178, 9):
                pen.line((col, yy, col, yy+3), fill="white")
        for k, val in enumerate(clr):
            h = y + 22 + k*52
            color = "#fa785f" if val*2 < (.42 if k == 1 else .30) else "#54d6cc"
            pen.text((588, h), "LCR"[k], font=fonts[21], fill="white")
            pen.rounded_rectangle((622, h+8, 842, h+21), 6, fill="#28394f")
            pen.rounded_rectangle((622, h+8, 622 + int(220*val), h+21), 6, fill=color)
            pen.text((862, h), f"{val*2:.2f} m", font=fonts[18], fill="white")
        pen.text((988, y+45), f"{t:05.2f} s", font=fonts[21], fill="#d1dcea")
        pen.text((988, y+89), "有碰撞风险" if risk else "未触发阈值", font=fonts[21],
                 fill="#fa785f" if risk else "#54d6cc")
    pen.text((30, im.height-37), "单目估计，仅作训练参考。中间不足 42 cm 或任一侧不足 30 cm 触发风险。", font=fonts[16], fill="#a2bacb")
    im.save(DATA / "office_depth_preview.jpg", quality=94)


def label(part):
    src = np.load(DATA / f"{part}_frames.npz")
    teacher = np.load(DATA / f"{part}_teacher.npz")
    ids, times, images, mm = src["frame"], src["time"], src["portrait"], teacher["mm"]
    assert np.array_equal(teacher["frame"], ids) and mm.min() > 0 and mm.max() <= 20000
    cut = json.loads((DATA / "split.json").read_text())["cut"]
    assert (times < cut).all() if part == "train" else (times >= cut).all()
    factor = calibrate(mm) if part == "train" else json.loads((DATA / "calibration.json").read_text())["scale"]
    n_scales = len(WINDOWS) if part == "train" else 1
    rows, errors = [], []
    for i, full in enumerate(images):
        for s, (width, cy) in enumerate(WINDOWS[:n_scales]):
            top = cy - 3 * width // 8 - TOP
            left = (432-width)//2
            z = mm[i, :, top:top+3*width//4, left:left+width]
            d = np.stack([cv2.resize(m, (192, 144), interpolation=cv2.INTER_AREA) for m in z])
            d = d.astype(np.float32) * np.float32(factor / 1000)
            depth = d.mean(0)
            rgb = cv2.resize(crop(full, s), (192, 144), interpolation=cv2.INTER_AREA)
            clear = clearances(depth, s)
            risk = float(clear[1] < .21 or min(clear) < .15)
            errors.extend(abs(clearances(d[0], s) - clearances(d[1], s)) * 200)
            rows.append((rgb, depth, clear, risk, times[i], ids[i], s))
    rgb, depth, clear, risk, t, frame, scale = map(np.asarray, zip(*rows))
    np.savez(DATA / f"{part}.npz", rgb=rgb, depth_mm=np.rint(depth * 1000).astype(np.uint16),
             clear=clear, risk=risk.astype(np.float32), time=t, frame=frame, scale=scale)
    stats = dict(samples=len(rows), positive=int(risk.sum()), factor=factor,
                 flip_delta_cm=np.percentile(errors, (50, 90, 95)).tolist(),
                 clear_quantiles_cm=np.percentile(clear*200, (0, 10, 50, 90, 100)).tolist())
    print(part, stats)
    (DATA / f"{part}_labels.json").write_text(json.dumps(stats, indent=2), encoding="utf-8")
    if part == "train":
        closest = int(np.argmin(clear[::n_scales, 1]))
        preview([rows[k*n_scales][:5] for k in sorted([28, 57, closest, 228, 313, 385])])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("part", choices=["train", "blind"])
    label(parser.parse_args().part)
