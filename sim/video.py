"""从两版固件的离线仿真记录合成同屏视频。仓库根目录运行 python sim/video.py。"""

from functools import lru_cache
import json
import math
import os
from pathlib import Path
import subprocess
import time

import imageio_ffmpeg
import numpy as np
from PIL import Image, ImageDraw, ImageFont


ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "records/sysid_v8"
RESULTS = ROOT / "sim/results.json"
OUTPUT = ROOT / "records/videos/v73_vs_v80_sysid_sim_compare.mp4"
FONT = Path(os.environ.get("WINDIR", "C:/Windows")) / "Fonts"
SIZE, FPS, DURATION = (1600, 900), 30, 54
BG, PANEL, SURFACE, LINE = "#07111c", "#0e1e2e", "#10263a", "#243b50"
TEXT, DIM, LOW = "#edf6ff", "#afc4d6", "#819caf"
OLD, NEW, PITCH, ALERT = "#ffb65e", "#54ebcb", "#b3b0ff", "#ff8277"
TEMPS = ((0, "断角桨悬停"), (10, "四向与急停"), (26, "突风与好桨"), (38, "量化复核"))
VERSIONS = (("V7.3", "原控制器", OLD), ("V8.0", "系统辨识优化", NEW))
T0 = (10., 14., 18., 22.)


@lru_cache(None)
def font(size, weight):
    name = {"b": "msyhbd.ttc", "r": "msyh.ttc", "n": "bahnschrift.ttf"}[weight]
    return ImageFont.truetype(str(FONT / name), size)


def label(d, xy, s, size=20, color=TEXT, weight="r", anchor="lm"):
    d.text(xy, s, color, font=font(size, weight), anchor=anchor)


def line(d, start, end, ink=LINE, width=1):
    d.line((start, end), ink, width)


def panel(d, box, color=PANEL, r=14):
    d.rounded_rectangle(box, radius=r, fill=color)


def waveform(im, x, y, w, h, curves, highlight=False):
    """曲线局部二倍采样抗锯齿，纵坐标传入 0 至 1 的归一化高度。"""
    layer = Image.new("RGBA", (w * 2, h * 2))
    d = ImageDraw.Draw(layer)
    for xs, ys, color in curves:
        pts = np.stack([xs * (2 * w - 1), (1. - ys) * (2 * h - 1)], axis=1)
        coords = pts.ravel().tolist()
        if len(coords) >= 4:
            if highlight:
                d.polygon([*coords, coords[-2], 2 * h, coords[0], 2 * h], color + "31")
            d.line(coords, color, width=5, joint="curve")
    thumb = layer.resize((w, h), Image.Resampling.BILINEAR)
    im.paste(thumb, (x, y), thumb)


def drone(roll, pitch, yaw, motors, color, broken):
    """正交投影机体。机头朝前，滚转向右为正，俯仰抬头为正，几何仅作示意。"""
    im = Image.new("RGBA", (888, 496))
    d = ImageDraw.Draw(im)
    r, p = math.radians(roll), math.radians(pitch)
    cr, sr, cp, sp = math.cos(r), math.sin(r), math.cos(p), math.sin(p)
    az = math.radians(15-yaw)
    cs, sn = math.cos(az), math.sin(az)

    def project(x, y, z):
        # 世界平面采用右、前轴，视角略偏左后，避免前后两对桨盘完全重合。
        x, z = cr*x + sr*z, cr*z - sr*x
        y, z = cp*y - sp*z, cp*z + sp*y
        return (444 + 2*(cs*x - sn*y), 248 - 2*(.47*(sn*x + cs*y) + .883*z))

    def plate(shape, z, dz, top, side, rim=None):
        low = [project(x, y, z) for x, y in shape]
        high = [project(x, y, z + dz) for x, y in shape]
        for j in range(len(shape)):
            d.polygon((low[j-1], low[j], high[j], high[j-1]), side)
        d.polygon(high, top, rim, width=2)

    def circle(x, y, radius):
        return [(x + a*radius, y + b*radius) for a, b in RING]

    def body(w, length, f=7):
        return [(-w+f, length), (w-f, length), (w, length-f), (w, -length+f),
                (w-f, -length), (-w+f, -length), (-w, -length+f), (-w, length-f)]

    hubs = ((-90, 82), (90, 82), (-90, -82), (90, -82))
    for x, y in hubs:
        plate(circle(x, y, 16), -23, 8, "#2a4051", "#132433")
        plate([(x+a, y+b) for a, b in body(12, 11, 4)], -18, 13, "#4d6274", "#2c4559")
        vx, vy = -y*.125, x*.125
        arm = [(x + vx, y + vy), (x - vx, y - vy), (-vx, -vy), (vx, vy)]
        plate(arm, -8, 12, "#899fae", "#3d556a", "#c3d6dd")
        d.line((project(0, 0, 4), project(x, y, 4)), "#354c60", width=8)
        d.line((project(x*.58, y*.58, 5), project(x*.77, y*.77, 5)), color, width=5)
    for i, (x, y) in enumerate(hubs):
        ink = ALERT if broken and i == 0 else color
        plate(circle(x, y, 19), -10, 16, "#354e62", "#182b3b", "#91aabc")
        plate(circle(x, y, 16), 6, 10, "#637c90", "#445a70")
        plate(circle(x, y, 17), 16, 3, "#273f53", ink)
        plate(circle(x, y, 9), 19, 5, "#bacddc", "#1e3446")
    plate(body(38, 55, 14), -19, 15, "#637687", "#263e50", "#6e899e")
    plate(body(42, 47, 16), -4, 14, "#cadce5", "#516a7e", "#e5f1f5")
    plate(body(31, 43), 10, 18, "#425972", "#24394c", "#889fae")
    plate(body(32, 15, 2), 25, 5, "#1c3145", "#142839")
    for y in (-31, -24):
        d.line((project(-20, y, 28), project(20, y, 28)), "#182c3d", width=4)
    d.polygon([project(x, y, 31) for x, y in ((-13, -7), (0, 12), (13, -7), (0, -1))], color)
    for i, (x, y) in enumerate(hubs):
        rim = ALERT if broken and i == 0 else color
        disk = [project(a, b, 24) for a, b in circle(x, y, 65)]
        # 不把电调指令当作转速。运转时绘制半透明扫掠面，停转时显示静止桨。
        if motors[i] > 0:
            layer = Image.new("RGBA", im.size)
            rotor = ImageDraw.Draw(layer)
            rotor.polygon(disk, fill=rim+"21", outline=rim+"af", width=3)
            for size in (43, 58):
                ring = [project(a, b, 24) for a, b in circle(x, y, size)]
                rotor.line(ring+[ring[0]], rim+"55", width=2)
            box = layer.getbbox()
            im.alpha_composite(layer, source=box, dest=box[:2])
        else:
            vane = [(-65, 0), (-51, -7), (-7, -3), (63, -5), (54, 6), (0, 5)]
            d.polygon([project(x+a, y+b, 24) for a, b in vane], "#aec0cc")
        plate(circle(x, y, 8), 24, 6, "#d6e6ed", "#506275")
        if broken and i == 0:
            px, py = project(x, y, 24)
            label(d, (px-45, py), "M0", 32, ALERT, "b", "rm")
    return im.resize((444, 248), Image.Resampling.LANCZOS)


RING = [(math.cos(i*math.pi/24), math.sin(i*math.pi/24)) for i in range(48)]


def header(im, t):
    d = ImageDraw.Draw(im)
    label(d, (37, 42), "R7i", 39, TEXT, "n")
    line(d, (115, 24), (115, 61), LINE, 2)
    label(d, (135, 41), "飞控同屏对比", 30, TEXT, "b")
    panel(d, (339, 23, 450, 61), SURFACE, 8)
    label(d, (394, 41), "离线仿真", 20, DIM, "b", "mm")
    for i, (start, name) in enumerate(TEMPS):
        end = TEMPS[i+1][0] if i < 3 else DURATION
        active = start <= t < end
        x = 666 + 227*i
        label(d, (x, 41), f"0{i+1}", 23, NEW if active else LOW, "n")
        label(d, (x+40, 41), name, 22, TEXT if active else LOW, "b")
        line(d, (x, 72), (x+209, 72), LINE, 3)
        if t > start:
            line(d, (x, 72), (x+int(209*min(1., (t-start)/(end-start))), 72), NEW, 3)


def scene(t):
    if t < 10:
        return "断角桨  /  起飞与定高", "零杆悬停", "滚转频谱取最近 4 秒，着色区为 2.2–2.8 赫兹"
    if t < 26:
        k = int((t-10)//4)
        key = ["W  前进", "D  右移", "S  后退", "A  左移"][k]
        return "断角桨  /  四向机动", key if t < T0[k]+2 else "松键急停", "波形底色为按键时段，轨迹圆点标出松键位置"
    if t < 32:
        return "断角桨  /  抗风恢复", "向右突风" if t < 26.6 else "风停恢复", "向右施加 0.6 秒突风，十字标记受扰前位置"
    return "好桨  /  独立重飞", "零杆悬停", "切换到独立好桨试验，展示起飞后第 4–10 秒"


def read_trace(name, min_time):
    path = DATA / name
    a = np.atleast_1d(np.genfromtxt(path, delimiter=",", names=True, encoding="utf-8-sig"))
    columns = "t x y z vx vy ax ay roll pitch trueR trueP yaw m0 m1 m2 m3".split()
    trace = {key: a[key] for key in columns}
    if not all(np.isfinite(v).all() for v in trace.values()):
        raise ValueError(f"{name} 包含无效遥测")
    ts = trace["t"]
    if ts[-1] < min_time - .011 or not np.allclose(ts, np.arange(len(a))*.01, atol=.0001, rtol=0):
        raise ValueError(f"{name} 未覆盖完整试验时间或采样率不符")
    trace["speed"] = np.hypot(trace["vx"], trace["vy"])
    return trace


def at(trace, t):
    return max(0, int(np.searchsorted(trace["t"], t + .00001, side="right"))-1)


def axis_range(val):
    return next((e * 10**k for k in range(-3, 5) for e in (1, 1.5, 2, 3, 4, 5, 6, 8)
                 if val <= e * 10**k), val)


def path_bounds(pair, begin, end):
    # 两版同时使用同一物理比例。每次试验各自以受令/受扰前位置为零点。
    points = []
    for a in pair:
        k = at(a, begin)
        xy = np.array([a["y"], a["x"]])
        points.append(xy[:, k:at(a, end)+1] - xy[:, k:k+1])
    all_xy = np.hstack(points)
    lo, hi = all_xy.min(axis=1), all_xy.max(axis=1)
    return (lo+hi)/2, axis_range(max(.04, (hi-lo).max()/3.4))


def spectrum(a, t):
    # 截至当前帧取等时间步长的 400 点，汉宁窗单边幅值谱，零填充仅细化绘图横轴。
    ts = t - np.arange(399, -1, -1)*.01
    signal = np.interp(ts, a["t"], a["roll"])
    win = np.hanning(len(signal))
    amp = np.abs(np.fft.rfft((signal-signal.mean())*win, 2000)) * (2/win.sum())
    freq = np.fft.rfftfreq(2000, .01)
    return freq[:121], amp[:121]


def draw_spectrum(im, x, a, t, lim, ink):
    d = ImageDraw.Draw(im)
    label(d, (x, 190), "滚转频谱", 19, TEXT, "b")
    label(d, (x+234, 190), "幅值 / 度", 16, DIM, "r", "rm")
    w, y, h = 231, 239, 146
    d.rectangle((x+w*2.2/6, y, x+w*2.8/6, y+h), "#314357")
    for i in range(4):
        j = y+h*i/3
        line(d, (x, j), (x+w, j))
    label(d, (x, y-14), f"{lim:g}°", 16, DIM, "n")
    label(d, (x+int(w*2.5/6), y-14), "2.5", 17, ink, "n", "mm")
    for f in (0, 2, 4, 6):
        label(d, (x+int(w*f/6), y+h+20), str(f), 17, DIM, "n", "mm")
    label(d, (x+int(w*.5), 427), "频率 / 赫兹", 16, DIM, "r", "mm")
    if t < 4:
        panel(d, (x+29, 287, x+201, 332), PANEL)
        label(d, (x+115, 309), f"采样中  {t:.1f} / 4 秒", 17, DIM, "r", "mm")
    else:
        f, amp = spectrum(a, t)
        waveform(im, x, y, w, h, [(f/6, amp/lim, ink)], True)


def draw_path(im, x, a, t, k, bounds, ink):
    d = ImageDraw.Draw(im)
    center, grid = bounds
    label(d, (x, 190), "俯视轨迹", 19, TEXT, "b")
    label(d, (x+234, 190), f"每格 {grid:g} 米", 16, DIM, "r", "rm")
    ox, oy, unit = x+117, 313, 46
    for i in range(-2, 3):
        line(d, (ox+i*unit, oy-2*unit), (ox+i*unit, oy+2*unit))
        line(d, (ox-2*unit, oy+i*unit), (ox+2*unit, oy+i*unit))
    label(d, (ox, 427), "上方为前，右侧为右", 16, DIM, "r", "mm")
    start = at(a, 10 if t < 26 else 26)
    u = ox + (a["y"][start:k+1] - a["y"][start] - center[0])*unit/grid
    v = oy - (a["x"][start:k+1] - a["x"][start] - center[1])*unit/grid
    if u.size > 1:
        waveform(im, ox-100, oy-100, 200, 200,
                 [((u-ox+100)/200, (oy-v+100)/200, ink)])
    for off in (-1, 1):
        line(d, (u[0]-5, v[0]+off*5), (u[0]+5, v[0]-off*5), TEXT, 2)
    if t < 26:
        for stamp in T0:
            if t >= stamp+2:
                j = at(a, stamp+2)-start
                d.ellipse((u[j]-4, v[j]-4, u[j]+4, v[j]+4), BG, TEXT, width=2)
    cx, cy = u[-1], v[-1]
    az = math.radians(a["yaw"][k])
    cs, sn = math.cos(az), math.sin(az)
    d.polygon([(cx + cs*x - sn*y, cy + sn*x + cs*y)
               for x, y in [(0, -10), (8, 7), (0, 4), (-8, 7)]], ink, TEXT)


def plot_series(im, x, y, a, t, k, specs, lo, hi, label_y):
    d = ImageDraw.Draw(im)
    x += 54
    w, h = 418, 72
    for on, off in [*((ts, ts+2) for ts in T0), (26., 26.6)]:
        if on <= t and t-5 < off:
            left = x+max(0, w*(1+(on-t)/5))
            right = x+min(w, w*(1+(off-t)/5))
            d.rectangle((left, y, right, y+h), "#1c374a" if on < 26. else "#482d37")
    for j, s in enumerate((hi, (hi+lo)/2, lo)):
        row = y+j*h//2
        label(d, (x-8, row), f"{s:g}", 16, DIM, "n", "rm")
        line(d, (x, row), (x+w, row), LINE if s else "#48637a")
    for i in range(6):
        xx = x+i*w/5
        line(d, (xx, y), (xx, y+h))
        if label_y:
            label(d, (xx, y+h+17), f"{i-5}" if i < 5 else "0", 15, DIM, "n", "mm")
    for edge in (10., 12., 14., 16., 18., 20., 22., 24., 26., 26.6):
        if t-5 < edge <= t:
            xx = x+w*(1+(edge-t)/5)
            line(d, (xx, y), (xx, y+h), "#567386", 2)
    sl = slice(at(a, max(0., t-5)), k+1)
    xx = 1+(a["t"][sl]-t)/5
    waveform(im, x, y, w, h, [(xx, (a[name][sl]-lo)/(hi-lo), c) for name, c in specs])
    for name, c in specs:
        row = y+h*(hi-a[name][k])/(hi-lo)
        d.ellipse((x+w-3, row-3, x+w+3, row+3), c)


def motors_chart(d, x, motors, ink, broken):
    label(d, (x, 571), "电机输出", 19, TEXT, "b")
    label(d, (x+180, 571), "千分比", 16, DIM, "r", "rm")
    for i, m in enumerate(motors):
        y = 613+i*53
        c = ALERT if broken and not i else ink
        label(d, (x, y), f"M{i}", 19, c, "n")
        label(d, (x+179, y), f"{m:.0f}", 20, TEXT, "n", "rm")
        panel(d, (x, y+16, x+178, y+24), LINE, 4)
        if m > 0:
            panel(d, (x, y+16, x+round(.178*m), y+24), c, 4)
        line(d, (x+89, y+14), (x+89, y+26), DIM)


def maneuver(a, t, k):
    """沿指令方向计时、测距。只有连续三帧达门槛才披露起步时间。"""
    direction = int((t-10)//4)
    on = at(a, T0[direction])
    off = on+200
    axis = "xyxy"[direction]
    sign = 1 if direction < 2 else -1
    acc = a["a"+axis]
    delta = sign*(acc[on:min(k+1, off)]-acc[on-5:on].mean())
    hits = np.flatnonzero(np.convolve((delta >= .2).astype(int), np.ones(3), "valid") == 3)
    start = f"{hits[0]*10} 毫秒" if len(hits) else ("计时中" if k < off else "未检出")
    if k < off:
        return f"本次起步   {start}"
    pos = a[axis]
    dist = max(sign*(pos[off:k+1]-pos[off]))*100
    return f"本次起步   {start}      最远前冲   {dist:.1f} 厘米"


def draw_frame(im, x, i, a, t, broken, bounds, scales):
    d = ImageDraw.Draw(im)
    title, description, ink = VERSIONS[i]
    k = at(a, t)
    motors = [a[f"m{j}"][k] for j in range(4)]
    panel(d, (x, 108, x+7, 139), ink, 3)
    label(d, (x+21, 125), title, 32, ink, "b")
    label(d, (x+121, 125), description, 21, DIM, "r")
    if t < 10:
        delta = motors[0]-sum(motors[1:])/3
        info = f"左前相对其余三路均值   {delta:+.0f}‰"
    elif t < 26:
        info = maneuver(a, t, k)
    else:
        info = f"受扰后侧移   {(a['y'][k]-a['y'][at(a, 26)])*100:+.1f} 厘米"
    label(d, (x+735, 124), info, 19, TEXT, "r", "rm")
    panel(d, (x, 157, x+740, 528))
    line(d, (x+466, 178), (x+466, 428))
    line(d, (x+21, 447), (x+719, 447))
    for j in range(-4, 5):
        line(d, (x+231+j*30, 294), (x+231+j*54, 422), "#1b3348")
    for h in (294, 308, 327, 352, 383, 422):
        line(d, (x+21, h), (x+447, h), "#1b3348")
    alt = a["z"][k]
    center = 334-int(112*min(max(alt, 0.), .61))
    d.ellipse((x+102, 359, x+363, 394), "#0c1927")
    line(d, (x+232, center), (x+232, 377), "#446078", 1)
    d.ellipse((x+228, 373, x+236, 381), ink)
    quad = drone(a["trueR"][k], a["trueP"][k], a["yaw"][k], motors, ink, broken)
    im.paste(quad, (x+10, center-124), quad)
    label(d, (x+230, 421), "真值姿态投影", 17, DIM, "r", "mm")
    if 26 <= t < 26.6:
        for j in range(3):
            y = 226+j*17
            line(d, (x+14, y), (x+50, y), ALERT, 3)
            d.polygon([(x+50, y-6), (x+59, y), (x+50, y+6)], ALERT)
    if t < 10:
        draw_spectrum(im, x+488, a, t, scales["spectrum"], ink)
    else:
        draw_path(im, x+488, a, t, k, bounds[0 if t < 26 else 1], ink)
    fields = [("滚转估计", f"{a['roll'][k]:+.2f}°", ink), ("俯仰估计", f"{a['pitch'][k]:+.2f}°", PITCH),
              ("高度 / 米", f"{alt:.2f}", TEXT), ("速度 / 米每秒", f"{a['speed'][k]:.3f}", TEXT)]
    for j, (name, val, c) in enumerate(fields):
        cx = x+23+j*183
        label(d, (cx, 468), name, 16, DIM)
        label(d, (cx, 503), val, 32, c, "n")
        if j:
            line(d, (cx-22, 465), (cx-22, 510))
    panel(d, (x, 545, x+740, 818))
    line(d, (x+500, 563), (x+500, 800))
    motors_chart(d, x+535, motors, ink, broken)
    label(d, (x+22, 571), "姿态估计 / 度", 19, TEXT, "b")
    for col, offset, name in ((ink, 324, "滚转"), (PITCH, 409, "俯仰")):
        line(d, (x+offset, 571), (x+offset+15, 571), col, 3)
        label(d, (x+offset+22, 571), name, 16, col)
    lim = scales["att"]
    plot_series(im, x, 598, a, t, k, [("roll", ink), ("pitch", PITCH)], -lim, lim, False)
    label(d, (x+22, 692), "水平速度 / 米每秒", 18, TEXT, "b")
    label(d, (x+471, 692), "相对时间 / 秒", 16, DIM, "r", "rm")
    plot_series(im, x, 715, a, t, k, [("speed", ink)], 0., scales["speed"], True)


def scales_for(pair, t0, t1):
    sub = [slice(at(a, t0), at(a, t1)+1) for a in pair]
    att = max(np.abs(a[c][part]).max() for a, part in zip(pair, sub) for c in ("roll", "pitch"))
    vel = max(a["speed"][part].max() for a, part in zip(pair, sub))
    freq = max(spectrum(a, i/FPS)[1].max() for a in pair for i in range(4*FPS, 10*FPS))
    return {"att": axis_range(att*1.04), "speed": axis_range(vel*1.04), "spectrum": axis_range(freq*1.05)}


def table(d, x, y, w, title, columns, rows, colors, row_h=53, size=22):
    panel(d, (x, y, x+w, y+115+row_h*len(rows)))
    label(d, (x+27, y+34), title, size+3, TEXT, "b")
    offsets = [x+int(w*f) for f in ([.69, .94] if len(columns) == 2 else [.55, .75, .94])]
    line(d, (x+26, y+62), (x+w-26, y+62))
    label(d, (x+27, y+85), "指标", size-3, DIM)
    for name, col, xx in zip(columns, colors, offsets):
        label(d, (xx, y+85), name, size-3, col, "b", "rm")
    for j, (name, *vals) in enumerate(rows):
        yy = y+106+row_h*j
        if j % 2 == 0:
            panel(d, (x+13, yy, x+w-13, yy+row_h), SURFACE, 6)
        label(d, (x+27, yy+row_h//2), name, size, TEXT)
        for s, col, xx in zip(vals, colors, offsets):
            label(d, (xx, yy+row_h//2+1), s, size+4, col, "n", "rm")


def report(im, stats, part):
    d = ImageDraw.Draw(im)
    if part == 1:
        label(d, (76, 142), "复现核对", 38, TEXT, "b")
        label(d, (280, 144), "断角桨飞行记录与原版控制器仿真", 25, DIM)
        items = [("悬停滚转标准差 / 度", "r", 3), ("悬停俯仰标准差 / 度", "p", 3),
                 ("滚转跟踪滞后 / 毫秒", "rlag", 0), ("俯仰跟踪滞后 / 毫秒", "plag", 0),
                 ("滚转带内峰位 / 赫兹", "hz", 2), ("左前电机偏置 / 千分比", "bias", 1),
                 ("手飞速度中位数 / 米每秒", "speed", 3)]
        rows = []
        for name, key, n in items:
            a, b = stats["real"][key], stats["replay73"][key]
            rows.append((name, f"{a:.{n}f}", f"{b:.{n}f}", f"{b-a:+.{n}f}"))
        table(d, 73, 204, 1454, "原版 V7.3   /   实飞与仿真", ("实飞", "仿真", "仿真减实飞"),
              rows, (TEXT, OLD, DIM), 66, 25)
        label(d, (77, 839), "只在 2.2–2.8 赫兹内寻找峰值。手飞速度按实飞输入统计，四向巡航另表列出。", 22, DIM)
        return
    label(d, (50, 137), "控制效果", 36, TEXT, "b")
    label(d, (245, 139), "同一数字孪生模型内的版本对照", 24, DIM)
    cols, inks = ("V7.3", "V8.0"), (OLD, NEW)

    def row(name, key, n, prefix="v"):
        return name, *(f"{stats[prefix+version][key]:.{n}f}" for version in ("73", "80"))

    left = [
        row("断角桨滚转标准差 / 度", "r", 3),
        row("断角桨俯仰标准差 / 度", "p", 3),
        row("滚转带内均方根 / 度", "peak", 3),
        row("好桨滚转标准差 / 度", "r", 3, "good"),
        row("好桨俯仰标准差 / 度", "p", 3, "good"),
        row("普通档巡航 / 米每秒", "cruise", 3),
        row("加速档巡航 / 米每秒", "shift", 3),
        row("起步中位 / 毫秒", "start", 0),
        row("最远急停距离 / 厘米", "stop", 1),
    ]
    table(d, 48, 193, 734, "悬停与四向机动", cols, left, inks, 51, 21)
    right = [
        ("稳定组数 / 总组数", *(f"{stats['mc'+v]['stable']:.0f} / {stats['mc'+v]['n']:.0f}" for v in ("73", "80"))),
        row("滚转标准差 / 度", "r", 3, "mc"),
        row("俯仰标准差 / 度", "p", 3, "mc"),
        row("普通档巡航 / 米每秒", "cruise", 3, "mc"),
        row("起步 / 毫秒", "start", 0, "mc"),
        row("急停距离 / 厘米", "stop", 1, "mc"),
        row("最大风偏 / 厘米", "gust", 1, "mc"),
    ]
    table(d, 814, 193, 738, "蒙特卡洛试验   /   稳定组中位数", cols, right, inks, 51, 21)
    panel(d, (814, 677, 1552, 767), SURFACE)
    label(d, (841, 704), "带内指 2.2–2.8 赫兹。起步按沿指令方向的加速度变化计。", 19, DIM)
    label(d, (841, 739), "急停取松键后 2 秒内沿原指令方向的最大新增位移。", 19, DIM)
    label(d, (50, 833), "结果仅限离线仿真。模型误差、硬件风险与未达指标请核对验证报告。", 23, DIM)


class Film:
    def __init__(self):
        self.stats = json.loads(RESULTS.read_text(encoding="utf-8-sig"))
        self.damaged = [read_trace(f"{v}_damaged.csv", 32) for v in ("v73", "v80")]
        self.good = [read_trace(f"{v}_good.csv", 10) for v in ("v73", "v80")]
        self.bounds = [path_bounds(self.damaged, 10, 26), path_bounds(self.damaged, 26, 32)]
        self.scales = [scales_for(self.damaged, 0, 10), scales_for(self.damaged, 5, 32),
                       scales_for(self.good, 0, 10)]
        self.pages = []
        for j in (1, 2):
            page = Image.new("RGB", SIZE, BG)
            report(page, self.stats, j)
            self.pages.append(page)

    def frame(self, no):
        t = no / FPS
        if t >= 38:
            im = self.pages[int(t >= 45)].copy()
            header(im, t)
            return im
        im = Image.new("RGB", SIZE, BG)
        header(im, t)
        broken = t < 32
        timer = t if broken else t-28
        pair = self.damaged if broken else self.good
        scales = self.scales[0 if t < 10 else 1 if broken else 2]
        for i, a in enumerate(pair):
            draw_frame(im, 39 + i*782, i, a, timer, broken, self.bounds, scales)
        d = ImageDraw.Draw(im)
        desc, command, hint = scene(t)
        label(d, (41, 856), desc, 22, TEXT, "b")
        panel(d, (277, 835, 421, 878), SURFACE, 9)
        label(d, (349, 856), command, 21, NEW, "b", "mm")
        label(d, (450, 856), hint, 19, DIM)
        label(d, (1558, 856), f"试验时间   {timer:05.2f} 秒", 21, DIM, "r", "rm")
        return im


def main():
    film = Film()
    OUTPUT.parent.mkdir(exist_ok=True, parents=True)
    argv = [imageio_ffmpeg.get_ffmpeg_exe(), "-loglevel", "error", "-y", "-f", "rawvideo",
            "-pix_fmt", "rgb24", "-s", "1600x900", "-r", str(FPS), "-i", "pipe:0", "-an",
            "-c:v", "libx264", "-preset", "veryfast", "-crf", "18", "-pix_fmt", "yuv420p",
            "-movflags", "+faststart", str(OUTPUT)]
    start = time.perf_counter()
    with subprocess.Popen(argv, stdin=subprocess.PIPE) as ff:
        for i in range(FPS*DURATION):
            ff.stdin.write(film.frame(i).tobytes())
            if (i+1) % (FPS*5) == 0:
                print(f"已合成 {(i+1)//FPS} 秒，耗时 {time.perf_counter()-start:.1f} 秒", flush=True)
        ff.stdin.close()
        if ff.wait():
            raise RuntimeError("视频编码失败")
    print(f"完成 {OUTPUT}，{OUTPUT.stat().st_size:,} 字节，{DURATION} 秒")


if __name__ == "__main__":
    main()

