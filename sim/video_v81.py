"""先运行 python -B sim/v81.py，再运行 python -B sim/video_v81.py。仅使用两版闭环仿真轨迹。"""
from pathlib import Path
import subprocess
import time

import imageio_ffmpeg
import numpy as np
import pandas as pd
from PIL import Image, ImageDraw

if __package__:
    from . import v81
    from .video import drone, label, line, panel, waveform
else:
    import v81
    from video import drone, label, line, panel, waveform


ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "records/sysid_v81"
OUTPUT = ROOT / "records/videos/v80_vs_v81_handling_terrain_compare.mp4"
SIZE, FPS, DURATION = (1600, 900), 30, 88
BG, PLATE, GRID, EDGE = "#08111c", "#101f2e", "#213749", "#355165"
INK, SOFT, WHITE = "#e6eff8", "#a7bed1", "#ffffff"
OLD, NEW, PURPLE, BLUE, GOLD = "#ffb366", "#50dfbc", "#c3afff", "#77baff", "#ffde85"
VERSIONS = (("v80", "V8.0", OLD), ("v81", "V8.1", NEW))
SECTIONS = ((0, "起飞"), (6, "四向操控"), (26, "转向复测"), (54, "加速档"), (59, "跨越障碍"), (72, "量化对照"))
KEYS = ("W  前飞", "A  左移", "S  后退", "D  右移")


def title(d, point, text, size=22, color=INK, anchor="lm"):
    label(d, point, text, size, color, "b", anchor)


def number(d, point, value, size=28, color=INK, anchor="lm"):
    label(d, point, value, size, color, "n", anchor)


def dotted(d, x, y, w, ink):
    for i in range(0, w, 10):
        line(d, (x+i, y), (x+min(i+6, w), y), ink, 2)


def header(d, t):
    number(d, (39, 44), "R7i", 39, WHITE)
    line(d, (111, 25), (111, 64), EDGE, 2)
    title(d, (132, 43), "飞控闭环对比", 31)
    label(d, (353, 46), "离线物理仿真", 20, SOFT)
    for j, (start, text) in enumerate(SECTIONS):
        stop = SECTIONS[j+1][0] if j+1 < len(SECTIONS) else DURATION
        x = 576 + j*166
        active = start <= t < stop
        number(d, (x, 45), f"{j+1:02}", 20, NEW if active else SOFT)
        title(d, (x+33, 43), text, 21, WHITE if active else SOFT)
        line(d, (x, 72), (x+149, 72), GRID, 3)
        if t >= start:
            line(d, (x, 72), (x+149*min(1, (t-start)/(stop-start)), 72), NEW if active else EDGE, 3)


def section(t):
    """各片段按原速播放，未展示的时间只在切换场景时跳过。"""
    if t < 6:
        return "normal", t, 0, 6, "起飞与悬停", "目标高度 45 厘米", "比较起飞峰值和回落过程。"
    if 26 <= t < 34:
        return "normal", t+6, 32, 40, "原地转向", "航向旋转约 180°", "只输入偏航，观察水平位置相对转向起点的偏移。"
    if t < 59:
        shifted = t >= 54
        offset, base = (54, 17) if shifted else (34, 40) if t >= 34 else (6, 12)
        trial = int((t-offset)//5)
        start = base + trial*5
        action = KEYS[1 if shifted else trial]
        phase = "加速档" if shifted else "转向后" if t >= 34 else "转向前"
        limit = 11.5 if shifted else 8.5
        return ("shift" if shifted else "normal", t-offset+base, start, start+5,
                phase+"   "+action, "按键 2.5 秒，松键 2.5 秒",
                f"滚转偏置 +1.4°，俯仰偏置 +1.0°。虚线标出 ±{limit}° 目标。")
    step = t < 65.5
    return ("terrain", t-50, 9, 22, "40 厘米台阶" if step else "25 厘米斜坡",
            "目标高度 60 厘米", "气压高度含模拟噪声。左侧仅展示气压读数，右侧参与融合。")


def footer(d, scene):
    mode, t, start, end, action, target, note = scene
    if start == 0:
        key = "起飞" if t < 2 else "定高"
    elif start == 32:
        key = "转向" if t < 36.7 else "松开"
    elif mode == "terrain":
        key = "前飞" if t < 21 else "松开"
    else:
        key = "按下" if t < start+2.5 else "松开"
    title(d, (42, 853), action, 25)
    panel(d, (272, 832, 353, 875), GRID, 9)
    title(d, (312, 853), key, 20, GOLD, "mm")
    label(d, (381, 853), target, 21, INK)
    label(d, (686, 853), note, 20, SOFT)
    label(d, (1558, 853), f"仿真时间   {t:05.2f} 秒", 20, SOFT, "r", "rm")


def values(d, x, fields):
    for j, (name, value, ink) in enumerate(fields):
        xx = x + 24 + j*182
        if j:
            line(d, (xx-16, 462), (xx-16, 523), EDGE)
        label(d, (xx, 472), name, 17, SOFT)
        number(d, (xx, 510), value, 34, ink)


def chart(im, x, a, k, start, end, title_text, keys, scale, target=None, motors=False):
    """以片段内秒数为横坐标。两版采用相同量程，逐帧显示已发生的样本。"""
    d = ImageDraw.Draw(im)
    title(d, (x, 577), title_text, 19)
    last = x + 333
    for _, name, ink in reversed(keys):
        if name:
            label(d, (last, 577), name, 17, ink, "r", "rm")
            last -= 17*len(name)+14
    xx, yy, w, h = x+38, 612, 292, 139
    lo, hi = scale[0], scale[-1]
    def row(v):
        return yy + (hi-v)*h/(hi-lo)
    if end-start == 5:
        d.rectangle((xx, yy, xx+w//2, yy+h), "#182e41")
    for v in scale:
        line(d, (xx, row(v)), (xx+w, row(v)), EDGE if v == 0 else GRID)
        number(d, (xx-8, row(v)), f"{v:g}", 16, SOFT, "rm")
    for i in range(5):
        tx = xx+w*i/4
        line(d, (tx, yy), (tx, yy+h), GRID)
        number(d, (tx, yy+h+21), f"{start+(end-start)*i/4:g}", 16, SOFT, "mm")
    if target is not None:
        dotted(d, xx, row(target), w, "#8498aa")
    sl = slice(start*100, k+1)
    xs = (a["t"][sl]-start)/(end-start)
    if motors:
        label(d, (last, 577), "四电机范围", 17, "#93aec9", "r", "rm")
        # 阴影包络取逐时刻四电机指令的最小值与最大值，单独绘制有效油门。
        left = xx + xs*w
        high = np.column_stack((left, row(a["upper"][sl])))
        low = np.column_stack((left, row(a["lower"][sl])))
        if len(xs) > 1:
            d.polygon(np.vstack((high, low[::-1])).ravel().tolist(), "#55728d")
    waveform(im, xx, yy, w, h, [(xs, (a[field][sl]-lo)/(hi-lo), color) for field, _, color in keys])
    for field, _, ink in keys:
        cx = xx+w*xs[-1]
        cy = row(a[field][k])
        d.ellipse((cx-3, cy-3, cx+3, cy+3), ink)


def vehicle(im, a, k, color, center, width=404, angle=0):
    """沿用项目的正交投影机体，姿态、航向和电机状态来自本次动力学输出。"""
    quad = drone(a["trueR"][k], a["trueP"][k], a["yaw"][k]+angle,
                 [a[f"m{i}"][k] for i in range(4)], color, False)
    h = round(width * quad.height / quad.width)
    quad = quad.resize((width, h), Image.Resampling.BILINEAR)
    im.paste(quad, (round(center[0]-width/2), round(center[1]-h/2)), quad)


def map_view(d, x, a, k, start, extent, ink):
    """两边同尺度，水平向右为机体初始右侧，向上为初始前方。"""
    xx, yy, w = x+480, 217, 198
    title(d, (xx+w/2, 191), "俯视轨迹", 18, INK, "mm")
    for j in range(5):
        line(d, (xx+j*w/4, yy), (xx+j*w/4, yy+w), GRID)
        line(d, (xx, yy+j*w/4), (xx+w, yy+j*w/4), GRID)
    cy, cx, span = extent
    sl = slice(start*100, k+1)
    pos = np.column_stack((xx+w/2 + w*(a["y"][sl]-cx)/span, yy+w/2 - w*(a["x"][sl]-cy)/span))
    sx, sy = pos[0]
    d.ellipse((sx-5, sy-5, sx+5, sy+5), fill=SOFT)
    if len(pos) > 1:
        d.line(pos.ravel().tolist(), ink, width=3)
    theta = np.radians(a["yaw"][k])
    u = np.array([np.sin(theta), -np.cos(theta)])
    v = np.array([-u[1], u[0]])
    tip = pos[-1]
    d.polygon([tuple(tip+13*u), tuple(tip-9*u-8*v), tuple(tip-5*u), tuple(tip-9*u+8*v)], WHITE)
    label(d, (xx+w/2, 431), f"每格 {span/4:.2f} 米", 16, SOFT, "r", "mm")


def handling(im, x, a, k, scene, ink, extent):
    mode, _, start, end = scene[:4]
    d = ImageDraw.Draw(im)
    lift, turn = start == 0, start == 32
    t0 = start*100
    z = a["z"][k]
    speed, r, p = a["speed"][k], a["trueR"][k], a["trueP"][k]
    sub = slice(t0, k+1)
    peak = max(abs(a[col][sub]).max() for col in ("trueR", "trueP"))
    detail = (f"起飞峰值    {a['z'][sub].max()*100:.1f} 厘米" if lift else
              f"累计转向    {a['yaw'][k]-a['yaw'][t0]:.1f}°" if turn else f"本段单轴峰值    {peak:.2f}°")
    title(d, (x+722, 140), detail, 21, ink, "rm")
    line(d, (x+436, 186), (x+436, 430), GRID)
    for j in range(-4, 5):
        line(d, (x+222+j*27, 302), (x+222+j*48, 401), GRID)
    for y in (302, 313, 327, 345, 370, 401):
        line(d, (x+24, y), (x+413, y), GRID)
    d.ellipse((x+105, 351, x+343, 381), "#0b1723")
    center = (x+223, 346-108*z)
    line(d, center, (x+223, 367), EDGE, 2)
    vehicle(im, a, k, ink, center)
    label(d, (x+222, 425), "机体姿态真值投影", 17, SOFT, "r", "mm")
    map_view(d, x, a, k, 32 if turn else 40 if start >= 40 else 0 if lift else 12, extent, ink)
    values(d, x, (("滚转角", f"{r:+.2f}°", ink), ("俯仰角", f"{p:+.2f}°", PURPLE),
                  ("高度 / 厘米", f"{100*z:.1f}", INK), ("水平速度 / 米每秒", f"{speed:.3f}", INK)))
    def plot(j, text, keys, ticks, ref=None):
        chart(im, x+22+j*367, a, k, start, end, text, keys, ticks, ref)
    if lift:
        plot(0, "世界高度 / 厘米", [("cm", "真值", ink)], (0, 20, 40, 60, 80), 45)
        plot(1, "有效油门 / 千分比", [("eff", "", ink)], (0, 200, 400, 600, 800))
    elif turn:
        plot(0, "航向角 / 度", [("yaw", "", ink)], (-10, 60, 130, 200), 180)
        plot(1, "水平偏移 / 厘米", [("drift", "", ink)], (0, 10, 20, 30, 40))
    else:
        limit = 11.5 if mode == "shift" else 8.5
        plot(0, "姿态 / 度", [("trueR", "滚转", ink), ("trueP", "俯仰", PURPLE)], (-18, -9, 0, 9, 18))
        plot(1, "水平速度 / 米每秒", [("speed", "", ink)], (0, .3, .6, .9, 1.2))
        for sign in (-1, 1):
            dotted(d, x+60, 612+(18+sign*limit)*139/36, 292, "#8396ac")


def terrain(im, x, a, k, scene, ink, version):
    d = ImageDraw.Draw(im)
    start, end = scene[2:4]
    xx, yy, w, h = x+70, 209, 645, 224
    def row(z):
        return yy+h-h*z/1.2
    def col(t):
        return xx+w*(t-start)/(end-start)
    note = "未估计地形" if version == "v80" else f"地形估计    {a['terrainEst'][k]*100:.1f} 厘米"
    title(d, (x+722, 140), note, 21, ink, "rm")
    label(d, (x+23, 189), "世界高度 / 厘米", 17, SOFT)
    for pos, key, color in ((310, "真值", ink), (425, "飞控估高", PURPLE), (577, "目标高度", SOFT)):
        line(d, (x+pos, 190), (x+pos+20, 190), color, 3)
        label(d, (x+pos+28, 189), key, 17, color)
    for n in (0, .3, .6, .9, 1.2):
        line(d, (xx, row(n)), (xx+w, row(n)), GRID)
        number(d, (xx-11, row(n)), f"{100*n:g}", 16, SOFT, "rm")
    for i in range(start, end+1):
        line(d, (col(i), yy), (col(i), yy+h), GRID)
    dotted(d, xx, row(.60), w, SOFT)
    ground = [(col(t), row(z)) for t, z in zip(a["t"][start*100:end*100+1], a["terrain"][start*100:end*100+1])]
    d.polygon(ground, "#2b4454")
    d.line(ground, "#648094", width=2)
    label(d, (col(12.5), row(.21)), "40 厘米", 18, INK, "b", "mm")
    label(d, (col(18), row(.085)), "25 厘米", 16, INK, "b", "mm")
    sl = slice(start*100, k+1)
    xs = (a["t"][sl]-start)/(end-start)
    waveform(im, xx, yy, w, h, [(xs, a[key][sl]/1.2, c) for key, c in (("zEst", PURPLE), ("z", ink))])
    cx, cy = col(a["t"][k]), row(a["z"][k])
    line(d, (cx, cy), (cx, row(a["terrain"][k])), GOLD, 2)
    vehicle(im, a, k, ink, (cx, cy), width=100, angle=75)
    values(d, x, (("世界高度 / 厘米", f"{100*a['z'][k]:.1f}", ink),
                  ("测距 / 厘米", f"{100*a['tof'][k]:.1f}", GOLD),
                  ("气压高度 / 厘米", f"{100*a['baro'][k]:.1f}", BLUE),
                  ("有效油门 / 千分比", f"{a['eff'][k]:.0f}", INK)))
    chart(im, x+22, a, k, start, end, "高度 / 厘米", [("baroCm", "气压", BLUE), ("tofCm", "测距", GOLD)],
          (0, 30, 60, 90, 120), 60)
    chart(im, x+389, a, k, start, end, "油门 / 千分比", [("eff", "有效油门", ink)],
          (440, 530, 620, 710, 800), motors=True)


def summary(stats, second):
    im = Image.new("RGB", SIZE, BG)
    d = ImageDraw.Draw(im)
    title(d, (42, 136), "四向对称性" if second else "姿态、制动与定高", 36)
    note = ("普通档    ·    相反两方向取差值绝对值，除以两者均值" if second else
            "相同机体偏置、动力学参数与噪声种子    ·    双版本独立闭环")
    label(d, (1558, 138), note, 22, SOFT, "r", "rm")
    for j, (key, name, ink) in enumerate(VERSIONS):
        x = 39+j*778
        panel(d, (x, 193, x+744, 799), PLATE, 17)
        title(d, (x+27, 232), name, 33, ink)
        a = stats[key]["normal"]
        if second:
            for i, head in enumerate(("速度误差", "净倾角误差")):
                label(d, (x+490+220*i, 232), head, 20, SOFT, "r", "rm")
            rows = []
            for phase, caption in (("before", "转向前"), ("after", "转向后")):
                for pair, direction in (("AD", "左右"), ("WS", "前后")):
                    v = a[phase][pair]
                    rows.append((f"{caption}    {direction}", f"{v['cruise']:.2f}%", f"{v['tilt']:.2f}%"))
            for i, (text, speed, tilt) in enumerate(rows):
                y = 304+i*66
                line(d, (x+26, y-33), (x+718, y-33), GRID)
                label(d, (x+28, y), text, 23, INK)
                for m, val in enumerate((speed, tilt)):
                    number(d, (x+490+220*m, y+1), val, 31, ink, "rm")
            panel(d, (x+19, 557, x+725, 778), GRID, 11)
            label(d, (x+42, 592), f"转向后巡航    ·    实际转向 {a['yaw']:.2f}°", 21, INK, "b")
            for i, field in enumerate("WASD"):
                cx = x+108+i*173
                label(d, (cx, 640), KEYS[i], 20, SOFT, "r", "mm")
                number(d, (cx, 690), f"{a['after'][field]['cruise']:.3f}", 33, ink, "mm")
                number(d, (cx, 737), f"{a['after'][field]['tilt']:.2f}°", 28, INK, "mm")
        else:
            label(d, (x+715, 232), "仿真结果", 20, SOFT, "r", "rm")
            axes = [a[phase][direction] for phase in ("before", "after") for direction in "WASD"]
            terrain_stats = stats[key]["terrain"]
            rows = [
                ("普通档单轴峰值 / 度", f"{a['tilt']:.2f}"),
                ("加速档单轴峰值 / 度", f"{stats[key]['shift']['tilt']:.2f}"),
                ("普通档巡航均速 / 米每秒", f"{np.mean([v['cruise'] for v in axes]):.3f}"),
                ("普通档最大回摆 / 厘米", f"{max(v['rebound'] for v in axes):.2f}"),
                ("起飞峰值 / 厘米", f"{100*a['takeoff']:.1f}"),
                ("台阶上空真高峰峰值 / 厘米", f"{100*terrain_stats['step']['swing']:.2f}"),
                ("斜坡上空真高峰峰值 / 厘米", f"{100*terrain_stats['ramp']['swing']:.2f}"),
                ("悬停滚转、俯仰标准差 / 度", f"{a['stdR']:.3f}   /   {a['stdP']:.3f}"),
                ("滚转频带均方根 / 度", f"{a['rms']:.3f}"),
            ]
            for i, (text, result) in enumerate(rows):
                y = 298+i*55
                line(d, (x+26, y-28), (x+718, y-28), GRID)
                label(d, (x+28, y), text, 22, INK)
                number(d, (x+715, y+1), result, 29, ink, "rm")
    note = ("各方向取按键末 1 秒均值。下方依次列出机体系速度（米每秒）和扣除注入偏置的净倾角。"
            if second else "悬停窗口为第 5 至 12 秒，滚转频带取 2.2 至 2.8 赫兹。回摆取松键后 2.5 秒内的最大回退距离。")
    label(d, (42, 851), note, 21, SOFT)
    title(d, (1557, 851), "仅限离线仿真", 22, GOLD, "rm")
    return im


class Film:
    def __init__(self):
        # 从同一批轨迹重算末页数字，避免读取旧的汇总文件。
        stats = {}
        self.traces = {}
        self.bounds = {}
        for version, _, _ in VERSIONS:
            stats[version] = {}
            for mode in ("normal", "shift", "terrain"):
                df = pd.read_csv(DATA/f"{version}_{mode}.csv")
                n = 2400 if mode == "terrain" else 6000
                if len(df) != n or not np.isfinite(df.values).all() or not np.allclose(df.t, np.arange(n)*.01):
                    raise ValueError(f"{version} 的 {mode} 轨迹不完整")
                stats[version][mode] = v81.terrain(df) if mode == "terrain" else v81.handling(df)
                a = {k: df[k].to_numpy() for k in df}
                a["speed"] = np.hypot(a["vx"], a["vy"])
                a["cm"], a["baroCm"], a["tofCm"] = a["z"]*100, a["baro"]*100, a["tof"]*100
                if mode != "terrain":
                    a["drift"] = 100*np.hypot(a["x"]-a["x"][3200], a["y"]-a["y"][3200])
                else:
                    motors = df[["m0", "m1", "m2", "m3"]].to_numpy()
                    a["upper"], a["lower"] = motors.max(axis=1), motors.min(axis=1)
                if version == "v81" and any(not np.array_equal(self.traces["v80", mode][key], a[key])
                                            for key in ("cmdRoll", "cmdPitch", "cmdYaw", "terrain")):
                    raise ValueError("两版指令或地形不一致，请一起重新生成两版轨迹")
                self.traces[version, mode] = a
        self.pages = [summary(stats, second) for second in (False, True)]
        for mode in ("normal", "shift"):
            for start, end in [(0, 6), (12, 32), (32, 40), (40, 60)]:
                coords = [np.concatenate([self.traces[v, mode][axis][100*start:100*end]
                                          for v, _, _ in VERSIONS]) for axis in "xy"]
                self.bounds[mode, start] = (*[(c.min()+c.max())/2 for c in coords],
                                             .04*np.ceil(max(np.ptp(c) for c in coords)*1.25/.04))

    def frame(self, i):
        t = i/FPS
        if t >= 72:
            im = self.pages[int(t >= 80)].copy()
        else:
            im = Image.new("RGB", SIZE, BG)
            d = ImageDraw.Draw(im)
            scene = section(t)
            mode, stamp, start = scene[:3]
            k = round(100*stamp)
            for j, (version, name, ink) in enumerate(VERSIONS):
                x = 39+j*778
                panel(d, (x, 104, x+744, 800), PLATE, 16)
                title(d, (x+24, 139), name, 32, ink)
                label(d, (x+132, 141), "基线控制器" if not j else "地形融合与机体配平", 19, SOFT)
                for y in (171, 449, 541):
                    line(d, (x+21, y), (x+723, y), EDGE)
                line(d, (x+372, 564), (x+372, 778), GRID)
                a = self.traces[version, mode]
                if mode == "terrain":
                    terrain(im, x, a, k, scene, ink, version)
                else:
                    window = 40 if start >= 40 else 32 if start == 32 else 12 if start else 0
                    handling(im, x, a, k, scene, ink, self.bounds[mode, window])
            footer(d, scene)
        header(ImageDraw.Draw(im), t)
        return im


def main():
    film = Film()
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    pending = OUTPUT.with_suffix(".partial.mp4")
    args = [imageio_ffmpeg.get_ffmpeg_exe(), "-loglevel", "error", "-y", "-f", "rawvideo",
            "-pix_fmt", "rgb24", "-s", "1600x900", "-r", str(FPS), "-i", "pipe:0", "-an",
            "-c:v", "libx264", "-preset", "veryfast", "-crf", "18", "-pix_fmt", "yuv420p",
            "-movflags", "+faststart", str(pending)]
    start = time.perf_counter()
    try:
        with subprocess.Popen(args, stdin=subprocess.PIPE) as ff:
            for i in range(FPS*DURATION):
                ff.stdin.write(film.frame(i).tobytes())
                if (i+1) % (FPS*10) == 0:
                    print(f"已合成 {(i+1)//FPS} 秒，耗时 {time.perf_counter()-start:.1f} 秒", flush=True)
            ff.stdin.close()
            if ff.wait():
                raise RuntimeError("对比视频编码失败")
        pending.replace(OUTPUT)
    finally:
        pending.unlink(missing_ok=True)
    print(f"已保存 {OUTPUT}，共 {FPS*DURATION} 帧，{OUTPUT.stat().st_size:,} 字节")


if __name__ == "__main__":
    main()
