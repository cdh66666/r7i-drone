"""离线可注入的飞行录像。飞行时只暂存原始图传和遥测，锁定后再合成仪表、编码。"""

from contextlib import nullcontext
from io import BytesIO
import json
import os
from pathlib import Path
import queue
import subprocess
import tempfile
import threading
import time


SIZE, FPS = (1024, 576), 15
GAP = 5.0
FIELDS = ("ver visMode hov altEst terrainMm baroAltMm roll pitch vx vy m batMv vb "
          "cmdRoll cmdPitch cmdYaw online").split()
STOP = object()


def _dependencies():
    # 可选依赖只在采集线程内加载，缺少编码器时不占用图传。
    import imageio_ffmpeg
    from PIL import ImageFont

    font = Path(os.environ.get("WINDIR", "C:/Windows")) / "Fonts/msyh.ttc"
    if not font.is_file():
        font = Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
    return imageio_ffmpeg.get_ffmpeg_exe(), ImageFont.truetype(str(font), 20)


def _hud(jpg, d, font, frame):
    from PIL import Image, ImageDraw, ImageOps

    img = Image.new("RGB", SIZE, "#0c1724")
    if jpg:
        with Image.open(BytesIO(jpg)) as src:
            fpv = ImageOps.contain(src.convert("RGB"), (768, 576), Image.Resampling.BILINEAR)
            img.paste(fpv, ((768 - fpv.width) // 2, (576 - fpv.height) // 2))
    draw = ImageDraw.Draw(img, "RGBA")
    white, dim, cyan = "#eef6ff", "#a3bfd5", "#62ebd2"

    def text(x, y, value, color=white, anchor="lm"):
        draw.text((x, y), value, font=font, fill=color, anchor=anchor)

    def val(key, fmt=".0f", unit=""):
        value = d.get(key)
        return format(value, fmt) + unit if type(value) in (float, int) else "—"

    draw.rectangle((0, 0, 767, 44), fill="#08121dd9")
    draw.rectangle((0, 531, 767, 575), fill="#08121dd9")
    text(16, 22, str(d.get("ver") or "版本未知")[:40])
    text(748, 22, f"{frame // (60 * FPS):02d}:{frame // FPS % 60:02d}.{frame % FPS * 10 // FPS}", cyan, "rm")
    if not jpg:
        text(384, 285, "等待图传", dim, "mm")
    if not d.get("online", True):
        text(384, 553, "遥测中断", "#ffba68", "mm")
        return img
    mode = {0: "手飞", 3: "定点", 4: "太极", 5: "探索"}.get(d.get("visMode"), "未知")
    stage = {0: "解锁", 1: "定高", 2: "降落"}.get(d.get("hov"), "未知")
    text(786, 24, f"{mode} · {stage}", cyan)
    text(1006, 24, val("batMv" if d.get("batMv") else "vb", unit=" mV"), white, "rm")
    for i, (key, label, fmt, unit) in enumerate((
        ("altEst", "世界高度", ".0f", " mm"), ("terrainMm", "地形高度", "+.0f", " mm"),
        ("baroAltMm", "气压高度", "+.0f", " mm"), ("roll", "横滚 R", "+.1f", "°"),
        ("pitch", "俯仰 P", "+.1f", "°"), ("vx", "速度 X", "+.2f", " m/s"),
        ("vy", "速度 Y", "+.2f", " m/s"),
    )):
        y = 69 + i * 40
        text(786, y, label, dim)
        text(1006, y, val(key, fmt, unit), cyan if i == 0 else white, "rm")
    for y in (46, 336):
        draw.line((786, y, 1006, y), fill="#2a4056", width=2)
    text(786, 363, "电机输出  /  ‰", dim)
    for i, power in enumerate(d.get("m") or []):
        y = 404 + i * 43
        text(786, y, f"M{i}")
        draw.rectangle((832, y - 5, 944, y + 5), fill="#24394f")
        if power > 0:
            draw.rectangle((832, y - 5, 832 + 112 * power / 1000, y + 5), fill=cyan)
        text(1006, y, str(power), white, "rm")
    text(16, 553, "按键指令" if d.get("visMode") != 3 else "定点指令", dim)
    for i, (label, key) in enumerate((("横滚", "cmdRoll"), ("俯仰", "cmdPitch"), ("偏航", "cmdYaw"))):
        text(159 + i * 215, 553, label + "   " + val(key, "+.0f"))
    return img


def _encode(source, path, ffmpeg, font):
    # 使用原始像素管道，避免中间图像文件和额外一轮有损压缩。
    cmd = [ffmpeg, "-nostdin", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
           "-s", f"{SIZE[0]}x{SIZE[1]}", "-r", str(FPS), "-i", "pipe:0", "-an", "-c:v",
           "libx264", "-preset", "veryfast", "-crf", "20", "-threads", "2",
           "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(path)]
    source.seek(0)
    with subprocess.Popen(cmd, stdin=subprocess.PIPE, stderr=subprocess.DEVNULL,
                          creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0)) as proc:
        target = 0
        for line in source:
            slot, n, data = json.loads(line)
            image = _hud(source.read(n), data, font, slot)
            pixels = image.tobytes()
            while target <= slot:
                proc.stdin.write(pixels)
                target += 1
        proc.stdin.close()
        if proc.wait() or not target:
            raise RuntimeError("编码器未正常完成")


class FlightVideo:
    """帧源为无参函数，返回新鲜的 JPEG 字节或空值。遥测函数返回当前状态字典。"""

    def __init__(self, folder, frame_source, telemetry, viewer=nullcontext):
        self.folder = Path(folder)
        self.frame_source, self.telemetry, self.viewer = frame_source, telemetry, viewer
        self.recording = self.encoding = False
        self.error = self.last_video = ""
        self._edges, self._jobs = queue.SimpleQueue(), queue.SimpleQueue()
        self._key, self._seen = None, 0.0
        self._sampler = threading.Thread(target=self._run, daemon=True)
        self._encoder = threading.Thread(target=self._save, daemon=True)
        self._encoder.start()
        self._sampler.start()

    def observe(self, arm, boot=None):
        """调度线程只通知边沿，不取帧、不建线程、不接触磁盘或网络。"""
        now = time.monotonic()
        key = (boot,) if arm else None
        lost = now - self._seen > GAP
        self._seen = now
        if key != self._key or (arm and lost):
            self._edges.put_nowait((now, time.time()) if arm else None)
            self._key = key

    def close(self):
        """仅供服务退出和离线测试收尾，停机指令不等待编码。"""
        self._edges.put_nowait(STOP)
        self._sampler.join()
        self._jobs.put_nowait(STOP)
        self._encoder.join()

    def _run(self):
        edge = self._edges.get()
        while edge is not STOP:
            if edge is None:
                edge = self._edges.get()
                continue
            self.error = ""
            try:
                edge = self._capture(*edge)
            except Exception as exc:
                self.error = f"采集失败，{exc}"
                edge = None
            finally:
                self.recording = False

    def _capture(self, start, stamp):
        deps = _dependencies()
        self.folder.mkdir(parents=True, exist_ok=True)
        spool = tempfile.TemporaryFile(dir=self.folder)
        seen_frame = False
        try:
            with self.viewer():
                delay = 0
                next_slot = 0
                while True:
                    # 依赖初始化或磁盘写入期间若已收到锁定，禁止补采下一架次的帧。
                    try:
                        edge = self._edges.get(timeout=delay)
                        break
                    except queue.Empty:
                        pass
                    now = time.monotonic()
                    if now - self._seen > GAP:
                        self.error = "遥测中断，录像提前结束"
                        edge = None
                        break
                    slot = int((now - start) * FPS)
                    # 定时等待可能略早结束，禁止在同一视频时刻重复采样。
                    if slot < next_slot:
                        delay = max(0, start + next_slot / FPS - now)
                        continue
                    next_slot = slot + 1
                    jpg = self.frame_source() or b""
                    if jpg:
                        seen_frame = True
                        if self.error == "图传无新帧":
                            self.error = ""
                    elif now - start > 1.0:
                        self.error = "图传无新帧"
                    d = self.telemetry()
                    row = [slot, len(jpg), {k: d[k] for k in FIELDS if k in d}]
                    spool.write(json.dumps(row).encode() + b"\n")
                    spool.write(jpg)
                    self.recording = bool(jpg)
                    delay = max(0, start + next_slot / FPS - time.monotonic())
            if seen_frame:
                self._jobs.put_nowait((spool, stamp, deps))
                spool = None
            else:
                self.error = "图传无帧，本次未生成视频"
            return edge
        finally:
            if spool is not None:
                spool.close()

    def _save(self):
        for source, stamp, deps in iter(self._jobs.get, STOP):
            self.encoding = True
            try:
                with source:
                    name = time.strftime("flight_%Y%m%d_%H%M%S", time.localtime(stamp))
                    path = self.folder / (name + ".mp4")
                    i = 1
                    while path.exists():
                        path = self.folder / f"{name}_{i}.mp4"
                        i += 1
                    with tempfile.TemporaryDirectory(dir=self.folder) as tmp:
                        part = Path(tmp) / path.name
                        _encode(source, part, *deps)
                        part.replace(path)
                    self.last_video = path.name
            except Exception as exc:
                self.error = f"录像保存失败，{exc}"
            finally:
                self.encoding = False
