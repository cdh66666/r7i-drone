"""录像闭环只注入遥测字典与内存图像，不启动地面站或网络线程。"""

from contextlib import closing
from io import BytesIO
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, patch

import imageio_ffmpeg
from PIL import Image

import flight_video as film
import gcs_server as gcs

if __package__:
    from .test_gcs import packet
else:
    from test_gcs import packet


def _jpeg():
    buf = BytesIO()
    Image.new("RGB", (480, 360), "#314ba0").save(buf, format="JPEG")
    return buf.getvalue()


class RecorderTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)
        self.s = gcs.Station(Mock())
        self.assertTrue(self.s.receive_udp(packet()))
        self.s.receive_http({"ver": "r7i-hover-v8.1-dji-terrain-video"})

    def enable(self, source=None):
        self.s.enable_video(self.folder, source)
        self.assertIsNotNone(self.s.film, self.s.video_error)
        self.addCleanup(self.s.film.close)
        self.assertEqual(self.s.snapshot()["lastVideo"], "")
        self.assertIs(self.s.snapshot()["videoRecording"], False)

    def send(self, ms, arm):
        d = packet(ms=ms, arm=arm, hov=arm, m=[500 * arm] * 4, visMode=0, altEst=602,
                   terrainMm=401, baroAltMm=None, vx=-0.5, vy=0.13, batMv=3650)
        self.assertTrue(self.s.receive_udp(d))

    def wait_for(self, check, timeout=5):
        deadline = time.monotonic() + timeout
        while not check():
            if time.monotonic() > deadline:
                self.fail(f"录像状态超时，{self.s.snapshot()['lastVideoErr']}")
            time.sleep(0.01)

    def test_record_hud_h264(self):
        jpeg = _jpeg()
        source = Mock(return_value=jpeg)
        self.enable(source)
        self.send(3010, 1)
        self.wait_for(lambda: self.s.snapshot()["videoRecording"])
        self.assertFalse(self.s.receive_udp(packet(ms=3005)))
        self.send(3050, 1)
        self.wait_for(lambda: source.call_count >= 4)
        self.assertFalse(list(self.folder.glob("*.mp4")))
        self.send(3300, 0)
        self.wait_for(lambda: self.s.snapshot()["lastVideo"])
        info = self.s.snapshot()
        self.assertIs(info["videoRecording"], False)
        self.assertEqual(info["lastVideoErr"], "")
        self.assertRegex(info["lastVideo"], r"^flight_\d{8}_\d{6}\.mp4$")
        path = self.folder / info["lastVideo"]
        self.assertEqual(list(self.folder.iterdir()), [path])
        bb = path.read_bytes()
        self.assertLess(bb.index(b"moov"), bb.index(b"mdat"))
        self.assertIn(b"crf=20.0", bb)
        with closing(imageio_ffmpeg.read_frames(str(path))) as frames:
            meta = next(frames)
            self.assertEqual(meta["codec"], "h264")
            self.assertIn("yuv420p", meta["pix_fmt"])
            self.assertEqual(meta["size"], (1024, 576))
            self.assertEqual(meta["fps"], 15)
            picture = Image.frombytes("RGB", meta["size"], next(frames))
            self.assertGreaterEqual(1 + sum(1 for _ in frames), 4)
        # 主画面保留注入的蓝底，右侧有四条半幅亮色电机条和遥测文字。
        self.assertGreater(picture.getpixel((300, 200))[2], 140)
        for i in range(4):
            y = 404 + 43 * i
            self.assertGreater(picture.getpixel((850, y))[1], 180)
            self.assertLess(picture.getpixel((930, y))[1], 100)
        self.assertGreater(picture.crop((780, 50, 1010, 320)).getextrema()[0][1], 200)

    def test_viewer_survives_and_encoder_does_not_block_rearm(self):
        started, resume = threading.Event(), threading.Event()

        def failing_encoder(*args):
            started.set()
            resume.wait(timeout=5)
            raise OSError("模拟编码故障")

        self.enable()
        with self.s.video_viewer(), patch.object(film, "_encode", failing_encoder):
            self.s.jpg, self.s.frame_time = _jpeg(), time.monotonic()
            self.send(3010, 1)
            self.wait_for(lambda: self.s.film.recording)
            self.assertEqual(self.s.viewers, 2)
            self.send(3020, 0)
            self.assertTrue(started.wait(timeout=2))
            self.assertEqual(self.s.viewers, 1)
            self.assertTrue(self.s.jpg)
            self.s.frame_time = time.monotonic()
            self.send(3030, 1)
            self.wait_for(lambda: self.s.film.recording)
            self.assertTrue(self.s.snapshot()["videoEncoding"])
            self.send(3040, 0)
            self.wait_for(lambda: self.s.viewers == 1)
            resume.set()
            self.wait_for(lambda: "模拟编码故障" in self.s.snapshot()["lastVideoErr"])
        self.assertEqual(self.s.viewers, 0)
        self.assertFalse(self.s.jpg)
        self.assertFalse(list(self.folder.glob("*.mp4")))

    def test_no_camera_or_dependencies(self):
        source = Mock(return_value=None)
        self.enable(source)
        self.send(3010, 1)
        self.wait_for(lambda: source.called)
        self.send(3020, 0)
        self.wait_for(lambda: "无帧" in self.s.snapshot()["lastVideoErr"])
        with patch.object(film, "_dependencies", side_effect=ImportError("模拟缺少依赖")):
            self.send(3030, 1)
            self.wait_for(lambda: "模拟缺少依赖" in self.s.snapshot()["lastVideoErr"])
        self.send(3040, 0)
        self.assertIs(self.s.snapshot()["videoRecording"], False)
        self.assertEqual(self.s.viewers, 0)
        self.assertFalse(list(self.folder.iterdir()))
