"""公司模型离线交付验收。无需原视频、深度网络、显卡、飞行器或地面站。"""
import importlib.util
import json
import os
from pathlib import Path
import re
import struct
import subprocess
import sys
import unittest
from unittest.mock import patch

import cv2
import imageio_ffmpeg
import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[1]
JEPA = ROOT / "jepa"
CKPT, CACHE = JEPA / "checkpoints", JEPA / "office_data"
DEMO = ROOT / "records/videos/jepa_office_v3_sim_demo.mp4"
sys.path.insert(0, str(JEPA))
from model import R7iJEPA
from office_sim import OfficeCompanySim
from train_tiny_s3_v5_zeroshot import TinyJEPAS3V5


class OfficeModelTest(unittest.TestCase):
    def setUp(self):
        self.sim = OfficeCompanySim(img_size=64, seed=79)

    def bounded(self, a):
        x = np.asarray(a)
        self.assertTrue(np.isfinite(x).all())
        self.assertGreaterEqual(x.min(), 0)
        self.assertLessEqual(x.max(), 1)

    def test_simulator(self):
        s = self.sim
        a = s.reset()
        self.assertEqual(a.shape, (64, 64, 3))
        self.assertEqual(a.dtype, np.float32)
        self.bounded(a)
        self.assertEqual(s.grid.shape, (s.map_h, s.map_w))
        self.assertGreater(s.grid_res, 0)
        self.assertEqual(s.grid[int(s.y/s.grid_res), int(s.x/s.grid_res)], 0)
        np.testing.assert_array_equal(s.render(False), s.render(add_noise=False))
        np.testing.assert_array_equal(a, OfficeCompanySim(seed=79).reset())
        s.reset(home=True)
        x, y, _ = s.home
        img, collision, clrs = s.step(.10, .05, .2)
        self.assertFalse(collision)
        self.bounded(img)
        np.testing.assert_allclose([s.x, s.y, s.yaw], [x+.1, y+.05, .2])
        self.assertEqual(clrs.shape, (3,))
        self.bounded(clrs)
        np.testing.assert_allclose(clrs, s.get_clearances())
        # 端点虽在空地，穿过玻璃的长位移仍必须拒绝，偏航动作仍生效。
        s.reset(home=True)
        _, collision, _ = s.step(0., 2.7, -.1)
        self.assertTrue(collision)
        np.testing.assert_allclose([s.x, s.y, s.yaw], [x, y, -.1])

    @torch.inference_mode()
    def test_world(self):
        world = R7iJEPA(latent_dim=128, action_dim=3).eval()
        ck = torch.load(CKPT / "r7i_jepa_v3_office.pt", weights_only=True, map_location="cpu")
        world.load_state_dict(ck["model"], strict=True)
        x = torch.from_numpy(self.sim.reset()).permute(2, 0, 1)[None]
        y = torch.from_numpy(self.sim.step(.1, 0, .15)[0]).permute(2, 0, 1)[None]
        z, pred, tgt, logit, cn, cc = world(x, torch.tensor([[.4, 0., .2]]), y)
        for code in (z, pred, tgt):
            self.assertEqual(code.shape, (1, 128))
            self.assertTrue(torch.isfinite(code).all())
        self.assertEqual(cc.shape, (1, 3))
        self.assertEqual(cn.shape, cc.shape)
        _, risk, clear = world.imagine_rollout(z, torch.zeros(5, 4, 3))
        self.assertEqual(risk.shape, (5,))
        self.assertEqual(clear.shape, (5,))
        for out in (logit.sigmoid(), cn, cc, risk, clear):
            self.bounded(out)

    @torch.inference_mode()
    def test_tiny_int8(self):
        path = CKPT / "tiny_jepa_s3_v6_office.pt"
        ck = torch.load(path, weights_only=True, map_location="cpu")
        net = TinyJEPAS3V5().eval()
        net.load_state_dict(ck["model"], strict=True)
        self.assertEqual(sum(t.numel() for t in net.parameters()), 4860)
        self.assertEqual(set(ck["int8"]), {"conv1", "conv2", "fc1", "fc2"})
        code = path.with_suffix(".h").read_text(encoding="utf-8")
        for key, prefix in (("conv1", "C1"), ("conv2", "C2"), ("fc1", "F1"), ("fc2", "F2")):
            q = ck["int8"][key]
            self.assertEqual(q.dtype, torch.int8)
            self.assertTrue(torch.equal(getattr(net, key).weight, q.float()*ck["scales"][key]))
            text = re.search(prefix + r"_W\[\d+\]\s*=\s*\{([^}]*)\}", code).group(1)
            values = np.fromstring(text.strip().rstrip(","), dtype=np.int32, sep=",")
            np.testing.assert_array_equal(values, q.flatten().numpy())
        x = np.stack([cv2.resize(self.sim.reset(), (24, 18), interpolation=cv2.INTER_AREA) for _ in range(4)])
        pred = net(torch.from_numpy(x).permute(0, 3, 1, 2))
        self.assertEqual(pred.shape, (4, 4))
        self.bounded(pred)
        self.assertGreater(float(pred.std(dim=0).max()), 1e-4)

    def test_default_and_fallback(self):
        spec = importlib.util.spec_from_file_location("offline_explorer", JEPA / "jepa_explorer.py")
        paths = [CKPT / name for name in ("r7i_jepa_v3_office.pt", "r7i_jepa_v2_real.pt", "r7i_jepa_v1.pt")]
        isfile = os.path.isfile
        # 不运行任何控制入口，不重命名或移动现有检查点。
        for i in range(3):
            module = importlib.util.module_from_spec(spec)
            with patch("socket.socket.connect", side_effect=AssertionError("禁止联网")), \
                 patch("os.path.isfile", side_effect=lambda p: Path(p) not in paths[:i] and isfile(p)):
                spec.loader.exec_module(module)
            self.assertEqual(Path(module.CKPT_PATH), paths[i])
            self.assertEqual(Path(module.JEPAFullExplorer.__init__.__defaults__[0]), paths[i])

    def test_temporal_isolation(self):
        if not (CACHE / "split.json").exists():
            self.skipTest("当前副本没有本地抽帧缓存")
        split = json.loads((CACHE / "split.json").read_text())
        with np.load(CACHE / "train.npz") as a, np.load(CACHE / "blind.npz") as b:
            self.assertLess(a["time"].max(), split["cut"])
            self.assertGreaterEqual(b["time"].min(), split["cut"])
            self.assertLess(a["frame"].max(), b["frame"].min())
            for ds, n, views in ((a, 414, 3), (b, 104, 1)):
                ids, counts = np.unique(ds["frame"], return_counts=True)
                self.assertEqual(len(ids), n)
                self.assertTrue(np.all(counts == views))
                self.assertEqual(ds["depth_mm"].shape, (n*views, 144, 192))
                self.assertTrue((ds["depth_mm"] > 0).all())
                c = ds["clear"]
                self.bounded(c)
                np.testing.assert_array_equal(ds["risk"], (c[:, 1] < .21) | (c.min(1) < .15))

    def test_video_stream(self):
        # 解析顶层容器，避免把视频载荷里偶然出现的 moov 字符误认为快启索引。
        size = DEMO.stat().st_size
        atoms = []
        with DEMO.open("rb") as f:
            while f.tell() < size:
                start = f.tell()
                length, kind = struct.unpack(">I4s", f.read(8))
                if length == 1:
                    length = struct.unpack(">Q", f.read(8))[0]
                if length == 0:
                    length = size-start
                self.assertTrue(8 <= length <= size-start)
                atoms.append(kind)
                f.seek(start+length)
        self.assertLess(atoms.index(b"moov"), atoms.index(b"mdat"))
        ff = imageio_ffmpeg.get_ffmpeg_exe()
        res = subprocess.run([ff, "-nostdin", "-hide_banner", "-xerror", "-i", str(DEMO),
                              "-map", "0:v:0", "-f", "null", "-"], capture_output=True, check=True)
        log = res.stderr.decode(errors="replace")
        self.assertRegex(log, r"Video: h264[^\n]*yuv420p[^\n]*1600x900[^\n]*24 fps")
        count = int(re.findall(r"frame=\s*(\d+)", log)[-1])
        self.assertGreater(count, 24*30)
        cap = cv2.VideoCapture(str(DEMO))
        try:
            self.assertEqual(int(cap.get(cv2.CAP_PROP_FRAME_COUNT)), count)
            if (CACHE / "demo_metrics.json").exists():
                meta = json.loads((CACHE / "demo_metrics.json").read_text(encoding="utf-8"))
                self.assertEqual(count, meta["sim_steps"] + 1 + meta["hold_frames"])
                self.assertEqual(meta["collisions"], 0)
                self.assertEqual(meta["seen_reachable_cells"], meta["reachable_cells"])
                self.assertLess(meta["home_error_m"], 1e-6)
                self.assertGreater(meta["changed_rollouts"], 0)
        finally:
            cap.release()


if __name__ == "__main__":
    unittest.main()
