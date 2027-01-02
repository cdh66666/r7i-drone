"""纯离线验收。编译两版控制器，复核原始轨迹、录像闭环和对比成片。"""
from contextlib import closing
from pathlib import Path
import sys
import unittest

import imageio_ffmpeg
import numpy as np
import pandas as pd

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sim import run, v81, video_v81, stress_v81

if __package__:
    from .test_v81_recorder import RecorderTests
else:
    from test_v81_recorder import RecorderTests


class ControlTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.traces = {}
        for version in ("v80", "v81"):
            with run.build(terrain=True, baseline=version == "v80") as fly:
                for name in ("normal", "shift", "terrain"):
                    script = v81.scenario(name)
                    cls.traces[version, name] = fly(script, **run.GOOD)
                if version == "v81":
                    cls.flat = fly(v81.scenario("terrain")[:1550], **run.GOOD, baroHz=0)
                    cls.stress = pd.DataFrame(stress_v81.trials(fly))
                    cls.replay = fly(stress_v81.manual(), **run.GOOD)
                    for name in ("normal", "shift"):
                        cls.traces["偏置", name] = fly(v81.scenario(name), **run.GOOD, azPad=.064, azAir=.092)

    def test_compiled_inputs_and_trajectories(self):
        for (version, name), trace in self.traces.items():
            with self.subTest(version=version, scene=name):
                self.assertEqual(len(trace), len(v81.scenario(name)))
                self.assertTrue(np.isfinite(trace.values).all())
                self.assertTrue(trace[["m0", "m1", "m2", "m3"]].isin(range(981)).all().all())
                if version == "偏置":
                    continue
                saved = pd.read_csv(v81.OUT / f"{version}_{name}.csv")
                np.testing.assert_allclose(trace, saved[trace.columns], rtol=1e-7, atol=1e-7)
        self.assertEqual(len(self.replay), len(stress_v81.manual()))
        self.assertLessEqual(self.replay[["trueR", "trueP"]].abs().to_numpy().max(), 8.5)

    def test_trim_heading_and_limits(self):
        for version in ("v81", "偏置"):
            with self.subTest(version=version):
                self.check_handling(version)

    def check_handling(self, version):
        for name, limit in (("normal", 8.5), ("shift", 11.5)):
            data = self.traces[version, name]
            h = v81.handling(data)
            self.assertAlmostEqual(h["yaw"], 180., delta=.5)
            self.assertLessEqual(max(h["tilt"], h["tiltEst"]), limit)
            self.assertLessEqual(h["takeoff"], .52)
            for key, threshold in (("stdR", .26), ("stdP", .25), ("rms", .065)):
                self.assertLessEqual(h[key], threshold)
            for t in (1199, 3999):
                self.assertAlmostEqual(data.trimR.iloc[t], 1.4, delta=.25)
                self.assertAlmostEqual(data.trimP.iloc[t], 1., delta=.25)
            for phase in ("before", "after"):
                for pair in ("AD", "WS"):
                    for metric in ("cruise", "tilt", "peak"):
                        with self.subTest(mode=name, phase=phase, axis=pair, metric=metric):
                            self.assertLess(h[phase][pair][metric], 5.)
                for key in "WASD":
                    axis = h[phase][key]
                    self.assertLess(axis["rebound"], 2.)
                    if name == "normal":
                        self.assertTrue(.50 <= axis["cruise"] <= .60)

    def test_two_edges_ramp_and_baro_loss(self):
        self.assertEqual(len(self.flat), 1550)
        self.assertLess(np.ptp(self.flat.z.iloc[1050:].to_numpy()), .05)
        for trace in (self.flat, self.traces["v81", "terrain"]):
            self.assertAlmostEqual(trace.terrainEst.iloc[1250], .40, delta=.025)
            self.assertAlmostEqual(trace.terrainEst.iloc[1500], 0., delta=.025)
        d = self.traces["v81", "terrain"]
        self.assertAlmostEqual(d.terrainEst.iloc[1800], .25, delta=.04)
        self.assertAlmostEqual(d.terrainEst.iloc[2075], 0., delta=.04)
        self.assertEqual(len(self.stress), 228)
        self.assertTrue(self.stress.complete.all())
        for name in ("step", "ramp"):
            for metric in ("swing", "swingEst"):
                self.assertLess(self.stress[name+"_"+metric].max(), .05)
            self.assertLess(self.stress[name+"_spike"].max(), 5.)


class MovieTests(unittest.TestCase):
    def test_h264_and_rendered_frames(self):
        path = video_v81.OUTPUT
        with path.open("rb") as stream:
            head = stream.read(512*1024)
        self.assertEqual(head[4:8], b"ftyp")
        self.assertLess(head.index(b"moov"), head.index(b"mdat"))
        self.assertIn(b"crf=18.0", head)
        self.assertIn(b"x264 - core", head)
        count, duration = imageio_ffmpeg.count_frames_and_secs(path)
        self.assertEqual(count, video_v81.DURATION * 30)
        self.assertAlmostEqual(duration, video_v81.DURATION, delta=1/30)
        indices = [t*30 for t in (7, 30, 47, 56, 63, 69, 74, 84)]
        selector = "select=" + "+".join(f"eq(n\\,{i})" for i in indices)
        opts = ["-vf", selector, "-fps_mode", "passthrough"]
        film = video_v81.Film()
        with closing(imageio_ffmpeg.read_frames(path, input_params=["-xerror"], output_params=opts)) as frames:
            meta = next(frames)
            self.assertEqual(meta["codec"], "h264")
            self.assertTrue(meta["pix_fmt"].startswith("yuv420p"))
            self.assertEqual(meta["source_size"], (1600, 900))
            self.assertEqual(meta["fps"], 30)
            for i in indices:
                expected = np.asarray(film.frame(i), dtype=np.int16)
                actual = np.frombuffer(next(frames), dtype=np.uint8).reshape(expected.shape)
                self.assertLess(np.abs(actual - expected).mean(), 5)
            self.assertIsNone(next(frames, None))


if __name__ == "__main__":
    unittest.main()
