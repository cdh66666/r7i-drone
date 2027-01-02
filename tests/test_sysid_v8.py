"""从仓库根目录运行 python -B -m unittest discover -s tests -p test_sysid_v8.py。"""
from contextlib import closing
from functools import lru_cache
import json
from pathlib import Path
import re
import subprocess
import sys
import unittest

import imageio_ffmpeg
import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from sim import identify, run, video


def load(name):
    return json.loads((ROOT / "sim" / name).read_text(encoding="utf-8-sig"))


@lru_cache(maxsize=2)
def simulate(old):
    # 临时目录由构建器托管。只缓存轨迹，离开上下文即释放动态库。
    with run.build(old=old) as fly:
        traces = {}
        for condition, options in (("damaged", {}), ("good", run.GOOD)):
            traces[condition] = fly(run.standard(), **options)
            traces[condition + "_shift"] = fly(run.standard(.148), **options)
        script, ground, blackbox, start = run.recorded()
        traces["replay"] = run.replay(fly(script), ground, blackbox, start)
        traces["mc"] = run.sweep(fly, "v73" if old else "v80")
    return traces


class Identification(unittest.TestCase):
    def test_release_invariants(self):
        for name in ("tiny_jepa_s3.h", "flight_guard.h", "mounted_frame.h"):
            src = run.SRC / name
            baseline = subprocess.check_output(["git", "show", f"{run.BASE}:{src.relative_to(ROOT).as_posix()}"],
                                               cwd=ROOT)
            self.assertEqual(src.read_bytes().splitlines(), baseline.splitlines(), msg=name)
        main = (run.SRC / "main.cpp").read_text(encoding="utf8")
        self.assertIn("r7i-hover-v8.0-sysid-dji", main)
        levels = re.findall(r"gpio_set_level\(\(gpio_num_t\)r7i::PIN_LED,\s*(.*?)\);", main)
        self.assertTrue(levels and set(levels) == {"0"})
        for call in ("set_wb_mode(s, 0)", "set_whitebal(s, 1)", "set_awb_gain(s, 1)"):
            self.assertIn(call, main)
        for mode in (3, 4, 5):
            self.assertIn(f"visMode == {mode}", main)
        guard = (run.SRC / "flight_guard.h").read_text(encoding="utf8")
        controller = (run.SRC / "cf_ekf.h").read_text(encoding="utf8")
        self.assertIn("h.tofAge > 550", guard)
        self.assertIn("clampf(alt_sp_m, 0.15f, 1.20f)", controller)
        self.assertIn("alt_ref_m_ - 0.22f * dt", controller)

    def test_five_recordings(self):
        result = identify.summarize()
        saved = load("identification.json")
        self.assertEqual(result["raw"], {"n": 3726, "first": 103230, "last": 177730})
        self.assertEqual(result["air"], {"n": 3651, "first": 104230, "last": 177230})
        self.assertEqual(result["valid"], {"n": 3570, "first": 104610, "last": 175990})
        self.assertEqual(result["ground"]["neutral"], 1162)
        self.assertEqual(result["files"], saved["files"])
        self.assertEqual(set(result["stations"]), {"v73", "v72", "v51", "early"})
        for name, row in result["stations"].items():
            with self.subTest(version=name):
                expected = saved["stations"][name]
                for key in ("n", "neutral", "neutral_r", "neutral_p", "neutral_bias"):
                    self.assertAlmostEqual(row[key], expected[key], places=6)
                if name in ("v51", "early"):
                    self.assertLess(abs(row["neutral_bias"]), 2)
                else:
                    self.assertGreater(row["neutral_bias"], 35)
        for group in ("real", "fit"):
            for k, v in result[group].items():
                self.assertAlmostEqual(saved[group][k], v, delta=1e-4, msg=k)
        self.assertAlmostEqual(result["m0"]["quadratic"], .133, delta=.001)
        self.assertAlmostEqual(result["link"]["period"], 20, delta=.1)
        self.assertLess(max(result["m0"]["valid_max"]), 980)
        self.assertGreater(result["m0"]["saturated"], 0)
        # 核对原始地面时间轴与机载时基，防止漏帧被当作等间隔采样。
        self.assertAlmostEqual(result["ground_fft_resampled"]["hz"], result["real"]["hz"], delta=.002)
        self.assertAlmostEqual(result["ground_fft_naive"]["hz"], 2.51, delta=.01)
        for error in result["validation"].values():
            self.assertLess(max(error), .30)

    def test_original_replay_gate(self):
        real = load("identification.json")["real"]
        replay = simulate(True)["replay"]
        limits = dict(r=.20, p=.20, rlag=20, plag=20, hz=.25, bias=5, speed=.05)
        for key, limit in limits.items():
            with self.subTest(metric=key):
                self.assertAlmostEqual(real[key], replay[key], delta=limit)


class Comparison(unittest.TestCase):
    def test_recorded_summary(self):
        rows = load("results.json")
        self.assertEqual(rows["base"], run.BASE)
        self.assertEqual(rows["nominal"], run.DEFAULT)
        self.assertEqual(rows["good"], run.GOOD)
        for name, source in (("real", load("identification.json")["real"]),
                             ("replay73", simulate(True)["replay"]), ("replay80", simulate(False)["replay"])):
            for key, value in source.items():
                self.assertAlmostEqual(rows[name][key], value, delta=1e-5, msg=f"{name}.{key}")

    def test_compiled_trajectories(self):
        rows = load("results.json")
        for version in ("73", "80"):
            traces = simulate(version == "73")
            for condition, prefix in (("damaged", "v"), ("good", "good")):
                with self.subTest(version=version, condition=condition):
                    actual = traces[condition]
                    self.assertEqual(len(actual), 3200)
                    self.assertTrue(np.isfinite(actual.to_numpy()).all())
                    self.assertTrue(actual[identify.MOTORS].isin(range(981)).all().all())
                    csv = pd.read_csv(run.OUT / f"v{version}_{condition}.csv")
                    self.assertEqual(len(csv), len(actual))
                    # 逐行核对视频所用的轨迹和电机指令，容许导出时的小数舍入。
                    keys = ["t", "x", "y", "z", "vx", "vy", "roll", "pitch", *identify.MOTORS]
                    np.testing.assert_allclose(csv[keys], actual[keys], atol=1e-5, rtol=1e-6)
                    expected = run.score(actual)
                    shifted = run.score(traces[condition + "_shift"])
                    expected.update(shift=shifted["cruise"], shiftStop=shifted["stop"], shiftStart=shifted["start"])
                    for key, value in expected.items():
                        self.assertAlmostEqual(rows[prefix+version][key], value, delta=1e-5, msg=key)
        for prefix in ("v", "good"):
            old, new = rows[prefix+"73"], rows[prefix+"80"]
            for k in ("r", "p", "peak", "start"):
                self.assertLess(new[k], old[k], msg=prefix + k)
            self.assertGreater(new["cruise"], old["cruise"])
        self.assertTrue(.55 <= rows["v80"]["cruise"] <= .65)
        self.assertTrue(.85 <= rows["v80"]["shift"] <= 1.)
        self.assertLess(rows["v80"]["start"], 100)
        self.assertLess(max(rows["good80"]["r"], rows["good80"]["p"]), .30)

    def test_paired_monte_carlo(self):
        rows = load("results.json")
        table = pd.read_csv(ROOT / "sim/monte_carlo.csv")
        self.assertEqual(set(table.version), {"v73", "v80"})
        self.assertTrue(table.stable.isin([0, 1]).all())
        self.assertFalse(table.duplicated(["version", "case"]).any())
        conditions = ["loss", "timeScale", "inertiaR", "inertiaP", "flowNoise", "sag", "wind",
                      "cross", "drag", "height", "torqueR", "torqueP", "seed"]
        paired = []
        for version in ("73", "80"):
            sample = table[table.version == "v" + version].set_index("case").sort_index()
            self.assertGreaterEqual(len(sample), 100)
            paired.append(sample[conditions])
            # 逐组复算，包含旧版中止的工况，避免只比较幸存样本的汇总行。
            fresh = simulate(version == "73")["mc"].set_index("case").sort_index()
            pd.testing.assert_index_equal(sample.index, fresh.index)
            fields = conditions + ["stable", "r", "p", "cruise", "start", "stop", "peak", "tilt"]
            np.testing.assert_allclose(sample[fields], fresh[fields], rtol=1e-6, atol=1e-5, equal_nan=True)
            stable = sample[sample.stable == 1]
            summary = rows["mc"+version]
            self.assertEqual(summary["n"], len(sample))
            self.assertEqual(summary["stable"], len(stable))
            for key in ("r", "p", "cruise", "start", "stop", "rebound", "peak", "gust", "tilt"):
                self.assertTrue(np.isfinite(stable[key]).all())
                self.assertAlmostEqual(summary[key], stable[key].median(), delta=1e-5, msg=key)
                self.assertAlmostEqual(summary["p95"][key], stable[key].quantile(.95), delta=1e-5, msg=key)
        pd.testing.assert_frame_equal(*paired)
        self.assertTrue(np.isfinite(paired[0]).all().all())
        self.assertTrue((paired[0].nunique() > 1).all())
        self.assertEqual(rows["mc80"]["stable"], rows["mc80"]["n"])
        for key, limits in {"loss": (0, .15), "timeScale": (.6, 1.4),
                            "inertiaR": (.7, 1.3), "inertiaP": (.7, 1.3)}.items():
            np.testing.assert_allclose(paired[0][key].agg(["min", "max"]), limits, atol=1e-6)
        self.assertAlmostEqual(paired[0].flowNoise.max(), 2 * run.DEFAULT["flowNoise"])

    def test_encoded_comparison(self):
        path = ROOT / "records/videos/v73_vs_v80_sysid_sim_compare.mp4"
        self.assertTrue(path.is_file(), str(path))
        with path.open("rb") as stream:
            head = stream.read(512 * 1024)
        self.assertEqual(head[4:8], b"ftyp")
        self.assertGreater(head.find(b"moov"), 0)
        self.assertGreater(head.find(b"mdat"), head.find(b"moov"))
        self.assertGreater(head.find(b"x264 - core"), 0)
        self.assertGreater(head.find(b"crf=18.0"), 0)
        count, duration = imageio_ffmpeg.count_frames_and_secs(path)
        self.assertEqual(count, video.DURATION * 30)
        self.assertAlmostEqual(duration, video.DURATION, delta=1 / 30)
        # 全片解码并抽取六个阶段的画面，检查与本次轨迹重新绘制的帧是否相符。
        indices = [t * 30 for t in (7, 15, 27, 34, 41, 48)]
        selector = "select=" + "+".join(f"eq(n\\,{i})" for i in indices)
        opts = ["-vf", selector, "-fps_mode", "passthrough"]
        film = video.Film()
        with closing(imageio_ffmpeg.read_frames(path, input_params=["-xerror"], output_params=opts)) as frames:
            meta = next(frames)
            self.assertEqual(meta["codec"], "h264")
            self.assertTrue(meta["pix_fmt"].startswith("yuv420p"))
            self.assertEqual(meta["source_size"], (1600, 900))
            self.assertEqual(meta["fps"], 30)
            for i in indices:
                with self.subTest(frame=i):
                    reference = np.asarray(film.frame(i), dtype=np.int16)
                    frame = np.frombuffer(next(frames), dtype=np.uint8).reshape(900, 1600, 3)
                    self.assertLess(np.abs(frame - reference).mean(), 5)
            self.assertIsNone(next(frames, None))


if __name__ == "__main__":
    unittest.main()
