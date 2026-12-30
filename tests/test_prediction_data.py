"""Synthetic fixtures are confined to temporary directories. No flight connections."""

import csv
import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from tools import prediction_data as pd


def rows(n, boot=81, seq=1):
    return [dict(ms=5000 + i*20, dtUs=1117, execUs=573, pxMm=1, pyMm=-2, altEst=470,
                 roll=-0.3, pitch=0.2, yaw=1.0, vb=3750, thr=0, flowSeq=100+i*2,
                 tofSeq=200+i, fdx=-i, fdy=i, fq=130, trustPct=95, eff=534, hov=1,
                 arm=1, fault=0, boot=boot, seq=seq, axMg=i, ayMg=0, azMg=1000,
                 gxMdps=0, gyMdps=-i, gzMdps=20, m0=501+i, m1=530, m2=524, m3=526,
                 imuAge=0, flowAge=4, tofAge=8, rangeMm=471, altCm=45)
            for i in range(n)]


class PredictionDataTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.valid = self.csv("b.csv", rows(35, boot=82))

    def csv(self, name, data, header=None):
        path = self.root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("w", encoding="utf-8-sig", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=header or pd.HEADER, extrasaction="ignore")
            writer.writeheader()
            writer.writerows(data)
        return path

    def build(self, data):
        return pd.build([self.csv("a.csv", data)], [self.valid])

    def test_cli_archive_alignment_units_and_split(self):
        first = self.csv("a.csv", rows(40))
        target = self.root / "offline" / "samples.npz"
        with patch.object(sys, "argv", ["prediction_data", "--train", str(first),
                                        "--validation", str(self.valid), "--out", str(target)]):
            pd.main()
        with np.load(target, allow_pickle=False) as pairs:
            meta = json.loads(pairs["metadata"].item())
            self.assertEqual(pairs["train_x"].shape, (2, 25, 18))
            self.assertEqual(pairs["train_y"].shape, (2, 10, 11))
            self.assertEqual(pairs["validation_x"].shape, (1, 25, 18))
            self.assertEqual(meta["input_fields"][-4:], ["m0", "m1", "m2", "m3"])
            self.assertEqual(meta["input_units"][-4:], ["permille"]*4)
            self.assertFalse(set(meta["target_fields"]) & {"m0", "m1", "m2", "m3", "eff", "thr"})
            np.testing.assert_array_equal(pairs["train_x"][0, :, 0], np.arange(25))
            np.testing.assert_array_equal(pairs["train_x"][0, :, -4], np.arange(501, 526))
            np.testing.assert_array_equal(pairs["train_y"][0, :, 0], np.arange(25, 35))
            np.testing.assert_array_equal(pairs["train_ms"][0], 5000 + np.arange(35)*20)
            self.assertEqual(pairs["train_origin"].tolist(), [[0, 81, 1, 2], [0, 81, 1, 7]])
            self.assertEqual(pairs["validation_origin"].tolist(), [[1, 82, 1, 2]])
            self.assertTrue(pairs["train_target_valid"].all())

    def test_v25_diagnostics_do_not_change_the_input_contract(self):
        data = rows(35)
        expected = self.build(data)
        data[8].update(camSeq=3, camMs=5100, visDx=-1.25, visDy=0, visConf=76.2, visEdges=503)
        path = self.csv("extended.csv", data, pd.HEADER_V25)
        got = pd.build([path], [self.valid])
        for key in ("train_x", "train_y", "train_target_valid"):
            np.testing.assert_array_equal(expected[key], got[key])
        lines = path.read_text(encoding="utf-8-sig").splitlines()
        lines[7] = lines[7].rsplit(",", 1)[0]
        path.write_text("\n".join(lines), encoding="utf8")
        with self.assertRaisesRegex(ValueError, "no continuous"):
            pd.build([path], [self.valid])

    def test_future_never_enters_context(self):
        data = rows(35)
        original = self.build(data)
        data[25].update(azMg=1400, m0=870, altEst=610)
        changed = self.build(data)
        np.testing.assert_array_equal(original["train_x"], changed["train_x"])
        self.assertEqual(np.count_nonzero(original["train_y"] != changed["train_y"]), 1)

    def test_rows_never_bridge_faults_gaps_corruption_or_resets(self):
        for field, value in (("arm", 0), ("fault", 1), ("boot", 1000), ("seq", 2),
                             ("axMg", "NaN"), ("roll", "inf"), ("gyro", None),
                             ("altEst", 8), ("rangeMm", 0), ("m1", 981), ("m3", 0),
                             ("imuAge", 16), ("flowAge", 90), ("tofAge", 61), ("fq", -1),
                             ("flowSeq", 132), ("tofSeq", 216), ("ms", 5320), ("ms", 5200),
                             ("ms", 5400), ("ms", 5334)):
            with self.subTest(field=field, value=value):
                data = rows(35)
                if field == "gyro":
                    del data[17]["gxMdps"]
                else:
                    data[17][field] = value
                with self.assertRaisesRegex(ValueError, "no continuous"):
                    self.build(data)

    def test_recovery_starts_a_new_segment(self):
        data = rows(71)
        data[35]["arm"] = 0
        pairs = self.build(data)
        self.assertEqual(pairs["train_origin"][:, 3].tolist(), [2, 38])
        self.assertEqual(json.loads(pairs["metadata"].item())["files"][0]["rejected"], {"arm": 1})
        data = rows(35) + rows(35, seq=2) + rows(35, boot=88)
        pairs = self.build(data)
        self.assertEqual(pairs["train_origin"][:, 1:3].tolist(), [[81, 1], [81, 2], [88, 1]])

    def test_held_tof_is_not_a_fresh_label(self):
        data = rows(35)
        data[25].update(tofSeq=data[24]["tofSeq"], tofAge=data[24]["tofAge"]+20)
        valid = self.build(data)["train_target_valid"]
        self.assertFalse(valid[0, 0, pd.SENSORS.index("rangeMm")])
        self.assertEqual(np.count_nonzero(~valid), 1)
        data[25]["rangeMm"] += 1
        with self.assertRaisesRegex(ValueError, "no continuous"):
            self.build(data)

    def test_zero_quality_masks_motion_not_quality(self):
        data = rows(35)
        data[3]["fq"] = data[28]["fq"] = 0
        pairs = self.build(data)
        for value, mask in (("train_x", "train_input_valid"), ("train_y", "train_target_valid")):
            valid = pairs[mask]
            self.assertEqual(np.count_nonzero(~valid), 2)
            for key in ("fdx", "fdy", "fq"):
                col = pd.SENSORS.index(key)
                self.assertEqual(valid[0, 3, col], key == "fq")
                self.assertEqual(pairs[value][0, 3, col], 0)
            self.assertEqual(pairs[value][0, 4, pd.SENSORS.index("fq")], 130)

    def test_flow_coverage_per_side_of_forecast(self):
        for bad in (range(13), range(25, 31), range(35)):
            data = rows(35)
            for i in bad:
                data[i]["fq"] = 0
            with self.assertRaisesRegex(ValueError, "low flow windows=1"):
                self.build(data)
        data = rows(35)
        for i in [*range(12), *range(25, 30)]:
            data[i]["fq"] = 0
        self.assertEqual(len(self.build(data)["train_x"]), 1)

    def test_overlapping_exports_and_bench_inputs_are_refused(self):
        with self.assertRaisesRegex(ValueError, "repeated boot/seq"):
            pd.build([self.csv("copy.csv", rows(35, boot=82))], [self.valid])
        for name in ("sim-records/a.csv", "simulated.csv", "low15_2026.csv", "手持.csv"):
            with self.subTest(name=name), self.assertRaisesRegex(ValueError, "airborne"):
                pd.build([self.csv(name, rows(35))], [self.valid])
        for fields in (pd.HEADER[:21], pd.HEADER + ["simulated"], pd.HEADER + ["positionSource"]):
            with self.assertRaisesRegex(ValueError, "header"):
                pd.build([self.csv("other.csv", rows(35), fields)], [self.valid])

    def test_no_usable_split(self):
        with self.assertRaisesRegex(ValueError, "validation"):
            pd.build([self.valid], [])
        with self.assertRaisesRegex(ValueError, "positive"):
            pd.build([], [], stride=0)
        with self.assertRaisesRegex(ValueError, "no continuous"):
            self.build(rows(34))


if __name__ == "__main__":
    unittest.main()
