"""No hardware. Prove that hand measurements never include a simulated or armed sample."""

import csv
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import bench_server as b


def frame(yaw):
    return dict(arm=0, thr=0, vb=3725, yaw=yaw, roll=0, pitch=0, altEst=8, imuHz=895)


class YawBenchTest(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.b = b.Bench(Path(self.folder.name))

    def test_reject_non_idle_and_simulated_status(self):
        with patch.object(b, "HTTPConnection") as client:
            conn = client.return_value
            res = conn.getresponse.return_value
            res.status = 200
            for changes in [
                dict(simulated=True),
                dict(arm=1),
                dict(thr=300),
                dict(m=[0, 1, 0, 0]),
                dict(online=False),
            ]:
                res.read.return_value = json.dumps(
                    {**frame(0), "m": [0] * 4, "online": True, **changes}
                ).encode()
                self.assertIsNone(b.read_live())
            self.assertTrue(all(c.args == ("GET", "/api/state") for c in conn.request.call_args_list))

    def test_turn_directions_and_wrap(self):
        for sign, term in ((1, "手动右转读数为正"), (-1, "手动右转读数为负")):
            with patch.object(b.time, "monotonic", return_value=10):
                self.b.feed(frame(170), 10)
                self.b.start()
            for i in range(540):
                stage = i // 60
                target = {1: -30, 2: -30, 5: 30, 6: 30}.get(stage, 0)
                self.b.feed(frame((170 + target * sign + 180) % 360 - 180), 10 + i * 0.05)
            self.b.close()
            self.assertIn(term, self.b.msg)
            with (Path(self.folder.name) / self.b.file).open(encoding="utf-8-sig") as f:
                self.assertEqual(len(list(csv.DictReader(f))), 540)

    def test_shifted_zero_does_not_reverse_turn(self):
        with patch.object(b.time, "monotonic", return_value=10):
            self.b.feed(frame(0), 10)
            self.b.start()
        for i in range(540):
            target = (-0.4, 20.0, 20.1, -14, -14.1, -33.8, -33.8, -14.5, -14.5)[i // 60]
            self.b.feed(frame(target), 10 + i * 0.05)
        self.b.close()
        self.assertIn("左 +20.5° / 右 -19.7°", self.b.msg)
        self.assertIn("手动右转读数为负", self.b.msg)
        self.assertIn("-13.7°、-0.4°", self.b.msg)

    def test_no_recording_on_link_gap(self):
        with patch.object(b.time, "monotonic", return_value=6):
            self.b.feed(frame(0), 6)
            self.b.start()
        self.b.feed(frame(5), 7)
        self.assertFalse(self.b.view()["active"])
        self.assertEqual(len(self.b.rows), 0)
        self.assertIn("中断", self.b.msg)
