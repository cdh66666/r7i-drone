"""Recorder transitions and offline data integrity. No network access."""

import csv
import json
import tempfile
import unittest
from pathlib import Path

from recorder import Recorder
from gcs_server import Station
from tools.sim_console import SimTransport, SimStation


class CaptureTest(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.rec = Recorder(Path(self.folder.name))

    def test_capture(self):
        self.rec.start()
        frame = dict(arm=0, thr=0, m=[0] * 4, positionSource="udp", positionSampleNs=4, px=0.0012, fq=0)
        self.rec.sample(frame)
        self.rec.sample(frame)
        self.rec.sample(dict(frame, positionSampleNs=8, px=-0.0004, fq=90))
        summary = self.rec.stop()
        self.assertEqual((summary["n"], summary["zeroQuality"]), (2, 1))
        with self.rec.path.open(encoding="utf-8-sig") as f:
            rows = list(csv.DictReader(f))
        self.assertEqual([float(row["px"]) for row in rows], [0.0012, -0.0004])
        self.assertTrue(all(row["positionSource"] == "udp" for row in rows))
        self.assertFalse(summary["active"])

    def test_no_cross_session(self):
        self.rec.start()
        with self.assertRaises(ValueError):
            self.rec.sample(dict(arm=1, thr=0))
        path = self.rec.path
        self.rec.stop()
        self.rec.start()
        self.assertNotEqual(self.rec.path, path)
        self.assertEqual(self.rec.stop()["n"], 0)

    def test_simulation_has_its_own_source_label(self):
        t = [0.0]

        def now():
            return t[0]

        sim = SimTransport(now)
        station = SimStation(sim, self.rec, now)

        def poll():
            t[0] += 0.02
            fast, slow = sim.tick(station.next_packet(), station.recording)
            station.receive_udp(fast)
            station.receive_http(slow)

        t[0] = 3.0
        poll()
        self.assertTrue(station.snapshot()["simulated"])
        real = Station(sim, clock=now)
        real.receive_udp(sim.tick("PING", False)[0])
        self.assertNotIn("simulated", real.snapshot())
        station.flow_action(True)
        for _ in range(10):
            poll()
        self.assertEqual(station.flow_action(False)["n"], 10)
        with self.rec.path.open(encoding="utf-8-sig") as f:
            self.assertTrue(all(x["positionSource"] == "simulated" for x in csv.DictReader(f)))

    def test_historical_data(self):
        folder = Path(__file__).resolve().parents[1] / "web"
        flight, bench = json.loads((folder / "evidence.json").read_text(encoding="utf8"))
        rows = flight["frames"]
        self.assertEqual(len(rows), 114)
        self.assertEqual(max(d["altEst"] for d in rows), 158)
        self.assertFalse(any("px" in d for d in rows))
        self.assertEqual(rows[-1]["ms"] - next(d["ms"] for d in rows if d["altEst"] >= 40), 668)
        self.assertEqual(len(bench["frames"]), 174)
        self.assertEqual(bench["frames"][-1]["ms"], 20900)
