"""In-memory traces of the V2.3 receive backlog. Never creates a socket."""

from collections import deque
import json
import unittest
from unittest.mock import Mock

import gcs_server as g
from test_gcs import packet


class FakeDatagrams:
    def __init__(self):
        self.rx = deque()
        self.ops = []
        self.sent = []

    def setblocking(self, enabled):
        if enabled:
            raise AssertionError("Emergency commands must not wait on a blocking receive")

    def sendto(self, wire, peer):
        self.sent.append(wire.decode("ascii"))
        self.ops.append(self.sent[-1])

    def recvfrom(self, size):
        self.ops.append("recv")
        if self.rx:
            return json.dumps(self.rx.popleft()).encode(), g.Radio.peer
        raise BlockingIOError


class LagTest(unittest.TestCase):
    def setUp(self):
        self.now = 10.0
        self.s = g.Station(Mock(), clock=lambda: self.now)
        self.sock = FakeDatagrams()
        self.radio = g.Radio(self.s, self.sock)

    def warmup(self, end_ms=3000):
        end = self.now
        for i in range(60, -1, -1):
            self.now = end - i * .020
            self.sock.rx.append(packet(ms=end_ms - i * 20))
            self.radio.drain()
        self.assertTrue(self.s.snapshot()["canArm"])

    def arm(self):
        self.warmup()
        def airborne(path, timeout):
            return self.s.receive_udp(packet(arm=1, seq=101, ms=3001))

        self.s.transport.post.side_effect = airborne
        self.s.arm("testing", self.s.snapshot()["armToken"])
        self.s.motion("testing", 101, 1, (0, 0, 0, 1, 0, 45))

    def advance(self, ms):
        self.now += ms / 1000
        self.radio.step()

    def ack(self, frame, **overrides):
        p = packet(ms=3002 + 20 * (frame - 1), arm=1, hov=1, seq=101, frame=frame, m=[400] * 4)
        return {**p, **overrides}

    def test_backlog_drains_before_publication(self):
        self.arm()
        self.radio.step()
        for _ in range(10):
            self.advance(21)
        self.assertEqual(self.s.tx_frame, 11)
        # Ten earlier packets, an out-of-order reply, a duplicate and an impossible frame.
        self.sock.rx.extend(self.ack(i) for i in range(1, 12))
        self.sock.rx.extend([self.ack(5), self.ack(11), self.ack(90)])
        self.advance(6)
        d = self.s.snapshot()
        self.assertEqual(d["frame"], 11)
        self.assertEqual(d["frameLag"], 0)
        self.assertEqual(d["droppedUdp"], 13)
        self.assertEqual(d["rttMs"], 6.0)
        self.assertFalse(self.sock.rx)
        received_frames = [
            row["frame"] for row in self.s.events.queue if row["event"] == "TEL" and row["frame"]
        ]
        self.assertEqual(received_frames, [11])

    def test_lag_is_not_the_latency_of_the_last_send(self):
        self.arm()
        self.radio.step()
        for _ in range(9):
            self.advance(21)
        self.sock.rx.append(self.ack(1))
        self.advance(2)
        d = self.s.snapshot()
        self.assertEqual(d["frameLag"], 9)
        self.assertEqual(d["ackDelayMs"], 191.0)
        self.assertIsNone(d["rttMs"])
        self.assertGreaterEqual(d["positionAgeMs"], 191)
        self.assertGreaterEqual(d["udpAgeMs"], 191)
        # Echoing an already acknowledged frame in a later snapshot is
        # not a new command acknowledgment or a heartbeat from the pilot.
        self.sock.rx.append(self.ack(1, ms=3190))
        self.advance(30)
        self.assertEqual(self.s.raw["ms"], 3002)
        self.assertGreaterEqual(self.s.snapshot()["positionAgeMs"], 221)
        self.sock.rx.append(self.ack(11, ms=3223))
        self.advance(5)
        self.assertEqual(self.s.snapshot()["rttMs"], 5.0)

    def test_stop_preempts_queued_flight_frames(self):
        self.arm()
        self.radio.step()
        for _ in range(8):
            self.advance(21)
        self.sock.rx.extend(self.ack(i) for i in range(1, 10))
        self.sock.ops.clear()
        with self.s.cv:
            self.s.stop_locked("test")
        self.advance(1)
        self.assertEqual(self.sock.ops[0], "STOP=102")
        self.assertFalse(self.s.snapshot()["stopConfirmed"])
        self.sock.rx.extend([packet(ms=3175, seq=102), self.ack(9, ms=3178)])
        self.advance(6)
        self.assertTrue(self.s.snapshot()["stopConfirmed"])
        self.assertIsNone(self.s.snapshot()["rttMs"])
        self.assertEqual(self.s.next_packet(), "PING")

    def test_forced_descent_still_visible_on_repeated_frame(self):
        self.arm()
        self.radio.step()
        self.sock.rx.append(self.ack(1))
        self.advance(3)
        self.sock.rx.append(self.ack(1, ms=3100, hov=2, fault=7))
        self.advance(101)
        d = self.s.snapshot()
        self.assertEqual((d["cmdHover"], d["fault"]), (2, 7))
        self.assertIsNone(d["rttMs"])
        self.assertGreaterEqual(d["udpAgeMs"], 101)

    def test_ping_is_not_timed_and_old_position_does_not_rearm(self):
        self.warmup()
        self.sock.rx.append(packet(ms=3020))
        self.advance(430)
        view = self.s.snapshot()
        self.assertFalse(view["canArm"])
        self.assertIsNone(view["px"])
        self.assertEqual(view["udpAgeMs"], 410)
        self.assertIsNone(view["rttMs"])
        self.sock.rx.append(packet(ms=3440))
        self.advance(10)
        self.assertFalse(self.s.snapshot()["canArm"])
        self.now += 1.22
        self.warmup(4660)

    def test_reboot_and_device_wrap(self):
        self.sock.rx.append(packet(ms=0xFFFFFFF0))
        self.radio.step()
        self.sock.rx.extend([packet(ms=4), packet(ms=0xFFFFFFFE)])
        self.advance(22)
        self.assertEqual(self.s.raw["ms"], 4)
        self.assertEqual(self.s.snapshot()["udpAgeMs"], 2)
        self.sock.rx.extend([packet(ms=80, boot=43, seq=0), packet(ms=9000)])
        self.advance(21)
        self.assertEqual(self.s.boot, 43)
        self.assertFalse(self.s.snapshot()["canArm"])

    def test_legacy_has_no_echo_and_stays_read_only(self):
        self.sock.rx.extend([packet(proto=1, yaw=5), packet(proto=1, yaw=8)])
        self.radio.step()
        d = self.s.snapshot()
        self.assertEqual(d["yaw"], 8)
        self.assertIsNone(d["rttMs"])
        self.assertTrue(d["observationOnly"])
        self.assertFalse(d["canArm"])

    def test_idle_after_reboot_does_not_ack_pending_stop(self):
        self.arm()
        with self.s.cv:
            self.s.stop_locked("test")
        self.sock.rx.append(packet(boot=43, ms=100, seq=0))
        self.radio.step()
        self.assertFalse(self.s.stop_confirmed)
        self.assertEqual(self.s.stop_seq, 102)
        self.sock.rx.append(packet(boot=43, ms=120, seq=102))
        self.advance(20)
        self.assertTrue(self.s.stop_confirmed)

    def test_queued_activity_aborts_bench_even_when_latest_is_idle(self):
        self.s.recorder = Mock()
        self.sock.rx.append(packet())
        self.radio.step()
        self.s.flow_action(True)
        self.sock.rx.extend([packet(ms=3020, seq=101, arm=1), packet(ms=3040, seq=102)])
        self.advance(45)
        self.assertFalse(self.s.recording)
        self.s.recorder.stop.assert_called_once()
        self.s.recorder.sample.assert_not_called()

    def test_burst_exceeding_pass_budget_remains_unpublished_until_drained(self):
        self.sock.rx.extend(packet(ms=3000 + i) for i in range(70))
        self.radio.step()
        self.assertFalse(self.s.snapshot()["online"])
        self.advance(4)
        self.assertEqual(self.s.raw["ms"], 3069)
        self.assertEqual(self.s.raw["droppedUdp"], 69)


if __name__ == "__main__":
    unittest.main()
