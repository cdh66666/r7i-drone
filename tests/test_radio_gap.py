"""V2.4 lease regression tests. Use only synthetic datagrams and injected clocks."""

import unittest
from unittest.mock import Mock

import gcs_server as g
from test_gcs import packet
from test_link_lag import FakeDatagrams

NEUTRAL = (0, 0, 0, 1, 0, 45)
FORWARD = (0, 0, -60, 1, 0, 45)


class GapTest(unittest.TestCase):
    def setUp(self):
        self.now = 10.0
        self.s = g.Station(Mock(), clock=lambda: self.now)
        self.sock = FakeDatagrams()
        self.radio = g.Radio(self.s, self.sock)

    def feed(self, *packets):
        self.sock.rx.extend(packets)
        self.radio.drain()

    def warmup(self, coalesce_every=0):
        for i in range(61):
            self.now = 8.8 + i * 0.020
            ms = 1800 + 20 * i
            if coalesce_every and i % coalesce_every == 0:
                self.feed(packet(ms=ms - 4), packet(ms=ms))
            else:
                self.feed(packet(ms=ms))

    def test_preflight_gate_rejects_single_stale_gapped_or_backlogged_frames(self):
        self.feed(packet())
        self.assertFalse(self.s.snapshot()["canArm"])
        self.now += 0.200
        self.feed(packet(ms=3200))
        self.assertFalse(self.s.snapshot()["canArm"])
        for i in range(1, 62):
            self.now += 0.020
            self.feed(packet(ms=3195 + 20 * i), packet(ms=3200 + 20 * i))
        d = self.s.snapshot()
        self.assertFalse(d["canArm"])
        self.assertGreater(d["linkDropPct"], 25)
        self.s.transport.post.assert_not_called()

    def test_preflight_accepts_intermittent_coalescing_not_a_stale_or_rebooted_feed(self):
        self.warmup(5)
        self.assertTrue(self.s.snapshot()["canArm"])
        self.now += 0.110
        self.assertFalse(self.s.snapshot()["canArm"])
        self.feed(packet(boot=123, ms=3010))
        self.assertFalse(self.s.snapshot()["canArm"])

    def launch(self, command=NEUTRAL):
        self.warmup()

        def arm(path, timeout):
            self.feed(packet(ms=3001, seq=101, arm=1))
            return True

        self.s.transport.post.side_effect = arm
        self.s.arm("pilot", self.s.snapshot()["armToken"])
        self.s.motion("pilot", 101, 1, command)
        self.s.tx_frame = 58
        self.radio.transmit()
        for ms in [25, 50]:
            self.now = 10 + ms / 1000
            self.radio.transmit()
        self.now = 10.075
        self.feed(self.ack(59, 3048))
        # Match the end of flight_20261230_155258: 59 last acked,
        # 70 already transmitted, browser still polling as the primary.
        for i in range(9):
            self.now = 10.08 + i * 0.030
            self.s.snapshot("pilot")
            self.radio.transmit()
        self.assertEqual(self.s.tx_frame, 70)
        self.now = 10.424
        self.radio.step()
        d = self.s.snapshot("pilot")
        self.assertEqual(d["udpAgeMs"], 424)
        self.assertTrue(d["owner"] and d["controlPaused"] and d["requiresNeutral"])
        self.assertEqual(self.sock.sent[-1], "PING")
        self.assertEqual(self.s.cmd, NEUTRAL)
        with self.assertRaises(g.Rejected):
            self.s.motion("pilot", 101, 2, FORWARD)

    def ack(self, frame, ms, **kwargs):
        p = packet(arm=1, seq=101, ms=ms, frame=frame, hov=1, m=[500] * 4, altEst=100)
        return {**p, **kwargs}

    def test_measured_424_plus_73_recovery_requires_fresh_neutral_and_ack(self):
        self.launch()
        self.now += 0.073
        # The device clock advanced by 408 ms. A queued THR was received
        # at the aircraft. Nothing may replay a direction or a climb.
        self.feed(self.ack(60, 3456))
        d = self.s.snapshot("pilot")
        self.assertTrue(d["owner"] and d["requiresNeutral"])
        self.assertFalse(d["controlPaused"])
        self.assertTrue(d["feedbackOnly"])
        for key in ("rttMs", "ackDelayMs", "positionSampleNs", "px", "py"):
            self.assertIsNone(d[key])
        self.assertEqual(self.s.next_packet(), "PING")
        self.now = 10.520
        for revision, cmd in [(0, FORWARD), (1, FORWARD), (1, (0, 0, 0, 1, 0, 50))]:
            with self.assertRaises(g.Rejected):
                self.s.motion("pilot", 101, 2, cmd, revision)
        self.s.motion("pilot", 101, 3, NEUTRAL, d["recoveryId"])
        self.radio.transmit()
        self.assertEqual(self.sock.sent[-1], "THR=0,0,0,1,0,45,101,71,42")
        with self.assertRaises(g.Rejected):
            self.s.motion("pilot", 101, 4, FORWARD, 1)
        self.now = 10.550
        self.feed(self.ack(71, 3537))
        self.assertFalse(self.s.snapshot("pilot")["requiresNeutral"])
        with self.assertRaises(g.Rejected):
            self.s.motion("pilot", 101, 5, FORWARD, 0)
        self.s.motion("pilot", 101, 5, FORWARD, 1)
        self.assertTrue(self.s.next_packet().startswith("THR=0,0,-60,1,0,45,"))
        events = [r["event"] for r in self.s.events.queue]
        self.assertIn("TELEMETRY_STALE", events)
        self.assertIn("RECOVERY_FEEDBACK", events)
        self.assertIn("LINK_RECOVERED", events)

    def test_expired_or_stale_board_packets_cannot_reopen_hover(self):
        self.launch()
        self.now = 10.45
        self.feed(self.ack(60, 3051))
        self.assertTrue(self.s.snapshot("pilot")["controlPaused"])
        self.now = 10.501
        self.feed(self.ack(61, 3490))
        self.assertFalse(self.s.snapshot("pilot")["owner"])
        self.assertEqual(self.s.next_packet(), "PING")
        with self.assertRaises(g.Rejected):
            self.s.motion("pilot", 101, 3, NEUTRAL, 1)

    def test_timeout_without_recovery_even_when_ui_polling(self):
        self.launch()
        self.now = 10.51
        self.assertEqual(self.s.next_packet(), "PING")
        self.assertFalse(self.s.snapshot("pilot")["owner"])
        self.assertIn("遥测恢复超时", self.s.release_reason)

    def test_same_frame_ping_can_report_state_but_never_extend_authority(self):
        self.launch()
        for i in range(4):
            self.now = 10.44 + i * 0.018
            self.feed(self.ack(59, 3430 + i * 18))
            d = self.s.snapshot("pilot")
            self.assertTrue(d["feedbackOnly"])
            self.assertFalse(d["controlPaused"])
            self.assertIsNone(d["rttMs"])
            self.assertEqual(self.s.next_packet(), "PING")
        self.now = 10.501
        self.assertFalse(self.s.snapshot("pilot")["owner"])

    def test_old_stick_does_not_move_recovery_deadline(self):
        self.launch(FORWARD)
        self.now = 10.45
        self.feed(self.ack(60, 3440))
        self.assertEqual(self.s.cmd, NEUTRAL)
        self.now = 10.501
        self.assertFalse(self.s.snapshot("pilot")["owner"])

    def test_pagehide_releases_immediately(self):
        self.launch()
        self.assertEqual(self.s.stop("pilot", "pagehide")["released"], 1)
        self.now += 0.02
        self.feed(self.ack(60, 3440))
        self.assertFalse(self.s.snapshot("pilot")["owner"])
        self.assertEqual(self.s.next_packet(), "PING")
        self.assertEqual(self.s.release_reason, "主控页面离开")

    def test_delayed_climb_cannot_be_replayed(self):
        self.launch()
        self.now += 0.02
        self.feed(self.ack(60, 3440, altCm=55))
        self.assertFalse(self.s.snapshot("pilot")["owner"])
        self.assertEqual(self.s.next_packet(), "PING")

    def test_cold_motor_feedback_cannot_restart_thrust(self):
        self.launch()
        self.now += 0.02
        self.feed(self.ack(60, 3440, m=[0] * 4))
        self.assertFalse(self.s.snapshot("pilot")["owner"])
        self.assertEqual(self.s.next_packet(), "PING")

    def test_stop_has_priority_during_recovery(self):
        self.launch()
        with self.s.cv:
            self.s.stop_locked("test")
        self.sock.ops.clear()
        self.sock.rx.append(self.ack(60, 3440))
        self.radio.step()
        self.assertEqual(self.sock.ops[0], "STOP=102")
        self.assertFalse(self.s.snapshot("pilot")["owner"])
        self.assertEqual(self.s.next_packet(), "STOP=102")

    def test_forced_descent_never_restores_hover(self):
        self.launch()
        self.now += 0.02
        self.feed(self.ack(59, 3440, hov=2, fault=1))
        self.assertEqual(self.s.cmd[3], 2)
        with self.assertRaises(g.Rejected):
            self.s.motion("pilot", 101, 4, NEUTRAL, 1)
        self.assertTrue(self.s.next_packet().startswith("THR=0,0,0,2,0,45,"))

    def test_background_http_is_only_paused_on_v25_during_flight(self):
        self.launch()
        for ver in ["r7i-hover-v2.4-frame", "r7i-hover-v2.5-link-extra", None]:
            self.s.extra["ver"] = ver
            self.assertTrue(g.background_http_allowed(self.s))
        self.s.extra["ver"] = "r7i-hover-v2.5-link"
        self.assertFalse(g.background_http_allowed(self.s))
        self.s.stop("pilot", "pagehide")
        self.assertFalse(g.background_http_allowed(self.s))
        self.now += 0.02
        self.feed(packet(ms=3440, seq=102))
        self.assertTrue(g.background_http_allowed(self.s))


if __name__ == "__main__":
    unittest.main()
