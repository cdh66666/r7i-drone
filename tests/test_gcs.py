"""Pure state, codec and request tests. No sockets, server, drone or filesystem I/O."""

from __future__ import annotations

from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, Mock, patch

import gcs_server as g


def packet(**changes):
    base = dict(
        proto=2,
        boot=42,
        ms=3000,
        seq=100,
        m=[0] * 4,
        arm=0,
        thr=0,
        hov=0,
        altCm=45,
        altEst=10,
        roll=0,
        pitch=0,
        yaw=0,
        vb=3740,
        fdx=2,
        fdy=-3,
        fq=0,
        flowAge=7,
        tofAge=9,
        imuAge=1,
        imuHz=896,
        flowSeq=200,
        tofSeq=100,
        px=0.002,
        py=-0.004,
        eff=0,
        fault=0,
        drive=1,
        bbOk=1,
        frame=0,
    )
    return {**base, **changes}


HOVER = (0, -10, 20, 1, -50, 45)
LAND = (0, 0, 0, 2, 0, 45)


class GroundStationTest(unittest.TestCase):
    def setUp(self):
        self.now = 10.0
        self.transport = Mock()
        self.rec = Mock()
        self.rec.status.return_value = {"n": 0}
        self.s = g.Station(self.transport, self.rec, clock=lambda: self.now)
        self.assertTrue(self.s.receive_udp(packet()))
        self.cid = "page-A"

    def arm(self):
        def respond(path, timeout):
            self.assertEqual(path, "/api/arm?on=1&seq=101&proto=2&boot=42")
            self.assertTrue(self.s.snapshot()["pending"])
            self.assertEqual(self.s.next_packet(), "PING")
            # Retired arm=0 cannot complete the handshake.
            self.s.receive_udp(packet(ms=3001))
            self.s.receive_udp(packet(ms=3002, arm=1, seq=101))
            return True

        self.transport.post.side_effect = respond
        reply = self.s.arm(self.cid, self.s.snapshot()["armToken"])
        self.assertEqual(reply["armSeq"], 101)
        self.assertTrue(self.s.snapshot(self.cid)["canHover"])

    def hover(self):
        self.arm()
        self.s.motion(self.cid, 101, 1, HOVER)
        self.s.receive_udp(packet(ms=3003, seq=101, arm=1, hov=1, m=[510] * 4, altEst=210))

    def test_frame_battery_and_blackbox_preflight(self):
        for field in ({"bbOk": 0}, {"batMv": 3000}, {"altEst": 60}, {"altEst": 90}):
            station = g.Station(self.transport, self.rec, clock=lambda: self.now)
            station.receive_udp(packet(**field))
            self.assertFalse(station.snapshot()["canArm"])

    def test_coordinate_range_is_not_a_manual_stick_range(self):
        self.hover()
        command = (0, 151, -1000, 1, 0, 45)
        with self.assertRaises(g.Rejected):
            self.s.motion(self.cid, 101, 2, command)
        self.s.receive_udp(packet(arm=1, ms=3004, seq=101, hov=1, visMode=3))
        self.s.motion(self.cid, 101, 3, command)
        self.assertEqual(self.s.cmd, command)

    def test_waits_for_registered_aircraft_before_starting_radio(self):
        self.s = g.Station(self.transport, self.rec, clock=lambda: self.now)
        with (
            # 自动发现早于 AirLink.check；离线测试不能探测真实设备。
            patch.object(g, "discover_drone_ip", return_value=g.DRONE_IP),
            patch("air_link.AirLink") as target,
            patch.object(g.threading, "Thread") as worker,
            patch.object(g.time, "sleep") as pause,
        ):
            target.return_value.check.side_effect = [None, OSError(), "192.168.4.2"]
            pause.side_effect = lambda seconds: worker.assert_not_called()
            g.start_when_connected(self.s)
            self.assertEqual(pause.call_count, 2)
            self.assertEqual(
                [a.kwargs["target"] for a in worker.call_args_list],
                [g.radio_loop, g.telemetry_loop, g.video_loop],
            )
            self.assertFalse(self.s.snapshot()["canArm"])
            self.assertIsNone(self.s.controller)

    def test_start_voltage_window(self):
        for mv in (0, 2999, 3000, 3001, 3110, 3412, 3449, 3450, 4230, 4231):
            for field in ("vb", "batMv"):
                with self.subTest(mv=mv, field=field):
                    station = g.Station(self.transport, self.rec, clock=lambda: self.now)
                    station.receive_udp(packet(armAboveMv=3000, armMaxMv=4230, **{field: mv}))
                    self.assertEqual(station.snapshot()["canArm"], 3000 < mv <= 4230)
        self.transport.post.assert_not_called()

    def test_legacy_board_or_incompatible_threshold(self):
        self.s.receive_http({"ver": "r7i-hover-v2.2-yaw-tof"})
        self.s.receive_udp(packet(ms=3010, batMv=3412))
        self.assertFalse(self.s.snapshot()["canArm"])
        self.s.receive_udp(packet(ms=3020, batMv=3412, armAboveMv=2990, armMaxMv=4230))
        self.assertFalse(self.s.snapshot()["canArm"])
        self.s.receive_udp(packet(ms=3030, batMv=3412, armAboveMv=3000, armMaxMv=4230))
        self.assertTrue(self.s.snapshot()["canArm"])

    def test_preflight(self):
        self.assertTrue(self.s.snapshot()["canArm"])  # fq=0 on the ground is normal
        for field, value in dict(
            ms=1550,
            arm=1,
            thr=10,
            m=[0, 0, 0, 1],
            imuAge=16,
            tofAge=151,
            flowAge=121,
            roll=15,
            pitch=-15,
            altEst=100,
            fault=1,
            drive=0,
            vb=3000,
            imuHz=0,
            tofSeq=0,
            flowSeq=0,
        ).items():
            with self.subTest(field=field):
                s = g.Station(self.transport)
                s.receive_udp(packet(**{field: value}))
                self.assertFalse(s.snapshot()["canArm"])
                with self.assertRaises(g.Rejected):
                    s.arm(self.cid, s.snapshot()["armToken"])
        self.transport.post.assert_not_called()

    def test_camera_alignment_is_one_way_and_deduplicated(self):
        self.hover()
        cam = dict(
            ms=3004,
            boot=42,
            seq=101,
            arm=1,
            camOk=1,
            camFrames=123,
            visDx=2,
            visDy=-3,
            visConf=68,
            visEdges=87,
        )
        for stamp, change in (
            (3020, {}),
            (3040, {}),
            (3060, {"boot": 99, "camFrames": 124}),
            (3080, {"camFrames": 125, "ms": 2070}),
        ):
            self.s.receive_http({**cam, **change})
            self.s.receive_udp(packet(ms=stamp, seq=101, arm=1, hov=1, m=[510] * 4, altEst=210))
        records = []
        while not self.s.events.empty():
            records.append(self.s.events.get_nowait())
        aligned = [v for v in records if v.get("camFrames") is not None]
        self.assertEqual(len(aligned), 1)
        self.assertEqual(
            (aligned[0]["cameraStateMs"], aligned[0]["visDx"], aligned[0]["visDy"]), (3004, 2, -3)
        )
        self.assertEqual(self.s.cmd, HOVER)
        self.assertNotIn("cameraPair", self.s.snapshot())

    def test_column_provenance(self):
        self.s.receive_http(dict(px=4, py=4, altEst=400, flowHz=99, arm=1, vb=0))
        view = self.s.snapshot()
        self.assertEqual((view["px"], view["altEst"], view["arm"]), (0.002, 10, 0))
        self.assertEqual(view["positionSource"], "udp")
        self.assertEqual(view["flowHz"], 99)
        self.now += 0.55
        self.assertIsNone(self.s.snapshot()["px"])
        self.now += 0.55
        offline = self.s.snapshot()
        self.assertIsNone(offline["arm"])
        self.assertFalse(offline["online"])
        self.assertFalse(offline["canArm"])

    def test_old_board_observe_only(self):
        # A legacy UDP record cannot turn cached zeroes into a position sample.
        d = {
            k: v
            for k, v in packet().items()
            if k in ("arm", "thr", "imuHz", "vb", "altEst", "m", "seq", "roll", "pitch", "yaw")
        }
        s = g.Station(self.transport, self.rec, clock=lambda: self.now)
        self.assertTrue(s.receive_udp(d))
        self.assertTrue(s.snapshot()["observationOnly"])
        self.assertIsNone(s.snapshot()["px"])
        self.assertFalse(s.flow_status()["ready"])
        h = packet(px=0.24, fdx=7)
        s.receive_http(h)
        self.assertTrue(s.flow_status()["ready"])
        s.flow_action(True)
        s.receive_udp(d)
        self.rec.sample.assert_not_called()
        s.receive_http(h)
        self.assertEqual(self.rec.sample.call_args[0][0]["px"], 0.24)
        s.flow_action(False)
        with self.assertRaises(g.Rejected):
            s.arm(self.cid, s.snapshot()["armToken"])
        self.assertFalse(s.snapshot()["protoOk"])
        self.transport.post.assert_not_called()

    def test_recorder_exclusion(self):
        self.assertTrue(self.s.flow_status()["ready"])
        self.s.flow_action(True)
        self.s.receive_udp(packet(ms=3010))
        self.rec.sample.assert_called_once()
        self.assertFalse(self.s.snapshot()["canArm"])
        with self.assertRaises(g.Rejected):
            self.s.arm(self.cid, self.s.snapshot()["armToken"])
        self.s.flow_action(False)
        self.rec.stop.assert_called_once()
        self.s = g.Station(self.transport, self.rec, clock=lambda: self.now)
        self.s.receive_udp(packet())
        self.arm()
        with self.assertRaises(g.Rejected):
            self.s.flow_action(True)

    def test_record_detects_unexpected_activity(self):
        self.s.flow_action(True)
        self.s.receive_udp(packet(ms=3005, m=[1, 0, 0, 0]))
        self.rec.stop.assert_called_once()
        self.rec.sample.assert_not_called()
        self.assertFalse(self.s.flow_status()["active"])

    def test_guard_initiated_descent_is_latched(self):
        self.hover()
        self.s.receive_udp(packet(ms=3600, seq=101, arm=1, hov=2, m=[300] * 4, fault=7))
        self.assertEqual(self.s.cmd, LAND)
        self.assertFalse(self.s.snapshot(self.cid)["canHover"])
        with self.assertRaises(g.Rejected):
            self.s.motion(self.cid, 101, 2, HOVER)
        self.assertEqual(self.s.next_packet(), "THR=0,0,0,2,0,45,101,1,42")

    def test_handheld_test_cannot_stitch_multiple_boot_sessions(self):
        self.s.flow_action(True)
        self.s.receive_udp(packet(ms=3010))
        self.s.receive_udp(packet(boot=9, ms=30, seq=0))
        self.rec.sample.assert_called_once()
        self.rec.stop.assert_called_once()
        self.assertFalse(self.s.flow_status()["active"])
        self.assertIn("记录中断", self.s.flow_status()["msg"])

    def test_download_refuses_live_blackbox(self):
        self.hover()
        handler = SimpleNamespace(station=self.s, respond=Mock())
        with self.assertRaises(g.Rejected):
            g.Handler.get(handler, "/api/bb", {})
        self.transport.get.assert_not_called()
        self.s.receive_udp(packet(ms=3600, seq=102))
        self.transport.get.return_value = b"ms,pxMm,pyMm"
        g.Handler.get(handler, "/api/bb", {})
        handler.respond.assert_called_once_with(
            200, b"ms,pxMm,pyMm", "text/csv; charset=utf-8", attachment=True
        )

    def test_ota_rejects_oversize_and_short_body_locally(self):
        handler = SimpleNamespace(station=self.s, headers={"Content-Length": "1043000"}, rfile=Mock())
        with self.assertRaises(g.Rejected):
            g.Handler.post(handler, "/api/ota_upload", {})
        handler.rfile.read.assert_not_called()
        handler.headers["Content-Length"] = "4096"
        handler.rfile.read.return_value = b"x" * 1024
        with self.assertRaises(g.Rejected):
            g.Handler.post(handler, "/api/ota_upload", {})
        self.transport.post.assert_not_called()
        self.assertFalse(self.s.maintenance)

    def test_radio_handles_jitter_without_drift_or_bursts(self):
        sock = Mock()
        sock.recvfrom.side_effect = BlockingIOError
        radio = g.Radio(self.s, sock)
        radio.step()
        self.now += 0.023
        radio.step()
        self.assertAlmostEqual(radio.due, 10.040)
        self.now += 0.080
        radio.step()
        radio.step()
        self.assertEqual(sock.sendto.call_count, 3)
        self.assertAlmostEqual(radio.due, self.now + 0.020)
        with self.s.cv:
            self.s.stop_locked("离线抢占测试")
        radio.step()
        self.assertEqual(sock.sendto.call_args.args[0], b"STOP=101")

    def test_control_diagnostics_are_saved_from_udp(self):
        self.hover()
        details = dict(
            imuSpi=1, imuErr=2, imuSkip=3, imuTimeout=4, mixUs=75, dshotUs=55,
            overCtrl=6, overLoop=7, camFps=20, hwJpeg=1, visMode=0,
        )
        self.s.receive_http(dict(hwJpeg=0, camFps=5))
        self.s.receive_udp(packet(ms=3004, seq=101, arm=1, hov=1, m=[500] * 4, **details))
        row = self.s.events.queue[-1]
        for k, v in details.items():
            self.assertIn(k, g.LOG_KEYS)
            self.assertEqual(row[k], v)

    def test_land_cancels_start_before_motor_feedback(self):
        self.arm()
        self.s.motion(self.cid, 101, 1, HOVER)
        with self.assertRaises(g.Rejected):
            self.s.motion(self.cid, 101, 2, LAND)
        self.assertEqual(self.s.next_packet(), "STOP=102")

    def test_socket_peer_filter_with_fake_datagrams(self):
        sock = MagicMock()
        valid = g.json.dumps(packet(ms=3030)).encode()
        old = g.json.dumps(packet(ms=3020)).encode()
        sock.recvfrom.side_effect = [
            (valid, ("127.0.0.2", 14551)),
            (valid, (g.DRONE_IP, 14552)),
            (old, (g.DRONE_IP, 14551)),
            BlockingIOError(),  # end of one receive batch
            StopIteration(),
        ]
        with patch.object(g.socket, "socket") as socket_ctor, patch.object(g.time, "sleep"):
            socket_ctor.return_value.__enter__.return_value = sock
            with self.assertRaises(StopIteration):
                g.radio_loop(self.s)
        self.assertEqual(self.s.raw["ms"], 3020)
        self.assertTrue(all(c.args[0] == b"PING" for c in sock.sendto.call_args_list))

    def test_http_timeout_cancels_ambiguous_arm(self):
        self.transport.post.side_effect = TimeoutError()
        with self.assertRaises(g.Rejected):
            self.s.arm(self.cid, self.s.snapshot()["armToken"])
        self.assertEqual(self.s.next_packet(), "STOP=102")
        self.assertFalse(self.s.snapshot()["canArm"])

    def test_unload_stop_requires_actual_owner(self):
        self.hover()
        self.assertEqual(self.s.stop("observer")["ok"], 1)
        self.assertTrue(self.s.snapshot(self.cid)["owner"])

        def respond(path, timeout):
            self.assertEqual(path, "/api/stop?seq=102")
            self.s.receive_udp(packet(seq=102, ms=3100))
            self.assertFalse(self.s.snapshot()["canArm"])
            return True

        self.transport.post.side_effect = respond
        self.assertTrue(self.s.stop(self.cid)["released"])
        self.assertFalse(self.s.snapshot()["busy"])
        self.assertEqual(self.s.next_packet(), "PING")
        self.assertTrue(self.s.stop()["confirmed"])
        self.assertTrue(self.s.snapshot()["canArm"])

    def test_sequence_and_latched_modes(self):
        self.hover()
        self.assertEqual(self.s.next_packet(), "THR=0,-10,20,1,-50,45,101,1,42")
        self.s.motion(self.cid, 101, 2, HOVER)
        for args in [
            ("other", 101, 3, HOVER),
            (self.cid, 100, 3, HOVER),
            (self.cid, 101, 1, HOVER),
            (self.cid, 101, 3, g.NEUTRAL),
            (self.cid, 101, 3, (0, 1500, 0, 1, 0, 45)),
        ]:
            with self.assertRaises(g.Rejected):
                self.s.motion(*args)
            self.assertEqual(self.s.cmd, HOVER)
        self.assertIn("ignored", self.s.stop("other"))
        self.s.motion(self.cid, 101, 4, LAND)
        self.assertEqual(self.s.next_packet(), "THR=0,0,0,2,0,45,101,2,42")
        with self.assertRaises(g.Rejected):
            self.s.motion(self.cid, 101, 5, HOVER)
        self.s.receive_udp(packet(seq=101, ms=3600))
        self.assertEqual(self.s.next_packet(), "PING")
        self.assertFalse(self.s.snapshot()["busy"])
        self.assertEqual(self.s.cmd, g.NEUTRAL)

    def test_cannot_land_from_idle_or_steal_lease(self):
        self.arm()
        with self.assertRaises(g.Rejected):
            self.s.motion(self.cid, 101, 1, LAND)
        with self.assertRaises(g.Rejected):
            self.s.arm("other", self.s.snapshot()["armToken"])
        self.assertEqual(self.s.cmd, g.NEUTRAL)
        self.assertTrue(self.s.snapshot(self.cid)["owner"])

    def test_dropped_key_release_and_heartbeat(self):
        self.hover()
        self.now += 0.19
        self.s.receive_udp(packet(ms=3190, seq=101, arm=1, hov=1, m=[500] * 4))
        self.now += 0.20
        self.s.receive_udp(packet(ms=3300, seq=101, arm=1, hov=1, m=[500] * 4))
        self.assertTrue(self.s.next_packet().startswith("THR=0,0,0,1,0,45,"))
        self.s.snapshot("another-tab")
        self.now += 0.2
        self.assertEqual(self.s.next_packet(), "PING")
        self.assertEqual(self.s.cmd, g.NEUTRAL)

    def test_radio_loss_and_reconnect(self):
        self.hover()
        self.now += 1.1
        self.assertFalse(self.s.snapshot()["online"])
        self.assertEqual(self.s.next_packet(), "PING")
        self.s.receive_udp(packet(ms=4200, seq=102))
        self.assertEqual(self.s.next_packet(), "PING")
        self.assertIsNone(self.s.snapshot()["stopConfirmed"])
        with self.assertRaises(g.Rejected):
            self.s.motion(self.cid, 101, 2, HOVER)

    def test_lost_idle_page_does_not_keep_arm(self):
        self.arm()
        self.now += 0.6
        self.assertEqual(self.s.next_packet(), "STOP=102")
        self.assertFalse(self.s.snapshot()["busy"])

    def test_stop_preempts_pending_arm(self):
        token = self.s.snapshot()["armToken"]

        def respond(path, timeout):
            with self.s.cv:
                self.s.stop_locked("test")
            self.s.receive_udp(packet(seq=101, arm=1, ms=3100))
            return True

        self.transport.post.side_effect = respond
        with self.assertRaises(g.Rejected):
            self.s.arm(self.cid, token)
        self.assertEqual(self.s.next_packet(), "STOP=102")
        self.s.receive_udp(packet(seq=102, ms=3150))
        with self.assertRaises(g.Rejected):
            self.s.arm(self.cid, token)
        self.assertFalse(self.s.snapshot()["busy"])

    def test_http_ok_alone_is_not_stop_confirmation(self):
        self.hover()
        self.transport.post.side_effect = None
        self.transport.post.return_value = True
        with self.assertRaises(g.Rejected):
            self.s.stop()
        self.assertFalse(self.s.snapshot()["stopConfirmed"])
        self.s.receive_udp(packet(seq=102, ms=3400, m=[0, 1, 0, 0]))
        self.assertFalse(self.s.snapshot()["stopConfirmed"])
        self.s.receive_udp(packet(seq=102, ms=3500))
        self.assertTrue(self.s.snapshot()["stopConfirmed"])

    def test_reboot_or_reorder(self):
        self.hover()
        self.assertFalse(self.s.receive_udp(packet(ms=3000)))
        self.assertFalse(self.s.receive_udp(packet(ms=3500, seq=100)))
        self.assertTrue(self.s.receive_udp(packet(boot=43, ms=80, seq=0)))
        self.assertFalse(self.s.receive_udp(packet(ms=4200, arm=1, seq=101)))
        self.assertEqual(self.s.cmd, g.NEUTRAL)
        self.assertEqual(self.s.next_packet(), "PING")
        self.assertFalse(self.s.snapshot()["busy"])

    def test_invalid_inputs_do_not_refresh_lease(self):
        self.now += 1.1
        for bad in (
            None,
            {},
            packet(arm=True),
            packet(m=[0]),
            packet(boot=0),
            packet(px=float("nan")),
            packet(roll="0"),
            packet(flowAge=-1),
        ):
            self.assertFalse(self.s.receive_udp(bad))
        self.assertFalse(self.s.snapshot()["online"])

    def test_request_checks(self):
        host = "127.0.0.1:8090"
        request = SimpleNamespace(
            server=SimpleNamespace(server_address=("127.0.0.1", 8090)),
            command="POST",
            path="/api/arm?on=1",
            headers={"Host": host, "Origin": "http://" + host, "X-R7i": "1"},
        )

        def read():
            return g.Handler.read_request(request)

        self.assertEqual(read(), ("/api/arm", {"on": "1"}))
        request.path = "/api/arm?on=1&on=0"
        with self.assertRaises(g.Rejected):
            read()
        request.path = "/api/arm?on=1"
        del request.headers["X-R7i"]
        with self.assertRaises(g.Rejected):
            read()
        request.path = "/api/stop?unload=1&cid=a"
        self.assertEqual(read()[0], "/api/stop")
        request.headers["Origin"] = "https://example.org"
        with self.assertRaises(g.Rejected):
            read()


class JpegReassemblerTests(unittest.TestCase):
    @staticmethod
    def _pkt(fid, idx, total, payload):
        return bytes((0x52, 0x37, fid & 0xFF, (fid >> 8) & 0xFF, idx, total, 0xFE, 0xFF)) + payload

    @staticmethod
    def _make_jpg(tag):
        return b"\xff\xd8" + (bytes([tag]) * 80) + b"\xff\xd9"

    def test_in_order_reassembly(self):
        r = g.JpegReassembler(max_frames=4)
        jpg = self._make_jpg(0x41)
        p0, p1, p2 = jpg[:30], jpg[30:60], jpg[60:]
        self.assertIsNone(r.feed(self._pkt(1, 0, 3, p0)))
        self.assertIsNone(r.feed(self._pkt(1, 1, 3, p1)))
        self.assertEqual(r.feed(self._pkt(1, 2, 3, p2)), jpg)

    def test_interleaved_out_of_order_frames(self):
        r = g.JpegReassembler(max_frames=4)
        j1, j2 = self._make_jpg(0x11), self._make_jpg(0x22)
        self.assertIsNone(r.feed(self._pkt(1, 0, 2, j1[:42])))
        self.assertIsNone(r.feed(self._pkt(2, 0, 2, j2[:42])))
        self.assertEqual(r.feed(self._pkt(1, 1, 2, j1[42:])), j1)
        self.assertEqual(r.feed(self._pkt(2, 1, 2, j2[42:])), j2)

    def test_rejects_missing_eoi_and_invalid_total(self):
        r = g.JpegReassembler(max_frames=4)
        bad = b"\xff\xd8" + (b"x" * 80)
        self.assertIsNone(r.feed(self._pkt(10, 0, 1, bad)))
        self.assertIsNone(r.feed(self._pkt(11, 0, 0, b"a" * 80)))
        self.assertIsNone(r.feed(self._pkt(12, 0, 33, b"a" * 80)))

    def test_evicts_old_incomplete_frames(self):
        r = g.JpegReassembler(max_frames=4)
        for fid in range(1, 7):
            self.assertIsNone(r.feed(self._pkt(fid, 0, 2, b"\xff\xd8" + b"a" * 40)))
        self.assertEqual(len(r.buf), 4)
        self.assertEqual(list(r.buf.keys()), [3, 4, 5, 6])


if __name__ == "__main__":
    unittest.main()
