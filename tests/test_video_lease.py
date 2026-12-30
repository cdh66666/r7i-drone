import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import gcs_server as g


class VideoLeaseTest(unittest.TestCase):
    def test_no_udp_subscription_without_viewer(self):
        station = g.Station(Mock())
        with (
            patch.object(station.video, "wait_for", side_effect=StopIteration) as wait,
            patch.object(g.socket, "socket") as sock,
        ):
            with self.assertRaises(StopIteration):
                g.video_loop(station)
            sock.assert_not_called()
            self.assertFalse(wait.call_args.args[0]())

    def test_http_client_releases_on_disconnect(self):
        station = g.Station(Mock())

        def frame(*args, **kwargs):
            self.assertEqual(station.viewers, 1)
            station.video_seq += 1
            station.jpg = b"test"
            return True

        stream = Mock()
        stream.write.side_effect = BrokenPipeError()
        h = SimpleNamespace(
            station=station, send_response=Mock(), send_header=Mock(), end_headers=Mock(), wfile=stream
        )
        with patch.object(station.video, "wait_for", side_effect=frame):
            with self.assertRaises(BrokenPipeError):
                g.Handler.mjpeg(h)
        self.assertEqual(station.viewers, 0)
        self.assertFalse(station.jpg)
