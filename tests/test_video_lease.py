import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import gcs_server as g


class VideoLeaseTest(unittest.TestCase):
    def test_qvga_and_qqvga_both_use_sharpened_480x360(self):
        import cv2
        import numpy as np

        for h, w in ((240, 320), (120, 160)):
            station = g.Station(Mock())
            station.viewers = 1
            img = np.zeros((h, w, 3), dtype=np.uint8)
            img[:, w // 2:] = 150
            ok, jpeg = cv2.imencode(".jpg", img)
            self.assertTrue(ok)
            packet = bytes((0x52, 0x37, 1, 0, 0, 1, 0xFE, 0xFF)) + jpeg.tobytes()
            with (
                patch.object(g.socket, "socket") as sock,
                patch.object(cv2, "addWeighted", wraps=cv2.addWeighted) as sharpen,
            ):
                reader = sock.return_value.__enter__.return_value
                reader.recvfrom.side_effect = [(packet, (g.DRONE_IP, 14552)), StopIteration()]
                with self.assertRaises(StopIteration):
                    g.video_loop(station)
            delivered = cv2.imdecode(np.frombuffer(station.jpg, np.uint8), cv2.IMREAD_COLOR)
            self.assertEqual(delivered.shape, (360, 480, 3))
            sharpen.assert_called_once()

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
