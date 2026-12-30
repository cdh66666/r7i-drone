"""Offline flow diagnostics. The real-log check is optional on a clean checkout."""

import itertools
import unittest

import numpy as np

from tools import flow_identification as flow


class FlowIdentification(unittest.TestCase):
    def test_eight_known_mounts_with_yaw_and_body_rates(self):
        # Generate optical counts from independent signed mount matrices.
        # No state-estimator position or velocity telemetry enters the fit.
        ms = np.arange(200) * 10
        t = 0.001 * ms
        yaw = 0.35 * t
        c, s = np.cos(yaw), np.sin(yaw)
        z = 0.40 + 0.05 * t
        vx = 0.3 * np.sin(4 * t)
        vy = 0.2 * np.cos(2 * t)
        gx, gy = 0.6 * np.sin(5 * t), 0.5 * np.cos(6 * t)
        pixels = 30 / np.deg2rad(4.2)
        ux = np.rint(((c * vx + s * vy) / z + 1.25 * gy) * 0.01 * pixels)
        uy = np.rint(((-s * vx + c * vy) / z - 1.25 * gx) * 0.01 * pixels)
        velocity = {"known": np.column_stack((vx, vy))}
        for swapped, sign_x, sign_y in itertools.product(
            (True, False), ("+", "-"), ("+", "-")
        ):
            x = ux if sign_x == "+" else -ux
            y = uy if sign_y == "+" else -uy
            if swapped:
                x, y = y, x
            want = (
                sign_x
                + ("dy" if swapped else "dx")
                + ","
                + sign_y
                + ("dx" if swapped else "dy")
            )
            data = dict(
                ids=np.arange(len(ms)),
                time=ms,
                yaw=yaw,
                period=0.01,
                raw=(x, y),
                range=z,
                q=np.ones(len(ms)),
                gyro=(-gy, gx),
            )
            fit = flow.compare(data, ms, velocity, (0, 2000))
            with self.subTest(mapping=want):
                self.assertEqual(fit["ranking"][0]["mapping"], want)

    def test_same_exposure_must_agree(self):
        r = dict(ms=100, imuAge=0, flowAge=5, flowSeq=19, fdx=2, fdy=-7, fq=130)
        delayed = dict(r, ms=101, imuAge=3, flowAge=9)
        self.assertEqual(flow.flow([r, delayed]), {19: (95, 2, -7, 130)})
        with self.assertRaisesRegex(ValueError, "inconsistent duplicate"):
            flow.flow([r, dict(delayed, fdx=-2)])

    @unittest.skipUnless(
        flow.BB.exists() and flow.GCS.exists(),
        "requires local Dec 30 BB and ground records",
    )
    def test_local_second_flight_without_horizontal_feedback_fields(self):
        bb, gcs = flow.read(flow.BB), flow.read(flow.GCS)
        for row in bb + gcs:
            for k in ("pxMm", "pyMm", "px", "py", "vx", "vy"):
                row.pop(k, None)
        result = flow.analyze(bb, gcs)
        self.assertEqual(result["session"]["matching_flow_frames"], 64)
        ranking = result["windows"]["from80"]["ranking"]
        self.assertEqual(len(ranking), 8)
        self.assertEqual(ranking[0]["mapping"], flow.LEGACY)
        self.assertEqual(sum(result["sensitivity_wins"]["from80"].values()), 36)
        with self.assertRaisesRegex(ValueError, "no matching hover session"):
            flow.prepare(bb, [dict(r, boot="1") for r in gcs])


if __name__ == "__main__":
    unittest.main()
