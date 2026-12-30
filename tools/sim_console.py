"""Local browser test fixture. No drone sockets, hardware threads, or real flight logs."""

from __future__ import annotations

import argparse
import csv
import io
import json
import math
import secrets
import sys
import threading
import time
from collections import deque
from pathlib import Path
from urllib.parse import parse_qsl, urlsplit

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from gcs_server import Station, make_server  # noqa: E402


class SimStation(Station):
    def sample_view(self):
        return dict(super().sample_view(), simulated=True)

    def flow_status(self):
        return dict(super().flow_status(), simulated=True)

    def record_sample(self, d, epoch):
        # Preserve the source even if somebody later copies the CSV elsewhere.
        return super().record_sample(dict(d, positionSource="simulated"), epoch)

    def event(self, name):
        # Keep synthetic events out of the production CSV pipeline. The in-memory
        # black box and the hand-held recorder below are separate from real data.
        pass


class SimTransport:
    """Exercise command and UI transitions. This is not a flight dynamics model."""

    def __init__(self, clock=time.monotonic):
        self.lock = threading.Lock()
        self.clock = clock
        self.started = self.previous = self.last_command = clock()
        self.boot = secrets.randbelow(2**31 - 1) + 1
        self.seq = self.fault = self.arm = 0
        self.mode, self.power, self.channel = 0, 56, 6
        self.record_start = None
        self.samples = deque(maxlen=6000)
        self.reset()

    def reset(self):
        self.arm = self.frame = self.hov = self.thr = 0
        self.cm = 45
        self.r = self.p = self.y = 0
        self.x = self.ypos = self.z = self.yaw = 0.0

    def stop(self, seq=0, fault=0):
        self.seq = max(seq, self.seq + int(self.arm or not seq))
        self.fault = fault
        self.reset()

    def post(self, path, timeout):
        url = urlsplit(path)
        q = dict(parse_qsl(url.query))
        with self.lock:
            if url.path == "/api/stop":
                self.stop(int(q["seq"]))
                return True
            if self.arm:
                return False
            if url.path == "/api/arm":
                if (
                    q.get("on") != "1"
                    or q.get("proto") != "2"
                    or self.fault
                    or int(q["boot"]) != self.boot
                    or int(q["seq"]) <= self.seq
                ):
                    return False
                self.reset()
                self.arm, self.seq = 1, int(q["seq"])
                self.last_command = self.clock()
                self.samples.clear()
            elif url.path == "/api/mode":
                self.mode = int(q["m"])
            elif url.path == "/api/txpwr":
                self.power = int(q["q"])
            elif url.path != "/api/resetstats":
                return False
            return True

    def get(self, path, timeout):
        with self.lock:
            if path == "/api/scan?apply=1":
                self.channel = 11
                return json.dumps(
                    dict(simulated=True, ok=1, bestCh=11, apCh=11, aps=0, scores=[0] * 13)
                ).encode()
            if path == "/api/bb":
                out = io.StringIO()
                fields = "simulated ms arm hov thr eff altEst px py roll pitch yaw vb fq".split()
                writer = csv.DictWriter(out, fieldnames=fields, extrasaction="ignore")
                writer.writeheader()
                writer.writerows(self.samples)
                return out.getvalue().encode()
        raise OSError("No simulated endpoint")

    def ingest(self, packet, now):
        if packet.startswith("STOP="):
            self.stop(int(packet[5:]))
        elif self.arm and now - self.last_command > 0.5:
            if self.hov == 2 or (self.hov == 1 and self.z >= 0.08):
                self.fault, self.hov = 1, 2
                self.r = self.p = self.y = 0
            else:
                self.stop(fault=1)
        elif self.arm and packet.startswith("THR="):
            v, r, p, h, y, cm, seq, frame, boot = map(int, packet[4:].split(","))
            if (boot, seq) != (self.boot, self.seq) or frame <= self.frame:
                return
            self.frame, self.last_command = frame, now
            if self.hov != 2:
                self.thr, self.r, self.p, self.hov, self.y, self.cm = v, r, p, h, y, cm

    def advance(self, dt, now, recording):
        if not recording:
            self.record_start = None
        if self.arm:
            self.yaw += math.degrees(self.y / 1000) * dt
            if self.hov == 2:
                self.z = max(0, self.z - dt * 0.28)
                if self.z == 0:
                    self.stop(fault=self.fault)
            else:
                target = self.cm / 100 if self.hov else max(0, self.thr - 480) / 300
                self.z += max(-0.3 * dt, min(0.35 * dt, target - self.z))
                if self.z > 0:
                    # The stick axes turn with the simulated airframe.
                    angle = math.radians(self.yaw)
                    cs, sn = math.cos(angle), math.sin(angle)
                    self.x += (-self.p * cs - self.r * sn) * 0.003 * dt
                    self.ypos += (-self.p * sn + self.r * cs) * 0.003 * dt
        elif recording:
            if self.record_start is None:
                self.record_start = now
            elapsed = now - self.record_start

            def ramp(t):
                return max(0.0, min(1.0, (elapsed - t) / 2))

            self.z = 0.15 * (ramp(0) - ramp(30))
            self.x = 0.20 * (ramp(6) - ramp(12))
            self.ypos = 0.20 * (ramp(18) - ramp(24))
        else:
            self.reset()

    def tick(self, packet, recording):
        with self.lock:
            now = self.clock()
            ms = int((now - self.started) * 1000)
            dt = max(0.001, min(0.1, now - self.previous))
            self.previous = now
            self.ingest(packet, now)
            old = self.x, self.ypos, self.z
            self.advance(dt, now, recording)
            vx, vy, vz = (
                round((v - u) / dt, 3) if self.arm or recording else 0.0
                for u, v in zip(old, (self.x, self.ypos, self.z))
            )
            eff = 560 if self.hov == 1 else 420 if self.hov == 2 else self.thr
            tilt = math.sin(ms / 530.0) * (0.45 if self.z else 0.1)
            data = dict(
                simulated=True,
                proto=2,
                boot=self.boot,
                seq=self.seq,
                frame=self.frame,
                ms=ms,
                arm=self.arm,
                hov=self.hov,
                thr=self.thr,
                fault=self.fault,
                altCm=self.cm,
                eff=eff,
                m=[eff] * 4,
                drive=1,
                bbOk=1,
                vb=3850 - int(eff * 0.1),
                imuHz=896.0,
                imuAge=1,
                tofAge=8,
                flowAge=3,
                flowSeq=ms // 10,
                tofSeq=ms // 20,
                rangeStatus=0,
                flowHz=100.0,
                tofHz=50.0,
                fdx=round(-vy * 15),
                fdy=round(-vx * 15),
                fq=137 if self.z else 41,
                trust=0.94 if self.z else 0.0,
                px=round(self.x, 4),
                py=round(self.ypos, 4),
                vx=vx,
                vy=vy,
                vz=vz,
                altEst=round(self.z * 1000),
                roll=round(tilt + math.degrees(self.r / 1000), 2),
                pitch=round(-tilt + math.degrees(self.p / 1000), 2),
                yaw=round(self.yaw, 2),
                yawIn=self.y,
                yawRate=self.y,
                exMax=770,
            )
            if self.arm or (self.samples and self.samples[-1]["arm"]):
                self.samples.append(data)
            slow = dict(
                boot=self.boot,
                ver="SIMULATION-v2",
                flowHz=100,
                tofHz=50,
                imu=1,
                flowOk=1,
                tofOk=1,
                camOk=0,
                visConf=0,
                visMode=self.mode,
                apCh=self.channel,
                txPwr=self.power,
                execUs=540,
                camFps=0,
                camFrames=0,
            )
            return data, slow


def simulate(station, done):
    while not done.is_set():
        start = time.monotonic()
        data, slow = station.transport.tick(station.next_packet(), station.recording)
        station.receive_udp(data, rtt_ms=1.0)
        station.receive_http(slow)
        done.wait(max(0.001, 0.020 - (time.monotonic() - start)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8107)
    args = parser.parse_args()
    from recorder import Recorder

    directory = ROOT / ".host" / "sim-records"
    directory.mkdir(parents=True, exist_ok=True)
    station = SimStation(SimTransport(), recorder=Recorder(directory=directory))
    done = threading.Event()
    with make_server(args.port, station) as server:
        worker = threading.Thread(target=simulate, args=(station, done), daemon=True)
        worker.start()
        print(f"SIMULATION ONLY  http://127.0.0.1:{server.server_port}/", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            done.set()
            worker.join(timeout=1)
            if station.recording:
                station.flow_action(False)


if __name__ == "__main__":
    main()
