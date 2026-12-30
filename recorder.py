"""Hand-held tests use fresh source frames only. No calls to the airframe."""

import csv
import queue
import threading
import time
from pathlib import Path

FIELDS = (
    "boot ms seq arm thr vb altEst fdx fdy fq px py vx vy vz roll pitch yaw "
    "imuHz flowHz tofHz flowSeq tofSeq trust imuAge tofAge flowAge rangeStatus "
    "positionSource positionSampleNs positionAgeMs"
).split()
STEPS = [
    "抬至 15 cm",
    "保持静止",
    "前移 20 cm",
    "保持静止",
    "退回原位",
    "保持静止",
    "右移 20 cm",
    "保持静止",
    "左移回原位",
    "保持静止",
    "放回地面，结束记录",
]


class Recorder:
    def __init__(self, directory=None):
        self.directory = Path(directory or Path(__file__).parent / "records")
        self.active = False
        self.path = None
        self.start_ns = 0
        self.duration = self.n = self.zeros = 0
        self.last = None
        self.error = ""

    def status(self):
        elapsed = (time.monotonic_ns() - self.start_ns) // 1_000_000 if self.active else self.duration
        idx = min(elapsed // 3000, len(STEPS) - 1)
        return dict(
            active=self.active,
            n=self.n,
            zeroQuality=self.zeros,
            file=self.path.name if self.path else "",
            seconds=elapsed / 1000,
            step=idx,
            guide=STEPS[idx],
            left=3 - elapsed % 3000 // 1000,
            msg=self.error
            or (
                "记录中"
                if self.active
                else ("已保存" if self.n else ("未收到有效帧" if self.path else "待记录"))
            ),
        )

    def start(self):
        if self.active:
            raise ValueError("已有手持记录")
        self.directory.mkdir(exist_ok=True, parents=True)
        stamp = time.strftime("low15_%Y%m%d_%H%M%S_") + str(time.time_ns()) + ".csv"
        path = self.directory / stamp
        f = path.open("x", encoding="utf-8-sig", newline="")
        try:
            writer = csv.writer(f)
            writer.writerow(["unix_ms", "elapsed_ms", "step", "instruction"] + FIELDS)
            f.flush()
        except Exception:
            f.close()
            raise
        self.path, self.error, self.last = path, "", None
        self.duration = self.n = self.zeros = 0
        self.q = queue.Queue(maxsize=1024)
        self.active, self.start_ns = True, time.monotonic_ns()
        self.thread = threading.Thread(target=self.write, args=(f, writer), daemon=True)
        self.thread.start()
        return self.status()

    def write(self, f, writer):
        try:
            with f:
                while (row := self.q.get()) is not None:
                    writer.writerow(row)
                    f.flush()
        except Exception as e:
            self.error = f"保存失败 {e}"

    def sample(self, d):
        if not self.active:
            return
        if self.error:
            raise OSError(self.error)
        if d.get("arm") != 0 or d.get("thr") != 0 or any(d.get("m") or []):
            raise ValueError("锁定状态改变")
        key = d.get("positionSampleNs")
        if key is None or key == self.last:
            return
        elapsed = (time.monotonic_ns() - self.start_ns) // 1_000_000
        step = min(elapsed // 3000, len(STEPS) - 1)
        try:
            self.q.put_nowait(
                [time.time_ns() // 1_000_000, elapsed, step, STEPS[step]] + [d.get(k) for k in FIELDS]
            )
        except queue.Full:
            self.error = "写入积压，记录提前结束"
            raise OSError(self.error)
        self.last = key
        self.n += 1
        self.zeros += d.get("fq") == 0

    def stop(self):
        if self.active:
            self.duration = (time.monotonic_ns() - self.start_ns) // 1_000_000
            self.active = False
            if self.thread.is_alive():
                self.q.put(None, timeout=2)
                self.thread.join(3)
            if self.thread.is_alive():
                self.error = "文件尚未写完"
                raise OSError(self.error)
        return dict(self.status(), ok=int(not self.error), err=self.error)
