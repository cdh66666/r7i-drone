"""Passive yaw bench. Reads only local status. Does not send anything to the drone."""

import csv
import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from http.client import HTTPConnection
from pathlib import Path
from statistics import median

ROOT = Path(__file__).resolve().parent
HOST = "127.0.0.1"
PORT = 8112
GUIDE = [
    "保持机头朝前，静止",
    "从上往下看，机头向左转约 30°",
    "保持左转位置",
    "转回正前方",
    "保持静止",
    "机头向右转约 30°",
    "保持右转位置",
    "转回正前方",
    "静止，等待结束",
    "点击结束并保存",
]
FIELDS = "yaw pitch roll vb arm thr imuHz altEst".split()


def read_live():
    conn = HTTPConnection(HOST, 8090, timeout=0.35)
    try:
        conn.request("GET", "/api/state")
        res = conn.getresponse()
        if res.status != 200:
            return None
        d = json.loads(res.read(8192))
        if (
            not d.get("online")
            or d.get("simulated")
            or d.get("m") != [0, 0, 0, 0]
            or d.get("arm") != 0
            or d.get("thr") != 0
        ):
            return None
        if not all(isinstance(d.get(k), (float, int)) and math.isfinite(d[k]) for k in FIELDS):
            return None
        return {k: d[k] for k in FIELDS}
    finally:
        conn.close()


class Bench:
    def __init__(self, folder):
        self.lock = threading.Lock()
        self.folder = Path(folder)
        self.f = None
        self.sample = None
        self.at = 0.0
        self.rows = []
        self.delta = 0.0
        self.elapsed = 0.0
        self.file = ""
        self.msg = "未开始"

    def start(self):
        if self.f or self.sample is None or time.monotonic() - self.at > 0.5:
            raise ValueError("请确认机身在线、已锁定且四路电机指令均为零")
        self.folder.mkdir(parents=True, exist_ok=True)
        name = time.strftime("hand_yaw_%Y%m%d_%H%M%S_") + str(time.time_ns()) + ".csv"
        self.f = (self.folder / name).open("x", encoding="utf-8-sig", newline="")
        self.file = name
        self.writer = csv.writer(self.f)
        self.writer.writerow(["elapsed_ms", "stage", "relativeYaw", *FIELDS])
        self.rows = []
        self.begin = time.monotonic()
        self.original = self.sample["yaw"]
        self.elapsed = self.delta = 0.0
        self.msg = "采集中"

    def close(self, reason=""):
        if not self.f:
            return
        f, self.f = self.f, None
        f.close()
        if reason:
            self.msg = reason
            return

        # Only count stationary holds. Never infer rotor torque from hand movements.
        def hold(k):
            a = [v for i, v in self.rows if i == k]
            return median(a) if len(a) >= 15 else None

        left, right, middle, end = (hold(i) for i in (2, 6, 4, 8))
        if None in (left, right, middle, end):
            self.msg = "已保存 · 定向保持样本不足"
            return
        status = (
            "手动右转读数为正"
            if left < -12 and right > 12
            else "手动右转读数为负"
            if left > 12 and right < -12
            else "动作幅度或顺序不足"
        )
        if max(abs(middle), abs(end)) > 10:
            status = "回中误差较大，方向待复核"
        self.msg = f"已保存 · 左 {left:+.1f}° / 右 {right:+.1f}° · {status}"

    def feed(self, d, now):
        self.sample = d
        if self.f and (not d or now - self.at > 0.55):
            self.close("采集中断，已保留现有数据。请检查连接和锁定状态")
        self.at = now
        if not self.f:
            return
        self.elapsed = now - self.begin
        if self.elapsed > 60:
            self.close("记录已到 60 秒，自动结束并保存")
            return
        step = min(int(self.elapsed // 3), 9)
        self.delta = (d["yaw"] - self.original + 180) % 360 - 180
        self.rows.append((step, self.delta))
        self.writer.writerow(
            [round(self.elapsed * 1000), step, round(self.delta, 3), *[d[k] for k in FIELDS]]
        )
        self.f.flush()

    def view(self):
        ready = self.sample is not None and time.monotonic() - self.at < 0.5
        step = min(int(self.elapsed // 3), 9)
        return dict(
            ready=ready,
            active=bool(self.f),
            count=len(self.rows),
            msg=self.msg,
            delta=self.delta,
            guide=GUIDE[step],
            step=step,
            left=3 - int(self.elapsed % 3),
            file=self.file,
            seconds=round(self.elapsed, 1),
            data=self.sample if ready else None,
        )


state = Bench(ROOT / "records")


def worker():
    while True:
        try:
            d = read_live()
        except Exception:
            d = None
        with state.lock:
            try:
                state.feed(d, time.monotonic())
            except OSError:
                try:
                    state.close("写入失败")
                finally:
                    state.msg = "磁盘写入失败，请核对文件"
        time.sleep(0.05 if state.f else 0.2)


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def output(self, data, mime="application/json; charset=utf-8"):
        self.send_response(200)
        self.send_header("Content-Type", mime)
        self.send_header("X-Frame-Options", "DENY")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.path == "/":
            return self.output((ROOT / "web/bench.html").read_bytes(), "text/html; charset=utf-8")
        if self.path == "/style.css":
            return self.output((ROOT / "web/style.css").read_bytes(), "text/css; charset=utf-8")
        if self.path != "/read":
            return self.send_error(404)
        with state.lock:
            info = state.view()
        self.output(json.dumps(info).encode())

    def do_POST(self):
        if self.headers.get("Origin") != f"http://{HOST}:{PORT}" or self.headers.get("X-Bench") != "1":
            return self.send_error(403)
        if self.path not in ("/begin", "/finish"):
            return self.send_error(404)
        with state.lock:
            try:
                if self.path == "/begin":
                    state.start()
                else:
                    state.close()
                info = state.view()
            except (ValueError, OSError) as e:
                info = {"error": str(e)}
        self.output(json.dumps(info).encode())


if __name__ == "__main__":
    with ThreadingHTTPServer((HOST, PORT), Handler) as srv:
        threading.Thread(target=worker, daemon=True).start()
        print("R7i read-only yaw test http://127.0.0.1:8112/", flush=True)
        srv.serve_forever()
