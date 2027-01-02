"""R7i local station. No network, threads or file writes on import.

The browser owns a single lease. Only a fresh v2 boot + arm sequence can
accept motion. Old firmware supports monitoring, bench recording and STOP.
"""

from __future__ import annotations

import csv
import ipaddress
import json
import math
import mimetypes
import os
import queue
import re
import secrets
import socket
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from collections import OrderedDict, deque
from contextlib import ExitStack, contextmanager
from http.client import HTTPException
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parent
WEB = ROOT / "web"
GCS_PORT = int(os.getenv("R7I_GCS_PORT", "8090"))
DRONE_IP = str(ipaddress.IPv4Address(os.getenv("R7I_DRONE_IP", "192.168.4.1")))
UI_TIMEOUT_S, DRONE_TIMEOUT_S, STICK_TIMEOUT_S = 0.5, 1.0, 0.35
LINK_WINDOW_S, LINK_FRESH_S, LINK_GAP_S = 1.0, 0.10, 0.12
START_ABOVE_MV, START_MAX_MV = 3000, 4230
OTA_LIMIT_BYTES = 1_043_000  # 现有 1 MiB 应用分区保留余量，按实际发送镜像的大小判断。
UINT32 = 2**32 - 1
INT32_MAX = 2**31 - 1  # flight_guard.h uses strtol on the ESP32
CONTROL_KEYS = ("v", "r", "p", "h", "y", "a")
NEUTRAL = (0, 0, 0, 0, 0, 45)
POSITION = ("px", "py", "fdx", "fdy", "fq")
SLOW = (
    "ver",
    "flowHz",
    "tofHz",
    "imu",
    "flowOk",
    "tofOk",
    "camOk",
    "visConf",
    "visMode",
    "apCh",
    "txPwr",
    "execUs",
    "camFps",
    "hwJpeg",
    "camFrames",
    "baroOk",
    "baroAltMm",
    "terrainMm",
    "baroTempC",
    "imuTempC",
    "chargeMode",
    "vin",
    "staIp",
    "visDx",
    "visDy",
    "obs",
    "socPct",
    "mapMode",
    "rthDistM",
    "mapCovPct",
    "mapObsCnt",
    "thermal",
    "mImbal",
    "ctrlStk",
    "visStk",
    "hoverThr",
)
LOG_KEYS = (
    "unix_ms event boot ms seq arm hov thr eff cmdHover cmdThr cmdAltCm cmdRoll "
    "cmdPitch cmdYaw yawIn yawRate txFrame frame uiFrame altEst altCm refMm batMv roll pitch yaw px py vx vy vz fdx fdy "
    "fq trust flowSeq tofSeq imuAge flowAge tofAge rangeStatus fault drive bbOk vb imuHz flowHz tofHz "
    "udpAgeMs positionSource positionAgeMs positionSampleNs rttMs m0 m1 m2 m3 failsafe "
    "frameLag ackDelayMs droppedUdp rollSp pitchSp imuReadUs controllerUs outputUs "
    "cameraStateMs camFrames visDx visDy visConf visEdges "
    "linkState linkStableMs linkDropPct controlPaused requiresNeutral recoveryId resumeAfterFrame "
    "feedbackOnly uiAgeMs releaseReason "
    "imuSpi imuErr imuSkip imuTimeout mixUs dshotUs overCtrl overLoop camFps hwJpeg visMode vidFps "
    "baroAltMm terrainMm"
).split()


class Rejected(Exception):
    def __init__(self, message, code=409):
        self.code = code
        super().__init__(message)


def number(v):
    return (type(v) is int and abs(v) <= UINT32) or (type(v) is float and math.isfinite(v))


def uint(v, upper=UINT32):
    return type(v) is int and 0 <= v <= upper


def valid_packet(d):
    if not isinstance(d, dict) or not uint(d.get("arm"), 1) or not uint(d.get("thr"), 1000):
        return False
    if not uint(d.get("seq", 0)) or not uint(d.get("frame", 0)):
        return False
    if not all(number(d.get(k)) for k in ("roll", "pitch", "yaw", "altEst", "vb", "imuHz")):
        return False
    m = d.get("m")
    if m is not None and (not isinstance(m, list) or len(m) != 4 or not all(uint(v, 1000) for v in m)):
        return False
    if not uint(d.get("proto", 1)):
        return False
    if d.get("proto", 1) != 2:
        return True
    if m is None or not d.get("boot") or not uint(d.get("boot"), INT32_MAX) or not uint(d.get("hov"), 2):
        return False
    return all(
        uint(d.get(k))
        for k in ("boot", "ms", "seq", "flowSeq", "tofSeq", "imuAge", "flowAge", "tofAge", "fault")
    ) and all(number(d.get(k)) for k in POSITION + ("altCm", "eff"))


def confirmed_idle(d):
    # thr is the manual command, which can be zero even while hovering.
    return d.get("arm") == 0 and d.get("thr") == 0 and d.get("hov", 0) == 0 and d.get("m") == [0, 0, 0, 0]


def same_site(headers, port, require_action=True):
    host = headers.get("Host")
    if host not in {f"127.0.0.1:{port}", f"localhost:{port}"}:
        return False
    if headers.get("Origin") != f"http://{host}":
        return False
    return not require_action or headers.get("X-R7i") == "1"


class LinkWindow:
    """Preflight evidence from the radio only. The simulator has no UDP receiver."""

    def __init__(self):
        self.samples = deque(maxlen=128)
        self.boot = None

    def add(self, d, now, sample_at, dropped):
        boot = d.get("boot")
        if self.boot != boot or d.get("proto") != 2:
            self.samples.clear()
            self.boot = boot
        if not boot or d.get("proto") != 2 or now - sample_at > LINK_FRESH_S:
            self.samples.clear()
            return
        if self.samples:
            last, device_ms, _ = self.samples[-1]
            gap = (d["ms"] - device_ms) & UINT32
            if now - last > LINK_GAP_S or not 0 < gap <= 120:
                self.samples.clear()
        self.samples.append((now, d["ms"], dropped))
        while len(self.samples) > 1 and self.samples[1][0] <= now - LINK_WINDOW_S:
            self.samples.popleft()

    def status(self, now):
        if not self.samples or now - self.samples[-1][0] > LINK_FRESH_S:
            return 0, 0, "等待近期连续遥测"
        span = self.samples[-1][0] - self.samples[0][0]
        skipped = max(0, self.samples[-1][2] - self.samples[0][2])
        ratio = skipped / (skipped + len(self.samples))
        reason = ""
        if ratio > 0.25:
            reason = "近期回包积压，请等待链路稳定"
        elif span < LINK_WINDOW_S or len(self.samples) < 20:
            reason = "等待至少 1 秒连续遥测"
        return round(span * 1000), round(100 * ratio, 1), reason


class Station:
    """Atomic command/telemetry state. All transport work happens outside cv."""

    def __init__(self, transport, recorder=None, clock=time.monotonic):
        self.transport, self.recorder, self.clock = transport, recorder, clock
        self.cv = threading.Condition(threading.RLock())
        self.raw, self.extra = {}, {}
        self.link = LinkWindow() if isinstance(transport, DroneHTTP) else None
        self.release_reason = ""
        self.received = self.http_time = self.position_time = None
        self.old_boots = set()
        self.seq, self.boot = 0, None
        self.token = secrets.token_hex(16)
        self.motion_reset()
        self.stop_seq = None
        self.stop_wakeup = None
        self.stop_until = 0
        self.stop_confirmed = None
        self.http_stops = 0
        self.failsafe = ""
        self.maintenance = False
        self.recording, self.record_error = False, ""
        self.record_lock = threading.Lock()
        self.record_epoch = 0
        self.events = queue.Queue(maxsize=4096)
        self.camera_pair = self.last_camera_id = None
        self.log_error = ""
        self.video = threading.Condition()
        self.viewers = 0
        self.jpg, self.video_seq, self.fps, self.frame_time = b"", 0, 0, None
        self.film, self.video_error = None, ""

    @contextmanager
    def video_viewer(self):
        # 录像与浏览器共用一个图传订阅。最后一名读者退出时才清空缓存。
        with self.video:
            self.viewers += 1
            last = self.video_seq
            self.video.notify_all()
        try:
            yield last
        finally:
            with self.video:
                self.viewers -= 1
                if self.viewers == 0:
                    self.jpg = b""
                    self.frame_time = None
                    self.fps = 0.0

    def latest_jpeg(self):
        with self.video:
            return self.jpg if self.fresh(self.frame_time, 0.5) else b""

    def video_telemetry(self):
        with self.cv:
            return self.sample_view()

    def enable_video(self, folder=ROOT / "records" / "videos", frame_source=None):
        # 只在正式服务成功绑定后启动，离线测试可注入本地帧。
        try:
            from flight_video import FlightVideo

            self.film = FlightVideo(folder, frame_source or self.latest_jpeg,
                                    self.video_telemetry, self.video_viewer)
        except Exception as exc:
            self.video_error = f"录像模块不可用，{exc}"

    def motion_reset(self):
        self.controller = self.arm_seq = None
        self.pending = False
        self.ui_at = self.stick_at = 0.0
        self.ui_frame, self.tx_frame = -1, 0
        self.cmd = NEUTRAL
        self.control_paused = False
        self.hover_was_confirmed = False
        self.recovery_id = 0
        self.gap_deadline = self.resume_after = None

    def link_status(self):
        span, drop, reason = self.link.status(self.clock()) if self.link else (None, None, "")
        if not self.fresh(self.received, DRONE_TIMEOUT_S):
            state, reason = "lost", "遥测中断"
        elif self.raw.get("proto") != 2:
            state, reason = "observer", "旧协议仅观察"
        elif self.control_paused or self.gap_deadline is not None:
            state, reason = "gap", "等待新鲜反馈和归中确认"
        elif reason:
            state = "warming"
        else:
            state = "ready"
        return dict(
            linkState=state, linkReady=not reason, linkBlock=reason, linkStableMs=span, linkDropPct=drop
        )

    def check_gap(self):
        """Called under cv before renewing any lease. Only existing hover can bridge a short gap."""
        if not self.controller or self.pending:
            return
        if not self.fresh(self.ui_at, UI_TIMEOUT_S):
            self.release_locked("主控心跳丢失")
            return
        if self.cmd[3] != 1:
            return
        now = self.clock()
        if self.gap_deadline is not None:
            if now >= self.gap_deadline:
                self.release_locked("遥测恢复超时")
            return
        if self.age(self.received) < STICK_TIMEOUT_S:
            return
        self.recovery_id += 1
        self.control_paused = True
        self.hover_was_confirmed = self.raw.get("hov") == 1 and any(self.raw.get("m") or [])
        self.gap_deadline = self.received + UI_TIMEOUT_S
        self.cmd = (0, 0, 0, 1, 0, self.raw["altCm"])
        self.event("TELEMETRY_STALE")
        if now >= self.gap_deadline:
            self.release_locked("遥测恢复超时")

    def invalidate(self):
        self.motion_reset()
        self.token = secrets.token_hex(16)
        self.cv.notify_all()

    def age(self, ts):
        return None if ts is None else max(0.0, self.clock() - ts)

    def fresh(self, ts, limit):
        return ts is not None and self.age(ts) <= limit

    def flow_block(self):
        if self.controller or self.maintenance or self.stop_seq is not None or self.http_stops:
            return "主控、急停或维护未结束"
        if not self.fresh(self.received, STICK_TIMEOUT_S):
            return "等待飞控实时遥测"
        if not confirmed_idle(self.raw):
            return "请先确认锁定、零油门和电机输出归零"
        if not self.fresh(self.position_time, 2.0):
            return "等待光流位置采样"
        if self.raw.get("proto") != 2 and not self.extra.get("httpIdle"):
            return "等待机端锁定回读"
        return ""

    def preflight(self):
        if not self.fresh(self.received, STICK_TIMEOUT_S):
            return "等待飞控实时遥测"
        d = self.raw
        if d.get("proto") != 2:
            return "旧固件仅支持观察、记录和急停"
        if self.link and (reason := self.link_status()["linkBlock"]):
            return reason
        if self.recording:
            return "请先结束手持记录"
        if self.maintenance:
            return "维护操作进行中"
        if self.stop_seq is not None or self.http_stops:
            return "等待急停确认"
        if d["ms"] < 2000:
            return "正在等待飞控启动"
        if not 0 <= d["altEst"] < 60:
            return "请将飞机放在地面"
        if d["fault"]:
            return "请检查故障原因，确认停机后按急停清除"
        if d.get("bbOk") != 1:
            return "机载黑匣子未就绪"
        if d.get("drive") != 1:
            return "电机驱动未就绪"
        if d["imuAge"] > 15 or d["imuHz"] <= 0:
            return "等待有效惯导数据"
        if d["tofAge"] > 150 or not d["tofSeq"]:
            return "等待有效测距数据"
        if d["flowAge"] > 120 or not d["flowSeq"]:
            return "等待有效光流数据"
        if max(abs(d["roll"]), abs(d["pitch"])) >= 15:
            return "请水平放置飞机"
        # Never relax the station bounds on the strength of a radio packet.
        # Older v2 boards did not advertise their different pre-arm gate.
        battery = d.get("batMv", d["vb"])
        if not number(battery) or not number(d["vb"]):
            return "等待有效电池读数"
        if not all(START_ABOVE_MV < mv <= START_MAX_MV for mv in (battery, d["vb"])):
            return (
                f"电压须大于 {START_ABOVE_MV / 1000:.2f} V 且不超过 {START_MAX_MV / 1000:.2f} V"
                f" · 即时 {battery / 1000:.3f} V，滤波 {d['vb'] / 1000:.3f} V"
            )
        if ("armAboveMv" in d or "armMaxMv" in d) and (d.get("armAboveMv"), d.get("armMaxMv")) != (
            START_ABOVE_MV,
            START_MAX_MV,
        ):
            return "机端电压门槛与地面站不一致"
        if (
            "armAboveMv" not in d
            and self.extra.get("ver", "").startswith(("r7i-hover-v2.1-", "r7i-hover-v2.2-"))
            and min(battery, d["vb"]) < 3450
        ):
            return "旧固件仍会拒绝本次电压，请先更新机端"
        return ""

    def arm_block(self):
        if self.controller:
            return "主控已占用"
        if not confirmed_idle(self.raw):
            return "等待飞控锁定和零输出"
        if self.seq >= INT32_MAX - 1 or self.tx_frame >= INT32_MAX:
            return "序号耗尽，请在锁定状态重启"
        return self.preflight()

    def hover_block(self, cid):
        if not cid or cid != self.controller or self.pending or self.raw.get("arm") != 1:
            return "请先完成受控解锁"
        if self.cmd[3] == 2:
            return "正在降落"
        if not self.fresh(self.received, STICK_TIMEOUT_S):
            return "遥测已过期"
        if self.cmd[3] == 1:
            return ""
        if self.cmd[0] or self.raw.get("thr") or any(self.raw.get("m", [])):
            return "手动推力未归零，禁止重新起飞"
        return self.preflight()

    def sample_view(self):
        """UDP owns flight dynamics. HTTP may supply positions only for legacy."""
        d = {**self.extra, **self.raw}
        online = self.fresh(self.received, DRONE_TIMEOUT_S)
        if not online:
            d.update(arm=None, thr=None, m=None, hov=None, rttMs=None, ackDelayMs=None)
        proto2 = self.raw.get("proto") == 2
        if d.get("feedbackOnly") or not online or not self.fresh(self.position_time, 0.35 if proto2 else 2.0):
            for k in POSITION:
                d[k] = None
        d.update(
            online=online,
            protoOk=online and proto2,
            observationOnly=not (online and proto2),
            udpAgeMs=round(self.age(self.received) * 1000) if self.received is not None else None,
            positionAgeMs=round(self.age(self.position_time) * 1000)
            if self.position_time is not None
            else None,
            positionSource=("udp" if proto2 else "http") if self.position_time is not None else None,
            positionSampleNs=int(self.position_time * 1e9) if self.position_time is not None else None,
            cmdThr=self.cmd[0],
            cmdRoll=self.cmd[1],
            cmdPitch=self.cmd[2],
            cmdHover=self.cmd[3],
            cmdYaw=self.cmd[4],
            cmdAltCm=self.cmd[5],
            txFrame=self.tx_frame,
            uiFrame=self.ui_frame,
            failsafe=self.failsafe,
            stopConfirmed=self.stop_confirmed if online else None,
            flowRecording=self.recording,
            logError=self.log_error,
            controlPaused=self.control_paused,
            requiresNeutral=self.gap_deadline is not None,
            recoveryId=self.recovery_id,
            resumeAfterFrame=self.resume_after,
            uiAgeMs=round(self.age(self.ui_at) * 1000) if self.controller else None,
            releaseReason=self.release_reason,
            vidFps=self.fps if self.fresh(self.frame_time, 2.0) else 0.0,
        )
        d.update(self.link_status())
        return d

    def snapshot(self, cid=None):
        with self.cv:
            self.check_gap()
            d = self.sample_view()
            mine = bool(cid and cid == self.controller)
            if mine and self.fresh(self.ui_at, UI_TIMEOUT_S):
                self.ui_at = self.clock()
            a, h = self.arm_block(), self.hover_block(cid)
            d.update(
                owner=mine and not self.pending,
                busy=bool(self.controller),
                pending=self.pending,
                armSeq=self.arm_seq if mine else None,
                armToken=self.token,
                canArm=not a,
                armBlock=a,
                canHover=not h,
                hoverBlock=h,
                videoRecording=bool(self.film and self.film.recording),
                videoEncoding=bool(self.film and self.film.encoding),
                lastVideo=self.film.last_video if self.film else "",
                lastVideoErr=self.video_error or (self.film.error if self.film else ""),
            )
            return d

    def event(self, name):
        row = self.sample_view()
        row.update(unix_ms=time.time_ns() // 1_000_000, event=name)
        # Front-camera shifts refer to one HTTP snapshot, not each UDP sample.
        # Keep raw pixels private. Never use the observations as flight inputs.
        for key in ("camFrames", "visConf", "visDx", "visDy", "visEdges", "cameraStateMs"):
            row.pop(key, None)
        if name == "TEL" and self.camera_pair is not None:
            cam = self.camera_pair
            age = (row.get("ms", 0) - cam["cameraStateMs"]) & UINT32
            if cam["seq"] == row.get("seq") and cam["boot"] == row.get("boot") and age <= 180:
                for key in ("cameraStateMs", "camFrames", "visDx", "visDy", "visConf", "visEdges"):
                    row[key] = cam[key]
                self.camera_pair = None
        for i, val in enumerate(row.get("m") or []):
            row[f"m{i}"] = val
        try:
            self.events.put_nowait(row)
        except queue.Full:
            self.log_error = "日志队列已满，部分记录丢失"

    def writer(self):
        # Never block the control loop on disk I/O. Expose any data loss.
        path = None
        while True:
            row = self.events.get()
            if path is None or row["event"] == "ARM_REQUEST":
                stamp = time.strftime("flight_%Y%m%d_%H%M%S_")
                path = ROOT / "records" / (stamp + str(time.time_ns()) + ".csv")
            try:
                path.parent.mkdir(exist_ok=True)
                header = not path.exists()
                with path.open("a", encoding="utf-8", newline="") as f:
                    w = csv.DictWriter(f, fieldnames=LOG_KEYS, extrasaction="ignore")
                    if header:
                        w.writeheader()
                    w.writerow(row)
            except OSError as e:
                self.log_error = f"日志写入失败 {e}"

    def receive_http(self, d):
        if not isinstance(d, dict):
            return
        with self.cv:
            if self.boot and d.get("boot") not in (self.boot, None):
                return
            self.http_time = self.clock()
            self.extra.update({k: d[k] for k in SLOW if number(d.get(k))})
            if isinstance(d.get("ver"), str):
                self.extra["ver"] = d["ver"]
            self.extra["mode"] = self.extra.get("visMode", 0)
            if self.raw.get("proto") == 2:
                if (
                    self.boot
                    and d.get("boot") == self.boot
                    and d.get("arm") == 1
                    and d.get("seq") == self.raw.get("seq")
                    and d.get("camOk") == 1
                    and uint(d.get("ms"))
                    and uint(d.get("camFrames"))
                    and d["camFrames"] > 0
                    and d["camFrames"] != self.last_camera_id
                    and all(number(d.get(k)) for k in ("visDx", "visDy", "visConf", "visEdges"))
                ):
                    self.last_camera_id = d["camFrames"]
                    self.camera_pair = dict(
                        cameraStateMs=d["ms"],
                        **{
                            k: d[k]
                            for k in ("boot", "seq", "camFrames", "visDx", "visDy", "visConf", "visEdges")
                        },
                    )
                return
            if not all(number(d.get(k)) for k in POSITION):
                return
            self.extra.update({k: d[k] for k in POSITION})
            self.extra["httpIdle"] = d.get("arm") == 0 and d.get("thr") == 0
            self.position_time = self.http_time
            # Legacy bench records stay coherent within one HTTP response.
            record = self.sample_view()
            record.update({k: d[k] for k in ("altEst", "vb", "roll", "pitch", "yaw") if k in d})
            epoch = self.record_epoch
        self.record_sample(record, epoch)

    def receive_udp(
        self,
        d,
        rtt_ms=None,
        *,
        sample_at=None,
        frame_lag=None,
        ack_ms=None,
        dropped=0,
        feedback_only=False,
        from_radio=False,
        fresh_hold=False,
    ):
        if not valid_packet(d):
            return False
        v2 = d.get("proto") == 2
        with self.cv:
            now = self.clock()
            sample_at = now if sample_at is None else min(now, sample_at)
            boot = d["boot"] if v2 else None
            if v2 and boot in self.old_boots:
                return False
            if not v2 and self.boot and self.fresh(self.received, DRONE_TIMEOUT_S):
                return False
            if v2 and boot == self.boot:
                delta = (d["ms"] - self.raw["ms"]) & UINT32
                if not 0 < delta < 2**31 or d["seq"] < self.raw["seq"]:
                    return False
                if self.stop_seq is not None and d["seq"] < self.stop_seq:
                    return False
            # A late packet cannot renew an expired session, even if the
            # transmitter was starved and missed the precise watchdog edge.
            self.check_gap()
            prior_frame = self.raw.get("frame", 0)
            if self.link and from_radio:
                self.link.add(d, now, sample_at, dropped)
            # A single physical test never spans a different boot or a link gap.
            interrupted = self.recording and (
                boot != self.boot or not self.fresh(self.received, DRONE_TIMEOUT_S) or not confirmed_idle(d)
            )
            if boot != self.boot:
                if self.boot is not None:
                    self.old_boots.add(self.boot)
                # New boot invalidates all motion, including pending HTTP responses.
                if self.controller:
                    self.failsafe = "飞控重启或协议变化"
                self.invalidate()
                self.position_time = None
                self.extra = {}
                self.camera_pair = self.last_camera_id = None
                # A restart must not turn an unrelated idle announcement into
                # acknowledgment of an outstanding STOP from the previous boot.
                self.seq = max(d.get("seq", 0), self.stop_seq or 0)
                self.boot = boot
            elif self.controller and not self.fresh(self.received, DRONE_TIMEOUT_S):
                self.release_locked("遥测中断")
            self.received = sample_at
            self.raw = dict(
                d,
                rttMs=round(rtt_ms, 1) if rtt_ms is not None else None,
                frameLag=frame_lag,
                ackDelayMs=round(ack_ms, 1) if ack_ms is not None else None,
                droppedUdp=dropped,
                feedbackOnly=feedback_only,
            )
            self.raw.pop("simulated", None)  # Only the local simulator sets the badge.
            if self.film:
                # 只通知已验收的遥测状态，不从解锁请求、急停请求或过期包推断录像边沿。
                try:
                    self.film.observe(d["arm"], boot)
                except Exception as exc:
                    self.video_error = f"录像通知失败，{exc}"
            self.seq = max(self.seq, d.get("seq", 0))
            if d["arm"] and self.stop_confirmed:
                self.stop_confirmed = None
            if v2:
                self.position_time = None if feedback_only else sample_at
            if (
                self.stop_seq is not None
                and confirmed_idle(d)
                and d.get("seq", -1) >= self.stop_seq
                and self.fresh(sample_at, STICK_TIMEOUT_S)
            ):
                self.stop_confirmed = True
                self.stop_seq = None
                self.event("STOP_ACK")
            if self.controller and not self.pending:
                if d.get("seq") != self.arm_seq or d["arm"] != 1:
                    self.event("ARM_LOST")
                    if confirmed_idle(d):
                        self.invalidate()
                    else:
                        self.stop_locked("解锁状态异常")
                elif d["hov"] == 2 and self.cmd[3] != 2:
                    # The flight guard can enter descent independently on sensor loss.
                    self.cmd = (0, 0, 0, 2, 0, self.cmd[5])
                    self.control_paused = False
                    self.gap_deadline = self.resume_after = None
                    self.event("ONBOARD_LAND")
                elif self.gap_deadline is not None:
                    # A PING proves board liveness only. It cannot confirm a
                    # stick, arm a motor or publish a fresh position sample.
                    if not (
                        self.hover_was_confirmed
                        and d["hov"] == 1
                        and d["fault"] == 0
                        and d["thr"] == 0
                        and d.get("drive") == 1
                        and any(d["m"])
                        and 15 <= d["altCm"] <= 150
                        and d["altCm"] == self.cmd[5]
                        and d["imuAge"] <= 15
                        and d["flowAge"] <= 350
                        and d["tofAge"] <= 180
                    ):
                        self.release_locked("恢复时机端状态异常")
                    elif self.fresh(sample_at, STICK_TIMEOUT_S):
                        if self.control_paused:
                            self.control_paused = False
                            # A distinct accepted neutral THR can arrive at
                            # the board late. Align this one recovery window
                            # with its device sample, never PC receipt time.
                            # A repeated PING or an old direction cannot move it.
                            if fresh_hold and d.get("frame", 0) > prior_frame:
                                self.gap_deadline = sample_at + UI_TIMEOUT_S
                            self.event("RECOVERY_FEEDBACK")
                        elif (
                            self.resume_after is not None
                            and not feedback_only
                            and d.get("frame", 0) > self.resume_after
                            and d.get("frame", 0) > prior_frame
                        ):
                            self.resume_after = self.gap_deadline = None
                            self.event("LINK_RECOVERED")
            if self.controller or d["arm"]:
                self.event("TEL")
            epoch = self.record_epoch
            record = self.sample_view() if self.recording and v2 else None
            self.cv.notify_all()
        if interrupted:
            self.record_sample({}, epoch, "设备、连接或锁定状态变化")
        elif record is not None:
            self.record_sample(record, epoch)
        return True

    def arm(self, cid, token):
        with self.cv:
            if not re.fullmatch(r"[A-Za-z0-9_-]{1,128}", cid or ""):
                raise Rejected("缺少页面标识", 400)
            if not token or self.token != token:
                raise Rejected("解锁请求已过期")
            reason = self.arm_block()
            if reason:
                raise Rejected(reason)
            self.invalidate()
            self.seq += 1
            seq, boot = self.seq, self.boot
            self.controller, self.pending, self.arm_seq = cid, True, seq
            self.release_reason = ""
            self.ui_at = self.clock()
            self.event("ARM_REQUEST")
        try:
            ok = self.transport.post(f"/api/arm?on=1&seq={seq}&proto=2&boot={boot}", timeout=0.8)
        except (OSError, HTTPException):
            ok = False
        with self.cv:

            def done():
                return (
                    self.arm_seq != seq
                    or self.boot != boot
                    or (self.raw.get("seq") == seq and self.raw.get("arm") == 1)
                )

            if ok:
                self.cv.wait_for(done, timeout=0.35)
            if self.arm_seq != seq or self.boot != boot or not self.pending:
                raise Rejected("本次解锁已取消")
            if (
                not ok
                or not done()
                or not self.fresh(self.ui_at, UI_TIMEOUT_S)
                or not self.fresh(self.received, STICK_TIMEOUT_S)
                or self.raw.get("hov") != 0
                or self.raw.get("thr") != 0
                or any(self.raw.get("m", []))
            ):
                self.stop_locked("未收到有效解锁回读")
                raise Rejected("解锁失败，正请求锁定", 504)
            self.pending = False
            self.failsafe = ""
            self.stop_confirmed = None
            self.ui_at = self.stick_at = self.clock()
            self.event("ARM_ACK")
            return {"ok": 1, "arm": 1, "armSeq": seq}

    def motion(self, cid, seq, frame, command, recovery=0):
        with self.cv:
            self.check_gap()
            if not cid or self.controller != cid or self.pending or self.arm_seq != seq:
                raise Rejected("当前页面没有控制权", 403)
            if not uint(frame) or frame <= self.ui_frame:
                raise Rejected("已过期的控制帧")
            if not self.fresh(self.ui_at, UI_TIMEOUT_S) or not self.fresh(self.received, STICK_TIMEOUT_S):
                raise Rejected("遥测或页面心跳已过期")
            if self.control_paused or recovery != self.recovery_id:
                raise Rejected("链路短时中断，请等待最新状态")
            v, r, p, h, y, a = command
            # 机端只在路线 A 将这两列解释为坐标。其他模式拒绝超限倾角，
            # 避免地面站持续转发机端将丢弃的帧，最终误触断链。
            coordinates = h == 1 and self.raw.get("visMode", self.extra.get("visMode")) == 3
            if (
                not 0 <= v <= 750
                or max(abs(r), abs(p)) > (1000 if coordinates else 150)
                or abs(y) > 800
                or h not in (0, 1, 2)
                or not 15 <= a <= 150
                or (h and v)
            ):
                raise Rejected("控制参数超出范围", 400)
            if self.cmd[3] == 2 and h != 2:
                raise Rejected("降落期间只允许急停")
            if self.cmd[3] == 1 and h == 0:
                raise Rejected("悬停期间请使用降落或急停")
            if h == 1:
                reason = self.hover_block(cid)
                if reason:
                    raise Rejected(reason)
                if self.gap_deadline is not None:
                    if tuple(command) != self.cmd or not self.fresh(self.received, LINK_FRESH_S):
                        raise Rejected("恢复期间仅接受保持机端高度的归中指令")
                    if self.resume_after is None:
                        self.resume_after = self.tx_frame
                        self.event("RECOVERY_NEUTRAL")
            if h == 2:
                if self.cmd[3] != 2 and not any(self.raw["m"]):
                    if self.cmd[3] == 1 or self.cmd[0]:
                        # Cancel an unacknowledged start; never let the pending thrust persist.
                        self.stop_locked("起飞已取消")
                    raise Rejected("电机无输出，无需降落")
                command = (0, 0, 0, 2, 0, self.cmd[5])
                self.gap_deadline = self.resume_after = None
            self.cmd = tuple(command)
            self.ui_at = self.stick_at = self.clock()
            self.ui_frame = frame
            return dict(zip(CONTROL_KEYS, self.cmd), ok=1, frame=frame)

    def release_locked(self, reason):
        # Only the vehicle knows whether it is actually airborne. Stop sending
        # commands and let its bounded link-loss policy run. Never resume a lease.
        self.release_reason = reason
        if self.raw.get("proto") == 2 and self.raw.get("arm") == 1 and self.raw.get("hov") in (1, 2):
            self.event("LEASE_LOST")
            self.invalidate()
            self.failsafe = reason + "，已撤销控制，等待机端状态"
        else:
            self.stop_locked(reason)

    def stop_locked(self, reason):
        self.invalidate()
        self.failsafe = reason
        if self.stop_seq is None:
            self.seq = min(self.seq + 1, UINT32)
            self.stop_seq = self.seq
        self.stop_confirmed = False
        self.stop_until = self.clock() + 1.5
        if self.stop_wakeup is not None:
            self.stop_wakeup()
        self.event("STOP")
        return self.stop_seq

    def stop(self, unload_cid=None, reason=""):
        with self.cv:
            if unload_cid is not None and (not unload_cid or unload_cid != self.controller):
                return {"ok": 1, "ignored": "passive_observer_unload"}
            if unload_cid and self.raw.get("hov") in (1, 2) and self.raw.get("arm") == 1:
                reasons = {
                    "pagehide": "主控页面离开",
                    "ui_timeout": "页面状态请求超时",
                    "ownership_lost": "页面控制权变化",
                    "arm_cancelled": "页面起飞确认取消",
                }
                self.release_locked(reasons.get(reason, "页面离开或链路中断"))
                return {"ok": 1, "released": True}
            seq = self.stop_locked("页面已关闭" if unload_cid else "")
            # The radio loop starts repeating STOP immediately, independent of HTTP.
            self.cv.wait_for(lambda: self.stop_seq != seq, timeout=0.16)
            fallback = self.stop_seq == seq
            if fallback:
                self.http_stops += 1
        if fallback:
            try:
                self.transport.post(f"/api/stop?seq={seq}", timeout=0.55)
            except (OSError, HTTPException):
                pass
            finally:
                with self.cv:
                    self.http_stops -= 1
        with self.cv:
            self.cv.wait_for(lambda: self.stop_seq != seq, timeout=0.45)
            if not self.stop_confirmed:
                raise Rejected("未确认电机输出归零", 504)
            return {"ok": 1, "confirmed": 1}

    def next_packet(self):
        with self.cv:
            self.check_gap()
            if self.controller:
                if self.tx_frame >= INT32_MAX:
                    self.stop_locked("控制帧已耗尽")
                elif not self.fresh(self.received, DRONE_TIMEOUT_S):
                    self.release_locked("遥测中断")
                elif not self.fresh(self.ui_at, UI_TIMEOUT_S):
                    self.release_locked("主控心跳丢失")
                elif not self.pending and self.cmd[3] != 2 and not self.fresh(self.stick_at, STICK_TIMEOUT_S):
                    v, _, _, h, _, a = self.cmd
                    self.cmd = (v, 0, 0, h, 0, a)
                    if v and not self.fresh(self.stick_at, UI_TIMEOUT_S):
                        self.stop_locked("手动油门指令已过期")
            if self.stop_seq is not None and self.clock() < self.stop_until:
                return f"STOP={self.stop_seq}"
            if (
                not self.controller
                or self.pending
                or self.control_paused
                or (self.gap_deadline is not None and self.resume_after is None)
                or not self.fresh(self.received, STICK_TIMEOUT_S)
            ):
                return "PING"
            self.tx_frame += 1
            return "THR=" + ",".join(map(str, (*self.cmd, self.arm_seq, self.tx_frame, self.boot)))

    def flow_status(self):
        with self.record_lock:
            status = dict(self.recorder.status()) if self.recorder else {}
            with self.cv:
                reason = self.flow_block() if self.recorder else "未安装记录模块"
                if self.recording:
                    reason = "记录中"
                status.update(active=self.recording, ready=not reason, block=reason)
                if self.record_error:
                    status["msg"] = self.record_error
                return status

    def flow_action(self, start):
        with self.record_lock:
            if not self.recorder:
                raise Rejected("未安装记录模块", 503)
            with self.cv:
                if start:
                    reason = self.flow_block()
                    if reason or self.recording:
                        raise Rejected(reason or "请先结束上一次记录")
                    self.token = secrets.token_hex(16)
                    self.recording, self.record_error = True, ""
                    self.record_epoch += 1
                elif not self.recording:
                    return {"ok": 1}
            try:
                result = self.recorder.start() if start else self.recorder.stop()
                if isinstance(result, dict) and result.get("ok") == 0:
                    raise Rejected(result.get("err", "记录失败"))
                return {"ok": 1, **(result if isinstance(result, dict) else {})}
            except Exception as e:
                self.record_error = f"记录失败 {e}"
                with self.cv:
                    self.recording = False
                raise Rejected(self.record_error, 500) from e
            finally:
                if not start:
                    with self.cv:
                        self.recording = False

    def record_sample(self, d, epoch, interruption=""):
        if not self.recording:
            return
        with self.record_lock:
            if self.recording and self.record_epoch == epoch:
                try:
                    with self.cv:
                        reason = interruption or self.flow_block()
                    if reason or not confirmed_idle(d):
                        raise Rejected(reason or "锁定状态改变")
                    self.recorder.sample(d)
                except Exception as e:
                    self.record_error = f"记录中断 {e}"
                    try:
                        self.recorder.stop()
                    except Exception as err:
                        self.record_error += f" 保存失败 {err}"
                    with self.cv:
                        self.recording = False

    def service(self, path, q):
        with self.cv:
            if self.flow_block() or self.recording or self.raw.get("proto") != 2:
                raise Rejected("维护仅限新固件锁定、未记录时")
            self.maintenance = True
            self.token = secrets.token_hex(16)
        try:
            if path == "/api/scan":
                return json.loads(self.transport.get("/api/scan?apply=1", timeout=5))
            if path == "/api/txpwr":
                if q.get("q") not in {"34", "44", "56", "68", "80"}:
                    raise Rejected("功率无效", 400)
                path += "?q=" + q["q"]
            elif path == "/api/mode":
                if q.get("m") not in {"0", "1", "2", "3", "4", "5"}:
                    raise Rejected("模式无效", 400)
                path += "?m=" + q["m"]
            elif path == "/api/params":
                qs = urllib.parse.urlencode(q)
                if qs:
                    path += "?" + qs
            if not self.transport.post(path, timeout=1.2):
                raise Rejected("机端未确认", 504)
            return {"ok": 1}
        finally:
            with self.cv:
                self.maintenance = False


class DroneHTTP:
    """No proxies or redirects for board-local requests."""

    class Direct(urllib.request.HTTPRedirectHandler):
        def redirect_request(self, *args):
            return None

    def __init__(self):
        self.opener = urllib.request.build_opener(urllib.request.ProxyHandler({}), self.Direct())

    def get(self, path, timeout):
        with self.opener.open(f"http://{DRONE_IP}{path}", timeout=timeout) as response:
            return response.read()

    def post(self, path, timeout, data=b"", headers=None):
        try:
            req = urllib.request.Request(
                f"http://{DRONE_IP}{path}", data=data, headers=headers or {}, method="POST"
            )
            with self.opener.open(req, timeout=timeout) as response:
                if path == "/api/ota":
                    return response.status == 200
                return response.status == 200 and json.load(response).get("ok") == 1
        except (OSError, HTTPException, ValueError, AttributeError):
            return False


def decode(raw):
    def invalid(token):
        raise ValueError(f"invalid number {token}")

    return json.loads(raw, parse_constant=invalid)


class Radio:
    """One nonblocking socket. A delayed response must never pace the transmitter."""

    period = 0.020
    peer = (DRONE_IP, 14551)

    def __init__(self, station, sock):
        self.station = station
        if station.link is None:
            station.link = LinkWindow()
        self.sock = sock
        self.sock.setblocking(False)
        self.due = 0.0
        self.sent = {}  # (boot, arm seq, THR frame) -> monotonic send time
        self.hold = {}  # Derive only from our transmitted, neutral hover commands.
        self.last_tx = None
        self.last_stop = None
        self.device_time = station.received
        self.dropped = 0

    def urgent(self):
        seq = self.station.stop_seq
        return seq is not None and seq != self.last_stop

    def transmit(self):
        s = self.station
        wire = s.next_packet()
        now = s.clock()
        # 依据绝对截止时间排程，避免每次调度迟到都积累到下一帧。
        # 严重迟到时从当前时刻重排，禁止突发补发旧方向。急停始终抢占。
        if self.due <= now < self.due + self.period / 2:
            self.due += self.period
        else:
            self.due = now + self.period
        self.last_stop = int(wire[5:]) if wire.startswith("STOP=") else None
        self.last_tx = None
        try:
            self.sock.sendto(wire.encode("ascii"), self.peer)
        except OSError:
            if self.last_stop is not None:
                self.due = now + 0.004
            return
        if wire.startswith("THR="):
            v, r, p, h, y, cm, seq, frame, boot = map(int, wire[4:].split(","))
            self.last_tx = (boot, seq, frame)
            self.sent[self.last_tx] = now
            if h == 1 and not (v or r or p or y):
                self.hold[self.last_tx] = cm
            if len(self.sent) > 64:
                oldest = next(iter(self.sent))
                self.hold.pop(oldest, None)
                del self.sent[oldest]
        elif self.last_stop is not None:
            self.sent.clear()
            self.hold.clear()

    def drain(self):
        """Coalesce queued packets before publishing. Never wait for another reply."""
        s = self.station
        newest = None
        boot = s.boot
        previous = s.raw
        retired = set(s.old_boots)
        for _ in range(64):
            if self.urgent():
                self.transmit()
            try:
                data, peer = self.sock.recvfrom(2048)
            except OSError:
                break
            if peer != self.peer:
                continue
            try:
                d = decode(data)
            except (TypeError, ValueError, OverflowError):
                continue
            if not valid_packet(d):
                continue
            if d.get("proto") == 2:
                if d["boot"] in retired:
                    self.dropped += 1
                    continue
                if boot == d["boot"]:
                    diff = (d["ms"] - previous["ms"]) & UINT32
                    if not 0 < diff < 2**31 or d["seq"] < previous["seq"]:
                        self.dropped += 1
                        continue
                    if d["arm"] and d["seq"] == s.arm_seq and s.tx_frame:
                        n = d.get("frame")
                        if not uint(n) or n > s.tx_frame or n < previous.get("frame", 0):
                            self.dropped += 1
                            continue
                else:
                    if boot:
                        retired.add(boot)
                    boot = d["boot"]
            elif boot:
                if newest or s.fresh(s.received, DRONE_TIMEOUT_S):
                    self.dropped += 1
                    continue
                boot = None
            if s.recording and not confirmed_idle(d):
                # A newer idle sample must not hide a brief loss of the
                # bench interlock inside the same batch.
                s.record_sample({}, s.record_epoch, "锁定状态变化")
            if newest:
                self.dropped += 1
            newest = previous = d
        else:
            # Still potentially backlogged. Do not publish an intermediate
            # sample as current. Bound work per pass so STOP always has service.
            if newest:
                self.dropped += 1
            return
        if newest is not None:
            self.publish(newest)

    def publish(self, d):
        s = self.station
        with s.cv:
            s.check_gap()
        now = s.clock()
        at = now
        rtt = lag = ack = None
        key = None
        feedback_only = False
        if d.get("proto") == 2 and d["boot"] == s.boot:
            # Propagate board time against the earliest observed arrival line.
            # This accounts for queueing even during PING (no echoed nonce).
            # Uptime wraps at 2**32 ms. No wall-clock synchronization assumed.
            delta = ((d["ms"] - s.raw["ms"]) & UINT32) / 1000
            if self.device_time is not None:
                at = min(now, self.device_time + delta)
            frame = d.get("frame")
            if d["arm"] and d["seq"] == s.arm_seq and s.tx_frame:
                key = (d["boot"], d["seq"], frame)
                if not uint(frame) or frame > s.tx_frame:
                    self.dropped += 1
                    return
                lag = s.tx_frame - frame
                sent = self.sent.get(key)
                if s.gap_deadline is not None and (s.resume_after is None or frame <= s.resume_after):
                    # During a gap the controller sends PING. A new device
                    # snapshot can retain its previous accepted THR index.
                    # It is evidence of state, never a new THR acknowledgment.
                    feedback_only = True
                elif sent is None or frame <= s.raw.get("frame", 0):
                    # A rejected THR or a PING can echo the previous command.
                    # Still surface a forced descent without renewing controls.
                    if d["hov"] != 2 or s.raw.get("hov") == 2:
                        self.dropped += 1
                        return
                    at = min(at, s.received)
                else:
                    ack = (now - sent) * 1000
                    if key == self.last_tx and lag == 0:
                        rtt = ack
        # Use send time as a conservative age bound for command feedback.
        # Do not let a queued radio reply make old positions look fresh.
        sample_at = min(at, self.sent[key]) if ack is not None else at
        if s.receive_udp(
            d,
            rtt,
            sample_at=sample_at,
            frame_lag=lag,
            ack_ms=ack,
            dropped=self.dropped,
            feedback_only=feedback_only,
            from_radio=True,
            fresh_hold=feedback_only and self.hold.get(key) == d.get("altCm"),
        ):
            self.device_time = at
            if ack is not None or feedback_only:
                self.sent.pop(key, None)
                self.hold.pop(key, None)
        else:
            self.dropped += 1

    def step(self):
        if self.urgent():
            self.transmit()
        self.drain()
        if self.urgent() or self.station.clock() >= self.due:
            self.transmit()


def _radio_waiter(radio, cleanup):
    """Windows 使用线程专属高分辨率定时器，保留可抢占的急停唤醒。"""
    station = radio.station

    def wait_cv(seconds):
        with station.cv:
            station.cv.wait_for(radio.urgent, timeout=seconds)

    if os.name != "nt":
        return wait_cv
    # Windows 上 Condition.wait(4ms) 可能耗去约 15ms。只改善本线程的
    # 唤醒粒度，不更改全系统定时器。无此能力的主机沿用条件变量。
    try:
        import _winapi
        import ctypes

        kernel = ctypes.WinDLL("kernel32", use_last_error=True)
        kernel.CreateWaitableTimerExW.restype = ctypes.c_void_p
        # CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, SYNCHRONIZE | TIMER_MODIFY_STATE
        timer = kernel.CreateWaitableTimerExW(None, None, 2, 0x100002)
        if not timer:
            return wait_cv
        cleanup.callback(_winapi.CloseHandle, timer)
        wake = _winapi.CreateEventW(0, False, False, None)
        cleanup.callback(_winapi.CloseHandle, wake)
    except (ImportError, AttributeError, OSError):
        return wait_cv

    def detach():
        with station.cv:
            station.stop_wakeup = None

    def wake_now():
        try:
            _winapi.SetEvent(wake)
        except OSError:
            # 高分辨率定时器失败不能中断急停处理或阻塞 HTTP 后备通道。
            detach()

    cleanup.callback(detach)
    with station.cv:
        station.stop_wakeup = wake_now

    def wait_precise(seconds):
        # 相对时间以负的 100ns 为单位。自动复位的唤醒事件不会丢失并发急停。
        delay = ctypes.c_longlong(-max(1, round(seconds * 10_000_000)))
        if station.stop_wakeup is not None:
            try:
                if kernel.SetWaitableTimer(ctypes.c_void_p(timer), ctypes.byref(delay), 0, None, None, 0):
                    _winapi.WaitForMultipleObjects([wake, timer], False, 10)
                    return
            except OSError:
                pass
            detach()
        wait_cv(seconds)

    return wait_precise


def radio_loop(station):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock, ExitStack() as cleanup:
        radio = Radio(station, sock)
        wait = _radio_waiter(radio, cleanup)
        while True:
            radio.step()
            remaining = radio.due - station.clock()
            if remaining > 0 and not radio.urgent():
                wait(min(0.004, remaining))


def telemetry_loop(station):
    while True:
        if background_http_allowed(station):
            try:
                station.receive_http(decode(station.transport.get("/api/state", timeout=1.0)))
            except (OSError, HTTPException, ValueError, TypeError, OverflowError):
                pass
        with station.cv:
            stale_epoch = station.record_epoch if station.recording and station.flow_block() else None
        if stale_epoch is not None:
            station.record_sample({}, stale_epoch)
        time.sleep(0.08 if station.recording and station.raw.get("proto") != 2 else 0.65)


def background_http_allowed(station):
    # V2.5 stores camera evidence on board. Do not compete for the radio
    # during its flight. Other versions still need the existing HTTP feed.
    with station.cv:
        return not (
            station.extra.get("ver")
            in {
                "r7i-hover-v2.5-link",
                "r7i-hover-v2.6-smooth",
                "r7i-hover-v2.7-takeoff",
                "r7i-hover-v2.8-pro",
                "r7i-hover-v2.9-dji", "r7i-hover-v2.10-dji", "r7i-hover-v2.11-dji", "r7i-hover-v2.12-dji", "r7i-hover-v2.13-silk", "r7i-hover-v2.14-glass", "r7i-hover-v3.0-pro", "r7i-hover-v3.1-hinf", "r7i-hover-v3.2-diamond", "r7i-hover-v3.3-perfect", "r7i-hover-v3.4-r7i", "r7i-hover-v3.5-final", "r7i-hover-v3.6-dji-lock", "r7i-hover-v3.7-dji-zen", "r7i-hover-v3.8-cine", "r7i-hover-v3.9-dji-honey", "r7i-hover-v3.10-taiji", "r7i-hover-v3.11-pos", "r7i-hover-v4.0-dji-core", "r7i-hover-v4.1-razor", "r7i-hover-v4.2-subcm", "r7i-hover-v4.3-silk", "r7i-hover-v4.4-butter", "r7i-hover-v4.5-show", "r7i-hover-v4.6-cinema", "r7i-hover-v4.7-statue", "r7i-hover-v4.8-zen",
            }
            and (station.controller or station.raw.get("arm") == 1)
        )


class JpegReassembler:
    """#083 UDP 高清 JPEG 分片乱序容错重组器（4 帧滑动窗口 + 头尾完整性校验，防乱序丢帧与花屏）。"""

    def __init__(self, max_frames: int = 4):
        self.max_frames = max_frames
        self.buf: OrderedDict[int, tuple[int, dict[int, bytes]]] = OrderedDict()

    def feed(self, packet: bytes) -> bytes | None:
        if len(packet) < 9 or packet[:2] != b"R7" or packet[6] != 0xFE or packet[7] != 0xFF:
            return None
        fid = packet[2] | (packet[3] << 8)
        idx, total = packet[4], packet[5]
        if total == 0 or idx >= total or total > 32:
            return None
        entry = self.buf.get(fid)
        if entry is None or entry[0] != total:
            self.buf[fid] = (total, {idx: packet[8:]})
        else:
            entry[1][idx] = packet[8:]
        while len(self.buf) > self.max_frames:
            self.buf.popitem(last=False)
        total_exp, chunks = self.buf[fid]
        if len(chunks) == total_exp:
            raw_jpg = b"".join(chunks[i] for i in range(total_exp))
            stale = [k for k in self.buf if k == fid or 0 < ((fid - k) & 0xFFFF) < 0x8000]
            for k in stale:
                self.buf.pop(k, None)
            if len(raw_jpg) > 64 and raw_jpg[:2] == b"\xff\xd8" and raw_jpg[-2:] == b"\xff\xd9":
                return raw_jpg
        return None


def video_loop(station):
    import cv2
    import numpy as np

    clahe = cv2.createCLAHE(clipLimit=2.2, tileGridSize=(4, 4))
    while True:
        with station.video:
            station.video.wait_for(lambda: station.viewers > 0)
        # The airframe expires its video lease after 10 seconds. A new
        # socket on reopen also prevents redisplaying old queued frames.
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            try:
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 262144)
            except OSError:
                pass
            sock.settimeout(0.25)
            last_sub, count, begin = -10, 0, time.monotonic()
            reasm = JpegReassembler(max_frames=4)
            while station.viewers > 0:
                try:
                    peer = (DRONE_IP, 14552)
                    now = time.monotonic()
                    if now - last_sub > 2.5:
                        sock.sendto(b"SUB", peer)
                        last_sub = now
                    packet, source = sock.recvfrom(1500)
                    if source != peer or len(packet) < 9 or packet[:2] != b"R7":
                        continue
                    jpg_bytes = None
                    if packet[6] == 0xFE and packet[7] == 0xFF:
                        # 彩色 JPEG 分片协议（带乱序容错与头尾校验）+ 实时 480x360 锐化超分
                        jpg_bytes = reasm.feed(packet)
                        if jpg_bytes:
                            arr = np.frombuffer(jpg_bytes, dtype=np.uint8)
                            bgr = cv2.imdecode(arr, cv2.IMREAD_COLOR)
                            if bgr is None:
                                continue
                            # 硬件 JPEG 为 320×240，回退软件编码为 160×120。
                            if bgr.shape[1] <= 240 or bgr.shape[:2] == (240, 320):
                                up = cv2.resize(bgr, (480, 360), interpolation=cv2.INTER_CUBIC)
                                blur = cv2.GaussianBlur(up, (0, 0), 1.0)
                                sharp = cv2.addWeighted(up, 1.35, blur, -0.35, 0)
                                ok, enc = cv2.imencode(".jpg", sharp, [int(cv2.IMWRITE_JPEG_QUALITY), 88])
                                if ok:
                                    jpg_bytes = enc.tobytes()
                    elif len(packet) == 1416 and packet[5] == 1:
                        # 兼容旧版 64x44 4-bit 灰度单包协议
                        pixels = np.frombuffer(packet[8:], dtype=np.uint8)
                        gray = np.empty(64 * 44, dtype=np.uint8)
                        gray[0::2] = (pixels >> 4) * 17
                        gray[1::2] = (pixels & 15) * 17
                        enhanced = clahe.apply(gray.reshape(44, 64))
                        frame = cv2.resize(enhanced, (480, 330), interpolation=cv2.INTER_CUBIC)
                        ok, jpg = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
                        if ok:
                            jpg_bytes = jpg.tobytes()
                    if jpg_bytes:
                        with station.video:
                            station.jpg = jpg_bytes
                            station.frame_time = time.monotonic()
                            station.video_seq += 1
                            station.video.notify_all()
                        count += 1
                        if now - begin >= 1:
                            station.fps = round(count / (now - begin), 1)
                            count, begin = 0, now
                except (OSError, ValueError, cv2.error):
                    pass


def read_wlan2_signal(alias="WLAN 2"):
    import subprocess
    info = {"adapter": alias, "ssid": "", "signalPct": None, "rssiDbm": None, "channel": None, "rxMbps": None}
    if os.name != "nt":
        return info
    try:
        out = subprocess.check_output(
            ["netsh.exe", "wlan", "show", "interfaces"],
            timeout=2,
            creationflags=subprocess.CREATE_NO_WINDOW,
            stderr=subprocess.DEVNULL,
        ).decode("utf-8", errors="replace")
        m = re.search(r"(?mi)^[^:\r\n]+:[ \t]*" + re.escape(alias) + r"[ \t]*\r?$", out)
        if not m:
            return info
        block = re.split(r"\r?\n[ \t]*\r?\n", out[m.end() :].lstrip("\r\n"), maxsplit=1)[0]
        for key, pat, cast in [
            ("ssid", r"(?mi)^\s*SSID\s*:\s*(.*?)\s*$", str),
            ("signalPct", r"(?mi)^\s*(?:Signal|信号)\s*:\s*(\d+)\s*%", int),
            ("rssiDbm", r"(?mi)^\s*Rssi\s*:\s*(-?\d+)", int),
            ("channel", r"(?mi)^\s*(?:Channel|信道)\s*:\s*(\d+)", int),
            ("rxMbps", r"(?mi)^\s*(?:Receive rate \(Mbps\)|接收速率\(Mbps\)|接收速率)\s*:\s*([0-9.]+)", float),
        ]:
            hit = re.search(pat, block)
            if hit:
                info[key] = cast(hit.group(1))
        if info["rssiDbm"] is None and info["signalPct"] is not None:
            info["rssiDbm"] = round(info["signalPct"] / 2.0 - 100.0)
    except (OSError, subprocess.SubprocessError, ValueError):
        pass
    return info


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    @property
    def station(self):
        return self.server.station

    def respond(self, code, data, mime, *, attachment=False):
        self.send_response(code)
        self.send_header("Content-Type", mime)
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Frame-Options", "DENY")
        self.send_header("Cross-Origin-Resource-Policy", "same-origin")
        self.send_header("Content-Security-Policy", "frame-ancestors 'none'; base-uri 'none'")
        self.send_header("X-Content-Type-Options", "nosniff")
        if attachment:
            self.send_header("Content-Disposition", 'attachment; filename="r7i_blackbox.csv"')
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def json(self, code, obj):
        self.respond(
            code,
            json.dumps(obj, ensure_ascii=False, allow_nan=False).encode("utf-8"),
            "application/json; charset=utf-8",
        )

    def mjpeg(self):
        s = self.station
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Cross-Origin-Resource-Policy", "same-origin")
        self.end_headers()
        with s.video_viewer() as last:
            while True:
                with s.video:
                    if not s.video.wait_for(lambda: s.video_seq != last, timeout=10):
                        return
                    jpg, last = s.jpg, s.video_seq
                self.wfile.write(
                    b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                    + str(len(jpg)).encode()
                    + b"\r\n\r\n"
                    + jpg
                    + b"\r\n"
                )

    def read_request(self):
        port = self.server.server_address[1]
        if self.headers.get("Host") not in {f"localhost:{port}", f"127.0.0.1:{port}"}:
            raise Rejected("仅接受本机地址", 403)
        url = urllib.parse.urlsplit(self.path)
        entries = urllib.parse.parse_qsl(url.query, keep_blank_values=True, max_num_fields=20)
        q = dict(entries)
        if len(entries) != len(q):
            raise Rejected("重复参数", 400)
        if self.command == "POST" and not same_site(self.headers, port, url.path != "/api/stop"):
            raise Rejected("仅接受本地控制台请求", 403)
        return url.path, q

    def get(self, path, q):
        if path == "/api/state":
            return self.json(200, self.station.snapshot(q.get("cid")))
        if path == "/api/rssi":
            snap = self.station.snapshot()
            board_rssi = None
            try:
                with urllib.request.urlopen(f"http://{DRONE_IP}/api/state", timeout=0.35) as r:
                    st = json.loads(r.read().decode("utf-8", errors="replace"))
                    if isinstance(st.get("staRssi"), (int, float)) and st["staRssi"] < 0:
                        board_rssi = int(st["staRssi"])
            except Exception:
                pass
            if board_rssi is not None:
                # 将实时 dBm (-100..-35) 线性映射为直观 0..100%，零缓存毫秒级响应
                pct = max(0, min(100, round((board_rssi + 100) * 100 / 60)))
                sig = {
                    "adapter": "ESP32-S3 射频实时直读",
                    "ssid": "R7i-Drone",
                    "signalPct": pct,
                    "rssiDbm": board_rssi,
                    "channel": snap.get("apCh"),
                    "rxMbps": None,
                }
            else:
                sig = read_wlan2_signal(os.environ.get("R7I_ADAPTER", "WLAN 2"))
            sig.update({
                "online": snap.get("online", False),
                "udpAgeMs": snap.get("udpAgeMs"),
                "droppedUdp": snap.get("droppedUdp"),
                "txPwr": snap.get("txPwr"),
                "linkState": snap.get("linkState"),
                "ver": snap.get("ver"),
            })
            return self.json(200, sig)
        if path == "/flow":
            return self.json(200, self.station.flow_status())
        if path == "/mjpeg":
            return self.mjpeg()
        if path == "/api/params":
            try:
                return self.json(200, json.loads(self.station.transport.get("/api/params", timeout=1.5)))
            except Exception as e:
                raise Rejected(f"读取参数失败: {e}", 504) from e
        if path == "/api/bb":
            with self.station.cv:
                if self.station.controller or not confirmed_idle(self.station.sample_view()):
                    raise Rejected("请在锁定并确认零输出后下载黑匣子")
                if self.station.raw.get("bbOk") == 0:
                    raise Rejected("机载黑匣子不可用")
            try:
                data = self.station.transport.get("/api/bb", timeout=5)
            except urllib.error.HTTPError as e:
                raise Rejected("机端尚无可下载的冻结记录，请稍后再试") from e
            return self.respond(200, data, "text/csv; charset=utf-8", attachment=True)
        name = "index.html" if path == "/" else path.lstrip("/")
        file = (WEB / name).resolve()
        if not file.is_relative_to(WEB.resolve()) or not file.is_file():
            raise Rejected("没有此资源", 404)
        mime = {".js": "text/javascript", ".css": "text/css", ".html": "text/html"}.get(
            file.suffix, mimetypes.guess_type(file.name)[0] or "application/octet-stream"
        )
        return self.respond(200, file.read_bytes(), mime)

    def post(self, path, q):
        s = self.station
        if path == "/api/stop":
            return s.stop(q.get("cid", "") if q.get("unload") == "1" else None, q.get("reason", ""))
        if path == "/api/arm":
            if q.get("on") == "0":
                return s.stop()
            if q.get("on") != "1":
                raise Rejected("缺少解锁请求", 400)
            return s.arm(q.get("cid"), q.get("token"))
        if path == "/api/thr":
            command = tuple(int(q[k]) for k in CONTROL_KEYS)
            return s.motion(
                q.get("cid"), int(q["seq"]), int(q["frame"]), command, int(q.get("recovery", "0"))
            )
        if path in ("/flow/start", "/flow/end"):
            return s.flow_action(path == "/flow/start")
        if path in ("/api/mode", "/api/txpwr", "/api/resetstats", "/api/scan", "/api/params"):
            return s.service(path, q)
        if path == "/api/ota_upload":
            # #099 网页一键无线 OTA 固件升级代理（仅锁定且未记录时放行）
            with s.cv:
                if s.flow_block() or s.recording:
                    raise Rejected("请先锁定并确认电机归零后再执行 OTA 升级")
                s.maintenance = True
                s.token = secrets.token_hex(16)
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if not 1024 <= length < OTA_LIMIT_BYTES:
                    raise Rejected(f"固件必须至少 1024 字节且小于 {OTA_LIMIT_BYTES} 字节", 400)
                fw = self.rfile.read(length)
                if len(fw) != length:
                    raise Rejected("上传未完成，已取消升级", 400)
                ok = s.transport.post(
                    "/api/ota",
                    timeout=35.0,
                    data=fw,
                    headers={"Content-Type": "application/octet-stream"},
                )
                if not ok:
                    raise Rejected("机端 OTA 写入未确认", 504)
                return {"ok": 1, "bytes": len(fw), "msg": "OTA 写入成功，飞控正在重启"}
            finally:
                with s.cv:
                    s.maintenance = False
        raise Rejected("没有此操作", 404)

    def dispatch(self):
        try:
            path, q = self.read_request()
            if self.command == "GET":
                self.get(path, q)
            else:
                self.json(200, self.post(path, q))
        except Rejected as e:
            self.json(e.code, {"ok": 0, "err": str(e)})
        except (ValueError, TypeError, KeyError, OverflowError):
            self.json(400, {"ok": 0, "err": "请求或返回格式无效"})
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            return
        except (OSError, HTTPException):
            self.json(504, {"ok": 0, "err": "机端读取超时"})

    do_GET = do_POST = dispatch


class ConsoleServer(ThreadingHTTPServer):
    # Windows SO_REUSEADDR can let two stations bind the very same port.
    allow_reuse_address = False

    def server_bind(self):
        if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
            self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        super().server_bind()


def make_server(port, station):
    server = ConsoleServer(("127.0.0.1", port), Handler)
    server.station = station
    return server


def discover_drone_ip():
    """#080 优先自动探测局域网直连 IP（SCF-IoT-2G），回退默认 AP 192.168.4.1。"""
    candidates = [DRONE_IP]
    for ip in ("192.168.10.21", "192.168.4.1"):
        if ip not in candidates:
            candidates.append(ip)
    for ip in candidates:
        try:
            with urllib.request.urlopen(f"http://{ip}/api/state", timeout=0.6) as r:
                if r.status == 200:
                    return ip
        except Exception:
            pass
    return DRONE_IP


def start_when_connected(station):
    # Serve the local UI while the aircraft is powered off. Do not switch
    # Wi-Fi, flash anything, or create a motion lease on connection.
    global DRONE_IP
    import subprocess
    from air_link import AirLink

    while True:
        found = discover_drone_ip()
        if found != DRONE_IP:
            DRONE_IP = found
            Radio.peer = (DRONE_IP, 14551)
        target = AirLink(DRONE_IP)
        try:
            if target.check():
                break
        except (OSError, subprocess.SubprocessError):
            pass
        time.sleep(2)
    for worker in (radio_loop, telemetry_loop, video_loop):
        threading.Thread(target=worker, args=(station,), daemon=True).start()


def main():
    from recorder import Recorder

    station = Station(DroneHTTP(), Recorder())
    # Bind first. A duplicate invocation must never start a second radio loop.
    with make_server(GCS_PORT, station) as server:
        station.enable_video()
        threading.Thread(target=station.writer, daemon=True).start()
        threading.Thread(target=start_when_connected, args=(station,), daemon=True).start()
        print(f"R7i station http://127.0.0.1:{GCS_PORT}/", flush=True)
        try:
            server.serve_forever()
        finally:
            if station.controller:
                station.stop(station.controller)
            if station.recording:
                station.flow_action(False)
            if station.film:
                station.film.close()


if __name__ == "__main__":
    main()
