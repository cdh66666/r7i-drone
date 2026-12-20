"""R7i mission-control lab, physically consistent offline model.

This file is intentionally independent from the firmware. It keeps plant
truth, sensor measurements, state estimation and control separate. The former
version applied control acceleration after position integration, which made
the RL result unsuitable for judging the closed loop.

The model is still a reduced horizontal model. It is useful for comparing
observer/controller structures and failure modes. It is not flight evidence.
"""
from __future__ import annotations

from pathlib import Path
import csv
import json
import math
import statistics

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, FFMpegWriter
import numpy as np

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

ROOT = Path(__file__).parent
DT = 0.01
T = 20.0
N = int(T / DT)
CAL_TIME = 2.0
G = 9.81
MISSIONS = ("hover", "circle", "out_return", "dock")


def smoothstep(x: float) -> float:
    x = float(np.clip(x, 0.0, 1.0))
    return x * x * (3.0 - 2.0 * x)


def mission_target(kind: str, t: float) -> np.ndarray:
    if kind == "hover":
        return np.zeros(2)
    if kind == "circle":
        w = 2.0 * math.pi / 10.0
        return np.array([0.25 * math.cos(w * t), 0.25 * math.sin(w * t)])
    if kind in ("out_return", "dock"):
        if t < 5.0:
            s = smoothstep(t / 5.0)
            return np.array([0.55 * s, 0.0])
        if t < 10.0:
            return np.array([0.55, 0.0])
        if t < 15.0:
            s = smoothstep((t - 10.0) / 5.0)
            return np.array([0.55 * (1.0 - s), 0.0])
        return np.zeros(2)
    return np.zeros(2)


def target_velocity(kind: str, t: float) -> np.ndarray:
    h = 1e-3
    return (mission_target(kind, t + h) - mission_target(kind, max(0.0, t - h))) / (h + h)


class Mission:
    def __init__(self, seed: int, kind: str):
        rng = np.random.default_rng(seed)
        self.seed = seed
        self.kind = kind
        self.flow_bias = rng.normal(0.0, 0.0035, 2)
        self.flow_noise = rng.uniform(0.0015, 0.0045)
        self.imu_bias = rng.normal(0.0, 0.025, 2)
        self.imu_noise = rng.uniform(0.015, 0.035)
        self.flow_delay = int(rng.integers(2, 8))
        self.drop = float(rng.uniform(0.0, 0.06))
        self.misalignment = rng.normal(0.0, 0.003, (2, 2))
        self.gust_t = float(rng.uniform(3.0, 14.0))
        self.gust = rng.normal(0.0, 0.055, 2)
        self.gust_len = float(rng.uniform(0.7, 1.5))


def clip_norm(v: np.ndarray, limit: float) -> np.ndarray:
    n = float(np.linalg.norm(v))
    return v * (limit / n) if n > limit and n > 0.0 else v


def rollout(theta, m: Mission, controller: str, trace: bool = False):
    """Run one closed loop with a consistent plant and delayed sensors."""
    kp, kv, flow_alpha, bias_beta, feedforward, max_acc, deadband, motor_tau = theta
    # Baseline and candidate must see the same sensor-noise sequence for a
    # paired comparison. The controller branch changes the estimate, while
    # the external scenario and all random measurement events stay identical.
    rng = np.random.default_rng(m.seed)
    p = np.zeros(2)
    v = np.zeros(2)
    a_act = np.zeros(2)
    last_u = np.zeros(2)
    disturbance_hat = np.zeros(2)
    est_p = np.zeros(2)
    est_v = np.zeros(2)
    flow_bias_hat = np.zeros(2)
    flow_queue = [np.zeros(2) for _ in range(m.flow_delay + 1)]
    valid_queue = [True for _ in range(m.flow_delay + 1)]
    flow_int = np.zeros(2)
    raw_flow_integral = np.zeros(2)
    path = 0.0
    path10 = 0.0
    max_err = 0.0
    level_sq = []
    hf_sq = []
    contact_frames = 0
    hist = []
    last_innovation = np.nan

    for k in range(N):
        t = k * DT
        task_t = max(0.0, t - CAL_TIME)
        target = mission_target(m.kind, task_t)
        target_v = target_velocity(m.kind, task_t) if t >= CAL_TIME else np.zeros(2)

        # Horizontal acceleration is the output of the attitude/thrust loop.
        tau = max(0.025, float(motor_tau))
        a_act += (last_u - a_act) * DT / tau
        gust = m.gust if m.gust_t <= t <= m.gust_t + m.gust_len else np.zeros(2)
        true_acc = a_act + gust - 0.24 * v
        v += true_acc * DT
        p += v * DT
        path += float(np.linalg.norm(v)) * DT
        if t <= 10.0:
            path10 += float(np.linalg.norm(v)) * DT

        flow_meas = v + m.flow_bias + m.misalignment @ a_act
        flow_meas += rng.normal(0.0, m.flow_noise, 2)
        flow_valid = rng.random() >= m.drop
        if not flow_valid:
            flow_meas[:] = np.nan
        imu_meas = true_acc + m.imu_bias + rng.normal(0.0, m.imu_noise, 2)

        flow_queue.append(flow_meas.copy())
        valid_queue.append(flow_valid)
        delayed_flow = flow_queue.pop(0)
        delayed_valid = valid_queue.pop(0)
        if delayed_valid and np.all(np.isfinite(delayed_flow)):
            raw_flow_integral += delayed_flow * DT

        if controller == "baseline":
            if delayed_valid and np.all(np.isfinite(delayed_flow)):
                flow_int += delayed_flow * DT
                est_v += (delayed_flow - est_v) * DT / 0.12
            else:
                est_v *= math.exp(-DT / 0.18)
            est_p = flow_int.copy()
            u = 0.95 * (target - est_p) - 2.0 * est_v
        else:
            v_pred = est_v + (imu_meas - 0.24 * est_v) * DT
            position_velocity = v_pred
            if delayed_valid and np.all(np.isfinite(delayed_flow)):
                # The preflight interval is held at zero command by the
                # environment, so its valid flow samples are a direct bias
                # calibration. After that interval, motion can look quiet in
                # the IMU while velocity is still nonzero, so the bias is
                # deliberately frozen and only updated very slowly.
                stationary = t < CAL_TIME
                innovation = delayed_flow - (v_pred + flow_bias_hat)
                last_innovation = float(np.linalg.norm(innovation))
                if stationary:
                    # During a verified near-zero-velocity interval, the
                    # current flow sample is a direct observation of its
                    # zero point. This converges in about 0.5-1 s and avoids
                    # integrating a constant flow bias into position.
                    bias_rate = max(float(bias_beta), 0.8) * 3.0
                    flow_bias_hat += (
                        bias_rate
                        * DT
                        * np.clip(delayed_flow - flow_bias_hat, -0.06, 0.06)
                    )
                    innovation = delayed_flow - (v_pred + flow_bias_hat)
                est_v = v_pred + float(flow_alpha) * innovation
                position_velocity = delayed_flow - flow_bias_hat
                if not stationary:
                    # Motion intervals update the bias slowly so an actual
                    # external acceleration is not absorbed as sensor error.
                    flow_bias_hat += (
                        float(bias_beta)
                        * 0.05
                        * DT
                        * np.clip(innovation, -0.06, 0.06)
                    )
            else:
                est_v = v_pred
                last_innovation = np.nan
                position_velocity = est_v
            # Position follows the debiased optical-flow velocity whenever a
            # valid frame exists. IMU prediction bridges only the short gaps.
            est_p = est_p + position_velocity * DT
            target_acc = (target_v - est_v) * 0.8
            disturbance_meas = imu_meas - last_u + 0.24 * est_v
            disturbance_hat += (disturbance_meas - disturbance_hat) * DT / 0.20
            u = (
                float(kp) * (target - est_p)
                + float(kv) * (target_v - est_v)
                + float(feedforward) * target_acc
            )

        if t < CAL_TIME:
            # Preflight calibration must not move the plant. The controller
            # starts only after the optical-flow zero point is captured.
            u[:] = 0.0
        elif np.linalg.norm(u) < float(deadband) and np.linalg.norm(est_v) < 0.01:
            u *= 0.35
        u = clip_norm(u, float(max_acc))
        last_u = u

        err = target - p
        max_err = max(max_err, float(np.linalg.norm(err)))
        level_deg = math.degrees(math.atan2(float(np.linalg.norm(a_act)), G))
        level_sq.append(level_deg * level_deg)
        hf_sq.append(float(np.dot(true_acc - a_act, true_acc - a_act)))
        if m.kind == "dock" and t >= 18.0:
            if np.linalg.norm(p) < 0.035 and np.linalg.norm(v) < 0.04:
                contact_frames += 1

        if trace:
            hist.append(
                [
                    t,
                    p[0],
                    p[1],
                    target[0],
                    target[1],
                    est_p[0],
                    est_p[1],
                    v[0],
                    v[1],
                    est_v[0],
                    est_v[1],
                    u[0],
                    u[1],
                    flow_bias_hat[0],
                    flow_bias_hat[1],
                    level_deg,
                    last_innovation,
                    disturbance_hat[0],
                    disturbance_hat[1],
                    raw_flow_integral[0],
                    raw_flow_integral[1],
                ]
            )

    end_error = float(np.linalg.norm(p - mission_target(m.kind, max(0.0, T - CAL_TIME))))
    first10_path = path10
    result = dict(
        cost=float(
            max_err * max_err * 8.0
            + path * 0.04
            + end_error * end_error * 12.0
            + float(np.mean(level_sq)) * 0.0008
        ),
        max_error_mm=max_err * 1000.0,
        path_mm=path * 1000.0,
        end_error_mm=end_error * 1000.0,
        level_rms_deg=math.sqrt(float(np.mean(level_sq))),
        hf_acc_rms=math.sqrt(float(np.mean(hf_sq))),
        contact_frames=contact_frames,
        hover10_path_mm=first10_path * 1000.0,
        trace=np.asarray(hist) if trace else None,
    )
    if m.kind == "dock" and contact_frames < 40:
        result["cost"] += 2.0
    if m.kind == "out_return":
        result["cost"] += 3.0 * end_error
    return result


def evaluate(theta, missions):
    rows = [rollout(theta, m, "candidate") for m in missions]
    # The explicit hover term keeps the optimizer from trading away the
    # primary requirement while improving the long outbound mission.
    hover_rows = [r for r, m in zip(rows, missions) if m.kind == "hover"]
    return (
        statistics.mean(r["cost"] for r in rows)
        + 0.002 * statistics.mean(r["max_error_mm"] for r in rows)
        + 0.0005 * statistics.mean(r["path_mm"] for r in rows)
        + 0.02 * statistics.mean(r["max_error_mm"] for r in hover_rows)
        + 0.004 * statistics.mean(r["hover10_path_mm"] for r in hover_rows)
    )


def cem(seed=20261220):
    rng = np.random.default_rng(seed)
    missions = [Mission(7000 + i, MISSIONS[i % 4]) for i in range(16)]
    mean = np.array([1.15, 2.8, 0.55, 1.0, 0.15, 1.6, 0.008, 0.065])
    std = np.array([0.45, 0.8, 0.2, 0.7, 0.1, 0.35, 0.004, 0.02])
    history = []
    for _ in range(10):
        samples = rng.normal(mean, std, size=(20, len(mean)))
        samples[:, :4] = np.maximum(samples[:, :4], 0.02)
        samples[:, 3] = np.clip(samples[:, 3], 0.05, 4.0)
        samples[:, 4] = np.clip(samples[:, 4], 0.0, 0.6)
        samples[:, 5] = np.clip(samples[:, 5], 0.4, 2.8)
        samples[:, 6] = np.clip(samples[:, 6], 0.0, 0.03)
        samples[:, 7] = np.clip(samples[:, 7], 0.025, 0.16)
        scores = np.array([evaluate(x, missions) for x in samples])
        elite = samples[np.argsort(scores)[:5]]
        mean = 0.65 * mean + 0.35 * elite.mean(0)
        std = np.maximum(0.025, 0.72 * std)
        history.append(float(scores.min()))
    return mean, history


def summarize(rows):
    out = {}
    for label in ("baseline", "rl_candidate"):
        rr = [x for x in rows if x["controller"] == label]
        hover = [x for x in rr if x["mission"] == "hover"]
        ret = [x for x in rr if x["mission"] == "out_return"]
        dock = [x for x in rr if x["mission"] == "dock"]
        out[label] = {
            "all_max_error_p50_mm": float(np.median([x["max_error_mm"] for x in rr])),
            "all_max_error_p95_mm": float(np.percentile([x["max_error_mm"] for x in rr], 95)),
            "all_path_p50_mm": float(np.median([x["path_mm"] for x in rr])),
            "hover_max_error_p50_mm": float(np.median([x["max_error_mm"] for x in hover])),
            "hover_max_error_p95_mm": float(np.percentile([x["max_error_mm"] for x in hover], 95)),
            "hover_10s_path_p50_mm": float(np.median([x["hover10_path_mm"] for x in hover])),
            "hover_pass_5mm": int(sum(x["max_error_mm"] < 5.0 for x in hover)),
            "return_end_p50_mm": float(np.median([x["end_error_mm"] for x in ret])),
            "return_under_50mm": int(sum(x["end_error_mm"] < 50.0 for x in ret)),
            "dock_success": int(sum(x["contact_frames"] >= 40 for x in dock)),
            "level_rms_p50_deg": float(np.median([x["level_rms_deg"] for x in rr])),
            "high_frequency_acc_rms_p50": float(np.median([x["hf_acc_rms"] for x in rr])),
        }
    return out


def main():
    baseline = np.array([1.15, 2.8, 0.55, 0.8, 0.15, 1.6, 0.008, 0.065])
    trained, learning = cem()
    seeds = [9100 + i for i in range(128)]
    rows = []
    for label, controller, theta in (
        ("baseline", "baseline", baseline),
        ("rl_candidate", "candidate", trained),
    ):
        for seed in seeds:
            m = Mission(seed, MISSIONS[seed % len(MISSIONS)])
            r = rollout(theta, m, controller)
            rows.append(
                {
                    "controller": label,
                    "seed": seed,
                    "mission": m.kind,
                    "max_error_mm": r["max_error_mm"],
                    "path_mm": r["path_mm"],
                    "end_error_mm": r["end_error_mm"],
                    "hover10_path_mm": r["hover10_path_mm"] or 0.0,
                    "contact_frames": r["contact_frames"],
                    "level_rms_deg": r["level_rms_deg"],
                    "hf_acc_rms": r["hf_acc_rms"],
                }
            )

    fields = list(rows[0].keys())
    with (ROOT / "rl-mission-results.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fields, lineterminator="\n")
        w.writeheader()
        w.writerows(rows)

    summary = summarize(rows)
    payload = {
        "model": {
            "dt_s": DT,
            "duration_s": T,
            "preflight_calibration_s": CAL_TIME,
            "mass_g": 142.9,
            "plant": "horizontal acceleration with motor/attitude lag, drag and bounded gust",
            "observer": "IMU prediction + delayed optical-flow innovation and slow bias estimate",
            "paired_noise": True,
            "status": "offline simulation only",
        },
        "theta": trained.tolist(),
        "learning": learning,
        "summary": summary,
    }
    (ROOT / "rl-mission-summary.json").write_text(
        json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf-8"
    )

    review_seed = 9101
    base_trace = rollout(baseline, Mission(review_seed, "out_return"), "baseline", trace=True)["trace"]
    cand_trace = rollout(trained, Mission(review_seed, "out_return"), "candidate", trace=True)["trace"]
    fig, ax = plt.subplots(2, 3, figsize=(15, 8), facecolor="#f5f8fb")
    fig.subplots_adjust(left=0.06, right=0.97, bottom=0.10, top=0.84, hspace=0.38, wspace=0.28)
    ink, gray, orange, teal = "#15344c", "#536c80", "#b65a2e", "#007b76"
    fig.text(0.055, 0.94, "R7i 任务闭环仿真 v2", fontsize=22, weight="bold", color=ink)
    fig.text(0.057, 0.895, "同一扰动 · 142.9 g 模型 · 真值 / 估计 / 光流偏置 / 机身水平度", fontsize=11, color=gray)
    for tr, col, label in ((base_trace, orange, "旧结构"), (cand_trace, teal, "候选结构")):
        ax[0, 0].plot(tr[:, 1] * 1000, tr[:, 2] * 1000, color=col, label=f"{label} 真值")
        ax[0, 0].plot(tr[:, 5] * 1000, tr[:, 6] * 1000, color=col, ls="--", alpha=0.65, label=f"{label} 估计")
    ax[0, 0].scatter([0], [0], color=ink, s=25, zorder=5)
    ax[0, 0].set_title("出去再返航轨迹 / mm", loc="left", color=ink)
    ax[0, 0].set_xlabel("X / mm"); ax[0, 0].set_ylabel("Y / mm")
    ax[0, 0].legend(frameon=False, fontsize=8, ncol=2)
    for tr, col, label in ((base_trace, orange, "旧结构"), (cand_trace, teal, "候选结构")):
        ax[0, 1].plot(tr[:, 0], np.hypot(tr[:, 1] - tr[:, 3], tr[:, 2] - tr[:, 4]) * 1000, color=col, label=label)
        ax[0, 2].plot(tr[:, 0], np.hypot(tr[:, 5] - tr[:, 3], tr[:, 6] - tr[:, 4]) * 1000, color=col, label=label)
        ax[1, 0].plot(tr[:, 0], tr[:, 13] * 1000, color=col, label=label)
        ax[1, 1].plot(tr[:, 0], tr[:, 15], color=col, label=label)
    ax[0, 1].set_title("真值跟踪误差 / mm", loc="left", color=ink)
    ax[0, 2].set_title("估计器看到的误差 / mm", loc="left", color=ink)
    ax[1, 0].set_title("光流偏置估计 / mm/s", loc="left", color=ink)
    ax[1, 1].set_title("机身水平倾角 / deg", loc="left", color=ink)
    ax[1, 2].axis("off")
    for a in ax.flat:
        if a is not ax[1, 2]:
            a.grid(color="#e4ebf0")
            a.set_axisbelow(True)
            for s in a.spines.values():
                s.set_visible(False)
            a.legend(frameon=False, fontsize=8)
    fig.savefig(ROOT / "rl-mission-dashboard.png", dpi=160)
    plt.close(fig)

    # Direction/integration audit. This plot makes the former failure mode
    # explicit by putting the task reference, true position, observer
    # estimate, and naïve raw-flow integral on the same axes.
    fig_a, ax_a = plt.subplots(2, 2, figsize=(13, 7), facecolor="#f5f8fb")
    fig_a.subplots_adjust(left=0.07, right=0.97, bottom=0.10, top=0.86, hspace=0.35, wspace=0.24)
    fig_a.text(0.06, 0.94, "光流方向与积分审计", fontsize=21, weight="bold", color=ink)
    fig_a.text(0.062, 0.90, "同一扰动 · 参考 / 真值 / 估计 / 直接累加光流", fontsize=11, color=gray)
    for tr, col, label in ((base_trace, orange, "旧结构"), (cand_trace, teal, "候选结构")):
        ax_a[0, 0].plot(tr[:, 0], tr[:, 3] * 1000, color="#15344c", ls=":", lw=1.6, label="任务参考 X")
        ax_a[0, 0].plot(tr[:, 0], tr[:, 1] * 1000, color=col, lw=2, label=f"{label} 真值 X")
        ax_a[0, 0].plot(tr[:, 0], tr[:, 5] * 1000, color=col, ls="--", label=f"{label} 估计 X")
        ax_a[0, 0].plot(tr[:, 0], tr[:, 19] * 1000, color=col, ls="-.", alpha=0.8, label=f"{label} 光流直积 X")
        ax_a[0, 1].plot(tr[:, 0], tr[:, 4] * 1000, color="#15344c", ls=":", lw=1.6, label="任务参考 Y")
        ax_a[0, 1].plot(tr[:, 0], tr[:, 2] * 1000, color=col, lw=2, label=f"{label} 真值 Y")
        ax_a[0, 1].plot(tr[:, 0], tr[:, 6] * 1000, color=col, ls="--", label=f"{label} 估计 Y")
        ax_a[0, 1].plot(tr[:, 0], tr[:, 20] * 1000, color=col, ls="-.", alpha=0.8, label=f"{label} 光流直积 Y")
        ax_a[1, 0].plot(tr[:, 0], tr[:, 19] * 1000 - tr[:, 1] * 1000, color=col, label=label)
        ax_a[1, 1].plot(tr[:, 0], tr[:, 20] * 1000 - tr[:, 2] * 1000, color=col, label=label)
    ax_a[0, 0].set_title("X 方向位置 / mm", loc="left", color=ink)
    ax_a[0, 1].set_title("Y 方向位置 / mm", loc="left", color=ink)
    ax_a[1, 0].set_title("X 光流直积相对真值 / mm", loc="left", color=ink)
    ax_a[1, 1].set_title("Y 光流直积相对真值 / mm", loc="left", color=ink)
    for a in ax_a.flat:
        a.grid(color="#e4ebf0")
        a.set_axisbelow(True)
        for s in a.spines.values():
            s.set_visible(False)
        a.legend(frameon=False, fontsize=7)
        a.set_xlabel("时间 / s")
    fig_a.savefig(ROOT / "rl-mission-direction-audit.png", dpi=160)
    plt.close(fig_a)

    try:
        fig2, (a0, a1) = plt.subplots(1, 2, figsize=(11, 5), facecolor="#f5f8fb")
        lim = 650
        a0.set_xlim(-lim, lim); a0.set_ylim(-lim, lim); a0.set_aspect("equal")
        a0.grid(color="#e4ebf0"); a0.set_title("轨迹：旧结构 vs 候选结构")
        a0.set_xlabel("X / mm"); a0.set_ylabel("Y / mm")
        max_e = max(
            np.hypot(cand_trace[:, 1] - cand_trace[:, 3], cand_trace[:, 2] - cand_trace[:, 4]).max(),
            np.hypot(base_trace[:, 1] - base_trace[:, 3], base_trace[:, 2] - base_trace[:, 4]).max(),
        ) * 1000.0
        a1.set_xlim(0, T); a1.set_ylim(0, max_e * 1.1)
        a1.grid(color="#e4ebf0"); a1.set_title("真实跟踪误差 / mm"); a1.set_xlabel("时间 / s")
        lb, = a0.plot([], [], color=orange, lw=2, label="旧结构")
        lc, = a0.plot([], [], color=teal, lw=2, label="候选结构")
        eb, = a1.plot([], [], color=orange, lw=2)
        ec, = a1.plot([], [], color=teal, lw=2)
        a0.legend(frameon=False)
        step = 5

        def update(frame):
            n = min((frame + 1) * step, len(base_trace))
            lb.set_data(base_trace[:n, 1] * 1000, base_trace[:n, 2] * 1000)
            lc.set_data(cand_trace[:n, 1] * 1000, cand_trace[:n, 2] * 1000)
            eb.set_data(base_trace[:n, 0], np.hypot(base_trace[:n, 1] - base_trace[:n, 3], base_trace[:n, 2] - base_trace[:n, 4]) * 1000)
            ec.set_data(cand_trace[:n, 0], np.hypot(cand_trace[:n, 1] - cand_trace[:n, 3], cand_trace[:n, 2] - cand_trace[:n, 4]) * 1000)
            return lb, lc, eb, ec

        ani = FuncAnimation(fig2, update, frames=math.ceil(len(base_trace) / step), interval=25, blit=True)
        ani.save(ROOT / "rl-mission-review.mp4", writer=FFMpegWriter(fps=40, bitrate=1800))
        plt.close(fig2)
    except Exception as exc:
        payload["video_error"] = str(exc)
        (ROOT / "rl-mission-summary.json").write_text(
            json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf-8"
        )

    print(json.dumps({"theta": trained.tolist(), "summary": summary}, ensure_ascii=False))


if __name__ == "__main__":
    main()
