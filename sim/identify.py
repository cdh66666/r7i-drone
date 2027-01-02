"""仅用五份本地记录辨识。仓库根目录运行 python -B sim/identify.py。"""
import json
from pathlib import Path

import numpy as np
import pandas as pd
from scipy import signal
from scipy.optimize import least_squares


ROOT = Path(__file__).resolve().parents[1]
FILES = {
    "bb": "bb_v73_163930.csv",
    "v73": "flight_20270102_163930_1798879170039036900.csv",
    "v72": "flight_20270102_162911_1798878551185623700.csv",
    "v51": "flight_20270101_201242_1798805562936567000.csv",
    "early": "flight_20270101_101035_1798769435603775400.csv",
}
MOTORS = ["m0", "m1", "m2", "m3"]
STICKS = ["cmdRoll", "cmdPitch", "cmdYaw"]
PARAMS = ["b_roll", "b_pitch", "tau_ms", "delay_ms", "d_roll", "d_pitch"]


def load(key):
    d = pd.read_csv(ROOT / "records" / FILES[key], encoding="utf-8-sig")
    if d.boot.nunique() != 1 or not d.ms.is_monotonic_increasing:
        raise ValueError("跨启动或时间倒序，需先拆分 " + FILES[key])
    a, b, c, e = (d[k] for k in MOTORS)
    # 混控逆变换后再转至实际机身坐标，右倾和抬头为正。
    d["ur"], d["up"] = (a - b + c - e) / 4, (a + b - c - e) / 4
    d["uy"] = (-a + b + c - e) / 4
    d["dc"] = a - (b + c + e) / 3
    if key == "bb":
        d["gr"], d["gp"] = -d.gyMdps / 1000, -d.gxMdps / 1000
    else:
        d["neutral"] = d[STICKS].eq(0).all(axis=1)
        d["speed"] = np.hypot(d.vx, d.vy)
    return d


def airborne(d, mm=300):
    return d[d.arm.eq(1) & d.hov.eq(1) & d.fault.eq(0) & d.altEst.ge(mm)
             & d[MOTORS].gt(0).all(axis=1)]


def bounds(d):
    return dict(n=len(d), first=int(d.ms.iloc[0]), last=int(d.ms.iloc[-1]))


def spectrum(roll):
    # 单边谱功率，目标带不含直流和奈奎斯特端点。
    f = np.fft.rfftfreq(len(roll), .02)
    p = 2 * abs(np.fft.rfft(roll - np.mean(roll)))**2 / len(roll)**2
    band = (f >= 2.2) & (f <= 2.8)
    return dict(hz=f[band][np.argmax(p[band])], peak=np.sqrt(p[band].sum()))


def lag(d, key):
    # 各候选都用相同长度的设定点，避免机尾大幅倾斜造成变长窗口偏置。
    angle, sp = d[key].to_numpy(), d[key + "Sp"].to_numpy()
    n = len(angle) - 14
    corr = [np.corrcoef(sp[:n], angle[i:i+n])[0, 1] for i in range(15)]
    return int(np.argmax(corr)) * 20


def compare(bb, ground, first):
    zero = ground[ground.neutral]
    return dict(r=zero.roll.std(ddof=0), p=zero.pitch.std(ddof=0),
                rlag=lag(bb, "roll"), plag=lag(bb, "pitch"),
                bias=first.dc.mean(), speed=ground.loc[~ground.neutral, "speed"].median(),
                **spectrum(bb.roll.to_numpy()))


def baseline(d):
    zero = d[d.neutral]
    return dict(**bounds(d), neutral=len(zero), r=d.roll.std(ddof=0), p=d.pitch.std(ddof=0),
                neutral_r=zero.roll.std(ddof=0), neutral_p=zero.pitch.std(ddof=0),
                motors=zero[MOTORS].mean().tolist(), neutral_bias=zero.dc.mean(),
                first_bias=zero[zero.ms < d.ms[~d.neutral].min()].dc.mean()
                if (~d.neutral).any() else zero.dc.mean(),
                battery_mv=d.batMv.median(), imu_hz=d.imuHz.median())


def launch_steps(d):
    # 使用所有前 200 毫秒无平移、后 500 毫秒持续平移的记录，保留原始方向切换。
    rows = []
    moving = d[["cmdRoll", "cmdPitch"]].ne(0).any(axis=1)
    for i in np.flatnonzero(moving & ~moving.shift(fill_value=False)):
        r = d.iloc[i]
        rel = d.ms - r.ms
        if (moving[rel.between(-200, -1)].any() or not moving[rel.between(0, 500)].all()
                or rel.iloc[-1] < 500 or rel.iloc[0] > -200):
            continue
        direction = complex(-r.cmdPitch, r.cmdRoll) * np.exp(1j * np.radians(r.yaw))
        v = ((d.vx + 1j * d.vy) * abs(direction) / direction).to_numpy().real
        rows.append(dict(ms=int(r.ms), velocity=np.interp([0, 100, 200, 300, 500], rel, v).tolist()))
    return rows


def measured_response(d, fs=50):
    # 固定 4 秒汉宁窗，50% 重叠，线性去趋势。地面遥测依真实毫秒插值。
    ms = np.arange(d.ms.iloc[0], d.ms.iloc[-1] + .1, 1000 / fs)
    kw = dict(fs=fs, nperseg=4 * fs, detrend="linear")
    results = []
    for col, key in zip(["ur", "up"], ["roll", "pitch"]):
        u, a, sp = [np.interp(ms, d.ms, d[k]) for k in (col, key, key + "Sp")]
        f, uu = signal.welch(u, **kw)
        _, aa = signal.welch(a, **kw)
        _, ss = signal.welch(sp, **kw)
        _, ua = signal.csd(u, a, **kw)
        _, sa = signal.csd(sp, a, **kw)
        _, su = signal.csd(sp, u, **kw)
        s2 = (2j * np.pi * f)**2
        results.append((f, s2 * ua / uu, abs(ua)**2 / (uu * aa), uu,
                        s2 * sa / su, abs(sa)**2 / (ss * aa), sa / ss))
    return results


def response(f, pars, axis):
    b, tau, delay, damping = pars[axis], pars[2] * .001, pars[3] * .001, pars[axis+4]
    s = 2j * np.pi * f
    return b * np.exp(-s * delay) * s / ((1 + s * tau) * (s + damping))


def fit(data, lo=2.2, hi=3.5, use_target=False, regularize=True):
    def error(x):
        res = []
        for i, (f, h, coh, uu, aux, aux_coh, _) in enumerate(data):
            if use_target:
                h, coh = aux, aux_coh
            select = (f >= lo) & (f <= hi)
            weight = coh[select] * np.sqrt(uu[select] / np.max(uu[select]))
            delta = (response(f[select], x, i) - h[select]) * weight
            res.extend(delta.real)
            res.extend(delta.imag)
        if regularize:
            res.extend([.6 * (x[2] - 32), 2 * (x[4] - 2), 2 * (x[5] - 2)])
        return res

    result = least_squares(error, [60, 55, 32, 20, 2, 2], loss="soft_l1", f_scale=4,
                           bounds=([5, 5, 1, 0, 0, 0], [230, 230, 120, 70, 25, 25]))
    if not result.success:
        raise RuntimeError("拟合未收敛")
    return result.x


def response_table(data, pars):
    table = {}
    for i, name in enumerate(["roll", "pitch"]):
        f, h, coh, _, _, _, tracking = data[i]
        rows = []
        for k in np.flatnonzero(np.isin(f, [2.25, 2.5, 2.75, 3, 3.25, 3.5, 4, 5, 6, 7, 8])):
            pred = response(f[k], pars, i)
            rows.append(dict(hz=f[k], gain=abs(h[k]), phase=np.angle(h[k], deg=True), coh=coh[k],
                             model_gain=abs(pred), model_phase=np.angle(pred, deg=True),
                             tracking_gain=abs(tracking[k]), tracking_phase=np.angle(tracking[k], deg=True)))
        table[name] = rows
    return table


def validation(data, train):
    errors = []
    for i, (f, h, *_) in enumerate(data):
        band = (f >= 2.2) & (f <= 3.5)
        e = response(f[band], train, i) - h[band]
        errors.append(np.linalg.norm(e) / np.linalg.norm(h[band]))
    return errors


def coupling(d, pars):
    # 自由刚体若引入表观回复力矩与交叉耦合，检查是否能稳定减少残差。
    s = 2j * np.pi * np.fft.rfftfreq(len(d), .02)
    window = np.hanning(len(d))
    def spec(key):
        return np.fft.rfft((d[key].to_numpy() - d[key].mean()) * window)
    u, a = [spec("ur"), spec("up")], [spec("roll"), spec("pitch")]
    filt = np.exp(-s * pars[3] * .001) / (1 + s * pars[2] * .001)
    band = (s.imag >= 2.2 * 2 * np.pi) & (s.imag <= 3.5 * 2 * np.pi)
    out = []
    for i in range(2):
        h = filt * pars[i]
        r = ((s**2 + pars[4+i] * s) * a[i] - h * u[i])[band]
        x = np.array([-a[i], h * u[1-i], h * spec("uy")])[:, band].T
        coeff = np.linalg.lstsq(np.vstack([x.real, x.imag]), np.r_[r.real, r.imag], rcond=None)[0]
        out.append(dict(k=coeff[0], cross=coeff[1], yaw=coeff[2],
                        remaining=np.linalg.norm(r - x @ coeff) / np.linalg.norm(r)))
    return out


def disturbances(d, pars):
    # 使用原始角速度而非姿态差分，频域求导后截去两端各半秒，限制高频泄漏。
    s = 2j * np.pi * np.fft.rfftfreq(len(d), .02)
    out = {}
    filt = signal.butter(4, 10, fs=50, output="sos")
    for i, k in enumerate("rp"):
        obs = (s + pars[4+i]) * np.fft.rfft(d["g" + k])
        pred = np.exp(-s * pars[3] * .001) * pars[i] * np.fft.rfft(d["u" + k]) / (1 + s * pars[2] * .001)
        r = obs - pred
        r[0] = 0
        residual = signal.sosfiltfilt(filt, np.fft.irfft(r, n=len(d)))[25:-25]
        f, power = signal.welch(residual, fs=50, detrend="linear", nperseg=200)
        out[k] = {f"{lo}-{hi}": np.sqrt(.25 * power[(f >= lo) & (f < hi)].sum())
                  for lo, hi in [(.5, 2), (2, 4), (4, 8), (2.2, 2.8)]}
    return out


def sensors(d):
    noise = {}
    for k in ["axMg", "ayMg", "azMg", "gr", "gp", "fdx", "fdy", "ur", "up", "roll", "pitch"]:
        f, p = signal.welch(d[k].to_numpy(dtype=float), fs=50, detrend="linear", nperseg=200)
        noise[k] = dict(wide=np.sqrt(.25 * p[f >= 10].sum()),
                        narrow=np.sqrt(.25 * p[(f >= 2.2) & (f <= 2.8)].sum()),
                        peak_hz=f[np.argmax(p * (f >= 2))])

    # 去除平移的主要低频分量。估计的是旋转计数相对陀螺的延迟，包含曝光中心。
    filt = signal.butter(3, [2, 8], btype="bandpass", fs=50, output="sos")
    flow = {}
    for k, raw in zip(["fdx", "fdy"], [d.gr, d.gp]):
        angle = -np.radians(raw.to_numpy() - raw.median()) * .01 * 30 / np.radians(4.2)
        g = signal.sosfiltfilt(filt, angle)
        y = signal.sosfiltfilt(filt, d[k].to_numpy(dtype=float))
        def regress(delay):
            x = np.interp(d.ms - delay, d.ms, g)
            gain = x @ y / (x @ x)
            return np.std(y - gain*x), delay, gain, np.corrcoef(x, y)[0, 1]
        err, lag_ms, scale, corr = min(regress(t) for t in range(-50, 100))
        flow[k] = dict(error=err, lag_ms=lag_ms, scale=scale, corr=corr)
    return dict(noise=noise, flow=flow)


def idle_noise(raw):
    idle = raw[raw.arm.eq(1) & raw[MOTORS].eq(0).all(axis=1)]
    keys = ["axMg", "ayMg", "azMg", "gxMdps", "gyMdps", "gzMdps"]
    return dict(**bounds(idle), mean=idle[keys].mean().to_dict(),
                std=idle[keys].std(ddof=0).to_dict())


def drag(d, lag_ms):
    # 机体小角度推力平移模型。先在世界系积分，再按窗口平均航向转回机体系去偏。
    t = np.arange(d.ms.iloc[0] * .001, d.ms.iloc[-1] * .001, .02)
    def interp(k, shift=0):
        return np.interp(t + shift * .001, d.ms.to_numpy() * .001, d[k])
    yaw = np.radians(interp("yaw"))
    ax = -9.81 * np.radians(interp("pitch"))
    ay = 9.81 * np.radians(interp("roll"))
    accel = (ax + 1j * ay) * np.exp(1j * yaw)
    speed = interp("vx", lag_ms) + 1j * interp("vy", lag_ms)
    n = 25
    def avg(x):
        return np.convolve(x, np.r_[.5, np.ones(n-1), .5] / n, "valid")
    measured = (speed[n:] - speed[:-n]) / .5
    frame = np.exp(-1j * avg(np.unwrap(yaw)))
    diff = np.c_[avg(accel) - measured, avg(speed)] * frame[:, None]
    group = np.floor(t[:-n] / 4)
    ok = (avg(abs(np.gradient(np.unwrap(yaw), .02))) < .2) & (avg(abs(interp("yawIn"))) < 40)
    rows = []
    for i in np.unique(group):
        block = diff[(group == i) & ok]
        if len(block) > 50:
            rows.append(block - block.mean(axis=0))
    error, speed = np.vstack(rows).T
    return (np.vdot(speed, error) / np.vdot(speed, speed)).real


def force_drag(d, ground):
    # 第二种估计直接看沿机体水平轴的比力。过滤角速率过大的转向段，避免混入离心项。
    yaw = np.radians(d.yaw.to_numpy())
    vx, vy = [np.interp(d.ms, ground.ms, ground[k]) for k in ["vx", "vy"]]
    right = vy * np.cos(yaw) - vx * np.sin(yaw)
    forward = vx * np.cos(yaw) + vy * np.sin(yaw)
    low = signal.butter(3, 1.5, fs=50, output="sos")
    group = d.ms.to_numpy() // 5000
    quiet = abs(d.gzMdps.to_numpy()) < 10000
    estimates = {}
    for v, k in [(right, "axMg"), (forward, "ayMg")]:
        series = np.column_stack([v, d[k].to_numpy() * 9.81e-3])
        filtered = signal.sosfiltfilt(low, series, axis=0)
        samples = []
        for index in np.unique(group):
            block = filtered[(group == index) & quiet]
            if len(block) > 50:
                samples.append(block - block.mean(axis=0))
        speed, force = np.vstack(samples).T
        estimates[k] = dict(drag=(speed @ force) / (speed @ speed),
                            corr=np.corrcoef(speed, force)[0, 1])
    return estimates


def summarize():
    raw = load("bb")
    full = {key: load(key) for key in FILES if key != "bb"}
    station = {k: d.drop_duplicates("ms", keep="first").copy() for k, d in full.items()}
    bb, ground = airborne(raw, 180), airborne(station["v73"], 180)
    if bb.boot.iloc[0] != ground.boot.iloc[0] or bb.ms.diff().dropna().sub(20).abs().max() > 1:
        raise ValueError("时基不连续或两份实飞记录不匹配")
    air = {key: airborne(frame) for key, frame in station.items()}
    core = airborne(raw)
    # 仅辨识段排除最后一次强非线性扰动，整段对照仍保留。
    valid = core[core.ms < 176000]
    # 首次偏航发生在两个地面快照之间，保守取已知零杆末帧之前的机载样本。
    last_zero = np.flatnonzero(~air["v73"].neutral)[0] - 1
    first = valid[valid.ms <= air["v73"].ms.iloc[last_zero]]
    later = valid[valid.ms.between(130770, 141790)]
    early, late = valid[valid.ms < 141000], valid[valid.ms >= 141000]
    data, train, test = map(measured_response, [valid, early, late])
    fit_all, fit_early, fit_late = map(fit, [data, train, test])
    models = dict(unregularized=fit(data, regularize=False), wider=fit(data, hi=8),
                  by_target=fit(data, use_target=True), first_half=fit_early, second_half=fit_late)
    for key in air:
        models[key] = fit(measured_response(air[key], 50 if key in ("v73", "v72") else 32))
    stations = {}
    for key, frame in air.items():
        statistics = baseline(frame)
        trimmed = frame[frame.ms < frame.ms.max()-1200]
        statistics["drag_by_ms"] = {str(t): drag(trimmed, t) for t in [0, 20, 40, 60]}
        stations[key] = statistics
    ratio = 1 - first.dc.mean()/first.m0.mean()
    good = air["v51"]
    good_ratio = 1 - good.dc.mean()/good.m0.mean()
    ms = np.arange(ground.ms.iloc[0], ground.ms.iloc[-1] + .1, 20)
    def quantiles(frame, keys):
        return {k: frame[k].quantile([.5, .95, 1]).tolist() for k in keys}
    # 原始 180 毫米口径计入同一时刻的遥测与停止事件，仅用于匹配历史统计。
    historical = airborne(full["v73"], 180)
    return dict(
        real=compare(bb, historical, first), fit=dict(zip(PARAMS, fit_all)),
        files=FILES, raw=bounds(raw), air=bounds(bb), core=bounds(core), valid=bounds(valid),
        ground=baseline(historical), deduplicated=baseline(ground),
        first=dict(**bounds(first), motors=first[MOTORS].mean().tolist()),
        hover_windows=[baseline(air["v73"][air["v73"].ms.between(a, b)])
                       for a, b in [(104619, 112476), (130746, 141799)]],
        real_300=compare(core, air["v73"], first),
        ground_fft_naive=spectrum(historical.roll.to_numpy()),
        ground_fft_300_naive=spectrum(air["v73"].roll.to_numpy()),
        ground_fft_resampled=spectrum(np.interp(ms, ground.ms, ground.roll)),
        speed=quantiles(ground[~ground.neutral], ["speed"]),
        translation=quantiles(ground[ground[STICKS[:2]].ne(0).any(axis=1)], ["speed"]),
        steps=launch_steps(ground), stations=stations,
        force_drag=force_drag(valid, ground),
        m0=dict(linear=1-ratio, quadratic=1-ratio**2, normalized=1-(ratio/good_ratio)**2,
                full_bias=bb.dc.mean(), valid_max=valid[MOTORS].max().tolist(),
                saturated=int(bb[MOTORS].ge(980).any(axis=1).sum())),
        models={name: dict(zip(PARAMS, model)) for name, model in models.items()},
        validation=dict(early_to_late=validation(test, fit_early), late_to_early=validation(train, fit_late)),
        response=response_table(data, fit_all),
        coupling={k: coupling(d, fit_all) for k, d in zip(["full", "early", "late"], [valid, early, late])},
        residual={k: disturbances(d, fit_all) for k, d in zip(["full", "first", "later"], [valid, first, later])},
        idle=idle_noise(raw), **sensors(valid),
        link=dict(period=(valid.ms.iloc[-1] - valid.ms.iloc[0]) /
                  (valid.cmdFrame.iloc[-1] - valid.cmdFrame.iloc[0]),
                  **quantiles(valid, ["imuAge", "flowAge", "tofAge", "cmdAgeMs", "dtUs", "execUs"]),
                  **quantiles(air["v73"], ["uiAgeMs", "ackDelayMs", "rttMs", "imuHz",
                                           "imuReadUs", "controllerUs", "outputUs", "mixUs"])))


if __name__ == "__main__":
    result = summarize()
    path = Path(__file__).with_name("identification.json")
    path.write_text(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")
    print("实飞对照", result["real"])
    print("闭环局部辨识", result["fit"])
    print("保存至", path)
