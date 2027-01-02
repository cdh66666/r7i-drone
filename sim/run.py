"""离线双版本仿真。从仓库根执行 python -B sim/run.py。"""
import _ctypes
import ctypes
import json
from contextlib import contextmanager
from pathlib import Path
import subprocess
import tempfile
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "firmware/r7i_espidf/src"
OUT = ROOT / "records/sysid_v8"
HERE = ROOT / "sim"
VC = r"D:\AI_Workspace\ai-models\vs-build-tools\VC\Auxiliary\Build\vcvars64.bat"
BASE = "27fa000d63739d8956d14ee38d48714c0efbdc8c"
V80 = "9c6b9273202ca35f770d7accf4b48fa2447c70fa"
COLS = ("t x y z vx vy roll pitch rollSp pitchSp m0 m1 m2 m3 "
        "ax ay trueR trueP yaw vxEst vyEst trust zEst p q r").split()
DEFAULT = dict(loss=.133, delay=31.4, tau=27.86, br=60.10, bp=52.83, drag=.70, damping=1.7,
               inertiaR=1, inertiaP=1, timeScale=1, sag=.09, flowNoise=.62, opticalR=1.50,
               opticalP=1.24, opticalDelay=5, torqueR=.95, torqueP=.68, gyroNoise=1.5, seed=739,
               hold=609, shape=2, link=20, att=0, kp=0, kd=0, kin=0, tiltDrag=.2,
               imudelay=1.1, noiseScale=1)
GOOD = dict(loss=0, torqueR=.50, torqueP=.38, flowNoise=.43, noiseScale=.72)


@contextmanager
def build(old=False, edit=None, *, terrain=False, baseline=False):
    """隔离头文件和链接产物，释放动态库之后删除全部中间文件。"""
    with tempfile.TemporaryDirectory(prefix="r7i-sysid-") as path:
        dest = Path(path)
        # 旧复现套件的两个版本均固定到原提交，新场景对比当前基线与工作区。
        rev = (V80 if baseline else None) if terrain else (BASE if old else V80)
        if terrain and baseline:
            # 此次交付从 HEAD 提取，以后提交新版后仍能复算同一组旧轨迹。
            if subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip() == V80:
                rev = "HEAD"
        extra = "terrain tof baro terrainEst trimR trimP eff cmdRoll cmdPitch cmdYaw".split() if terrain else []
        options = DEFAULT | (dict(biasR=1.4, biasP=1., baroNoise=.065, baroHz=16, azPad=0., azAir=0.) if terrain else {})
        for name in ["mounted_frame.h", "cf_ekf.h", "control_filters.h"]:
            content = (subprocess.check_output(["git", "show", f"{rev}:firmware/r7i_espidf/src/{name}"],
                                               cwd=ROOT) if rev else (SRC/name).read_bytes())
            if edit and name == "cf_ekf.h":
                content = edit(content.decode().replace("\r\n", "\n")).encode()
            (dest/name).write_bytes(content)
        libpath = dest/"twin.dll"
        source = HERE/"twin.cpp"
        defines = ("/DR7I_TERRAIN " + ("" if baseline else "/DR7I_V81 ")) if terrain else ""
        command = (f'call "{VC}" >nul && cl /nologo /utf-8 /O2 /std:c++17 /EHsc /LD {defines}'
                   f'/I"{dest}" "{source}" /Fo"{dest}\\twin.obj" /Fe"{libpath}" '
                   f'/link /IMPLIB:"{dest}\\twin.lib"')
        res = subprocess.run(command, cwd=ROOT, shell=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        if res.returncode:
            raise RuntimeError(res.stdout.decode("gbk", errors="replace"))
        lib = ctypes.CDLL(str(libpath))
        lib.fly.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p]
        lib.fly.restype = ctypes.c_int

        def run(script, **opts):
            assert set(opts) <= set(options)
            conf = np.array(list((options | opts).values()), dtype="d")
            steps = np.ascontiguousarray(script, dtype="d")
            assert steps.ndim == 2 and steps.shape[1] == (7 if terrain else 6)
            out = np.zeros((len(steps), len(COLS + extra)))
            n = lib.fly(conf.ctypes.data, steps.ctypes.data, len(steps), out.ctypes.data)
            return pd.DataFrame(out[:n], columns=COLS + extra)
        try:
            yield run
        finally:
            _ctypes.FreeLibrary(lib._handle)


def standard(stick=.095, wind=.85):
    scenario = np.zeros((3200, 6))
    scenario[:, 3] = .45
    for i, direction in enumerate(((0, -1), (1, 0), (0, 1), (-1, 0))):
        scenario[1000+i*400:1200+i*400, :2] = np.array(direction)*stick
    scenario[2600:2660, 4] = wind
    return scenario


def recorded():
    file = ROOT/"records/flight_20270102_163930_1798879170039036900.csv"
    g = pd.read_csv(file)
    flight = g.query("arm == 1 and hov == 1 and fault == 0").drop_duplicates("ms")
    start = flight.ms.iloc[0]
    time = np.arange(start, g.ms.max()+11, 10)
    rows = flight.iloc[np.searchsorted(flight.ms, time, side="right")-1]
    cmd = np.zeros((len(rows), 6))
    cmd[:, :4] = rows[["cmdRoll", "cmdPitch", "cmdYaw", "cmdAltCm"]].values*[.001, .001, .001, .01]
    air = g.query("arm == 1 and hov == 1 and altEst >= 180 and fault == 0")
    b = pd.read_csv(ROOT/"records/bb_v73_163930.csv")
    bb = b.query("arm == 1 and hov == 1 and altEst >= 180 and fault == 0")
    return cmd, air, bb, start


def spectrum(d):
    p = np.abs(np.fft.rfft(d.roll.values-d.roll.mean()))**2*2/len(d)**2
    freq = np.fft.rfftfreq(len(d), .02)
    band = (freq >= 2.2) & (freq <= 2.8)
    return dict(hz=freq[band][p[band].argmax()], peak=np.sqrt(p[band].sum()))


def lag(d, key):
    s, a = d[key+"Sp"].values, d[key].values
    n = len(s)-14
    return int(np.argmax([np.corrcoef(s[:n], a[i:i+n])[0, 1] for i in range(15)]))*20


def replay(data, air, bb, start):
    def align(frame):
        ms = frame.ms.values-start
        return data.iloc[np.round(ms*.1).astype(int)]
    neutral = air[["cmdRoll", "cmdPitch", "cmdYaw"]].eq(0).all(axis=1)
    subset = align(air[neutral])
    moving = align(air[~neutral])
    first = align(bb[(bb.ms>=104610)&(bb.ms<112490)])
    aligned = align(bb)
    return dict(r=subset.roll.std(ddof=0), p=subset.pitch.std(ddof=0),
                rlag=lag(aligned, "roll"), plag=lag(aligned, "pitch"),
                speed=np.median(np.hypot(moving.vxEst, moving.vyEst)),
                bias=first.m0.mean()-first[["m1","m2","m3"]].values.mean(),
                **spectrum(aligned))


def score(data):
    if len(data) < 3200:
        return dict(stable=0, duration=len(data)*.01)
    hover = data.iloc[400:1000]
    cruise, start, stop, v10, back, rebound = [], [], [], [], [], []
    for i, (axis, sign) in enumerate(zip("xyxy", [1, 1, -1, -1])):
        on = 1000+400*i
        off = on+200
        v = sign*data["v"+axis].values
        a = sign*data["a"+axis].values
        x = sign*data[axis].values
        cruise.extend(v[off-50:off])
        inc = a[on:off]-a[on-5:on].mean()
        hits = np.flatnonzero(np.convolve((inc >= .2).astype(int), np.ones(3), "valid")==3)
        start.append(int(hits[0])*10 if len(hits) else 2000)
        hits = np.flatnonzero(v[on:off]-v[on-5:on].mean() >= .06)
        v10.append(int(hits[0])*10 if len(hits) else 2000)
        stop.append(100*(x[off:off+200].max()-x[off]))
        rebound.append(100*(x[off:off+200].max()-x[off+199]))
        back.append(-v[off:off+200].min())
    return dict(stable=1, r=hover.roll.std(ddof=0), p=hover.pitch.std(ddof=0),
                tr=hover.trueR.std(ddof=0), tp=hover.trueP.std(ddof=0),
                cruise=np.median(cruise), start=np.median(start), v06=np.median(v10),
                stop=max(stop), back=max(back), rebound=max(rebound),
                gust=100*(data.y.iloc[2600:]-data.y.iloc[2600]).abs().max(),
                tilt=data[["trueR","trueP"]].abs().values.max(), **spectrum(hover.iloc[::2]))


def cases():
    # 128 组独立随机抽样，外加 16 组端点组合。每一对使用完全相同的噪声和风历程。
    rng = np.random.default_rng(80270102)
    u = rng.uniform
    for idx in range(144):
        loss, delay, jr, jp = u(0, .15), u(.6, 1.4), u(.7, 1.3), u(.7, 1.3)
        noise = u(1, 2)
        if idx >= 128:
            loss, delay = (.15 if idx & 1 else 0), (1.4 if idx & 2 else .6)
            jr, jp, noise = (1.3 if idx & 4 else .7), (1.3 if idx & 8 else .7), 2
        yield dict(case=idx, loss=loss, timeScale=delay, inertiaR=jr, inertiaP=jp, sag=u(.06,.35),
                   wind=u(.4,1.35)*rng.choice([-1,1]), cross=u(-.45,.45), drag=u(.2,.75),
                   flowNoise=.62*noise, seed=int(rng.integers(0, 2**31)), height=u(.40,.78),
                   torqueR=u(.75,1.35), torqueP=u(.5,1.0))


def sweep(run, version):
    def evaluate(opts):
        params = {k:v for k,v in opts.items() if k in DEFAULT}
        script = standard(wind=opts["wind"])
        script[:,3] = opts["height"]
        script[2700:2800,5] = opts["cross"]
        data = run(script, **params)
        result = score(data)
        return dict(version=version, **opts, **result)
    with ThreadPoolExecutor(4) as pool:
        return pd.DataFrame(pool.map(evaluate, cases()))


def aggregate(frame):
    ok = frame[frame.stable == 1]
    metrics = ["r", "p", "cruise", "stop", "start", "v06", "back", "rebound", "gust", "peak", "tilt"]
    return dict(n=len(frame), stable=len(ok), **ok[metrics].median().to_dict(),
                p95=ok[metrics].quantile(.95).to_dict(), maxTilt=ok.tilt.max())


def main():
    OUT.mkdir(exist_ok=True)
    ident = json.loads((HERE/"identification.json").read_text(encoding="utf8"))
    real = ident["real"]
    script, air, bb, start = recorded()
    results = dict(real=real, base=BASE, nominal=DEFAULT, good=GOOD)
    trials, studies = [], []
    for number in ("73", "80"):
        version = "v"+number
        with build(old=number == "73") as run:
            raw = run(script)
            if len(raw) != len(script):
                raise RuntimeError(f"{version} 历史指令仿真中止在 {len(raw)/100} 秒")
            result = replay(raw, air, bb, start)
            results["replay"+number] = result
            print(version, "历史指令复现", result)
            if number == "73":
                # 约等于允许一格时延误差。峰带幅值单列，不由峰位门禁代替。
                tolerance = dict(r=.20, p=.20, rlag=20, plag=20, hz=.25, bias=5, speed=.05)
                errors = [k for k, v in tolerance.items() if abs(result[k]-real[k]) > v]
                if errors:
                    raise RuntimeError("超出复现容差 " + ", ".join(errors))
            for condition, params in (("damaged",{}), ("good",GOOD)):
                d = run(standard(), **params)
                faster = score(run(standard(.148), **params))
                stats = score(d)
                if not stats["stable"] or not faster["stable"]:
                    raise RuntimeError("标准机动未完成")
                stats.update(shift=faster["cruise"], shiftStop=faster["stop"], shiftStart=faster["start"])
                key = version if condition == "damaged" else "good"+number
                results[key] = stats
                d.to_csv(OUT/f"{version}_{condition}.csv", index=False, float_format="%.9g")
                for alt in (.45, .60, .75):
                    inputs = standard()
                    inputs[:,3] = alt
                    studies.append(dict(version=version, name="断角桨" if not params else "好桨",
                                        height=alt, **score(run(inputs, **params))))
            experiments = [
                ("仅去除桨效不均", dict(loss=0)), ("仅去除有色力矩", dict(torqueR=0, torqueP=0)),
                ("仅去除光流加性噪声", dict(flowNoise=0)), ("低阻力", dict(drag=.2)),
                ("快电机长纯延迟", dict(tau=17, delay=45, inertiaR=.7, inertiaP=.7, loss=0)),
                ("慢电机短纯延迟", dict(tau=39, delay=19, inertiaR=1.3, inertiaP=1.3)),
                ("最慢执行与大惯量", dict(timeScale=1.4, inertiaR=1.3, inertiaP=1.3)),
                ("最慢执行与小惯量", dict(timeScale=1.4, inertiaR=.7, inertiaP=.7)),
            ]
            if number == "73":
                experiments.append(("光流与旧补偿完全对齐", dict(opticalDelay=19, opticalR=1.25, opticalP=1.25)))
            for name, options in experiments:
                studies.append(dict(version=version, name=name, height=.45, **score(run(standard(), **options))))
            for name, params in (("断角桨长悬停", {}), ("好桨长悬停", GOOD)):
                h = run(np.tile(standard()[:1000], (5,1)), **params).iloc[1000:]
                if len(h) != 4000:
                    raise RuntimeError("长悬停未完成")
                studies.append(dict(version=version, name=name, height=.45, stable=1, r=h.roll.std(ddof=0),
                                    p=h.pitch.std(ddof=0), tr=h.trueR.std(ddof=0), tp=h.trueP.std(ddof=0),
                                    **spectrum(h.iloc[::2])))
            trials.append(sweep(run, version))
            results["mc"+number] = aggregate(trials[-1])
            print(version, "稳定组数", results["mc"+number]["stable"], flush=True)
    # 只在临时目录编译单项消融，生产版本与基线轨迹始终来自未修改的相应头文件。
    for name, before, after in [
        ("恢复旧去旋延时", "? 5000 : 18000", "? 18000 : 18000"),
        ("恢复旧去旋系数", "? 1.48f : OMEGA_FACTOR", "? 1.25f : OMEGA_FACTOR"),
        ("去掉手飞边沿前馈", "(pilot ? 4.5f : 7.f)", "0.f"),
        ("去掉制动点预测", ".335f * w_pos", "0.f"),
        ("去掉阵风增益", "manual_ + calm * gust", "manual_"),
    ]:
        def edit(src):
            if src.count(before) != 1:
                raise ValueError("消融与源码不匹配 " + name)
            return src.replace(before, after)
        with build(edit=edit) as run:
            studies.append(dict(version="v80", name=name, height=.45, **score(run(standard()))))
    pd.concat(trials, ignore_index=True).to_csv(HERE/"monte_carlo.csv", index=False)
    pd.DataFrame(studies).to_csv(HERE/"ablation.csv", index=False, encoding="utf-8-sig")
    (HERE/"results.json").write_text(json.dumps(results, ensure_ascii=False, indent=2, allow_nan=False)+"\n",
                                     encoding="utf8")


if __name__ == "__main__":
    main()
