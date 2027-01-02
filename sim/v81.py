"""从仓库根目录执行 python -B sim/v81.py，生成双版本物理轨迹及量化结果。"""
import json
import sys

import numpy as np

if __package__:
    from . import run
else:
    import run

OUT = run.ROOT / "records/sysid_v81"
DIRECTIONS = {"W": (0, -1), "A": (-1, 0), "S": (0, 1), "D": (1, 0)}


def scenario(name):
    if name == "terrain":
        script = np.zeros((2400, 7))
        script[:, 3] = .60
        script[800:2100, 1] = -.095
        script[1100:1400, 6] = .40
        script[1600:2000, 6] = .25 * (1 - np.abs(np.arange(-200, 200)) / 200)
        return script
    script = np.zeros((6000, 7))
    script[:, 3] = .45
    for base in (1200, 4000):
        for i, axis in enumerate(DIRECTIONS.values()):
            on = base + 500 * i
            script[on:on+250, :2] = np.array(axis) * (.095 if name == "normal" else .148)
    script[3200:3669, 2] = .68
    return script


def handling(d):
    # 相反方向取绝对幅值之差除以两者均值，速度沿实际机头或机右方向投影。
    def diff(a, b):
        return 200 * abs(a-b) / (a+b)
    results = {}
    for which, base in (("before", 1200), ("after", 4000)):
        axes = {}
        for i, (key, (right, pitch)) in enumerate(DIRECTIONS.items()):
            on = base + 500*i
            off = on + 250
            angle = np.deg2rad(d.yaw.to_numpy())
            x = -pitch*np.cos(angle) - right*np.sin(angle)
            y = -pitch*np.sin(angle) + right*np.cos(angle)
            v = d.vx.to_numpy()*x + d.vy.to_numpy()*y
            a = d.ax.to_numpy()*x + d.ay.to_numpy()*y
            # 按松杆瞬时的机体方向计算后续 2.5 秒位移与最大回退。
            dist = 100 * (x[off]*d.x.to_numpy()[off:off+250] + y[off]*d.y.to_numpy()[off:off+250])
            net = right*(d.trueR.to_numpy()-1.4) + pitch*(d.trueP.to_numpy()-1.)
            rise = a[on:off] - a[on-5:on].mean()
            hits = np.flatnonzero(np.convolve((rise >= .2).astype(int), np.ones(3), "valid") == 3)
            axes[key] = dict(cruise=v[off-100:off].mean(), tilt=net[off-100:off].mean(),
                             peak=net[on:off].max(), start=int(hits[0])*10 if len(hits) else None,
                             stop=dist.max()-dist[0], rebound=np.max(np.maximum.accumulate(dist)-dist))
        for pair in ("AD", "WS"):
            a, b = [axes[k] for k in pair]
            axes[pair] = {k: diff(a[k], b[k]) for k in ("cruise", "tilt", "peak")}
        results[which] = axes
    h = d.iloc[500:1200]
    results.update(tilt=d[["trueR", "trueP"]].abs().values.max(),
                   tiltEst=d[["roll", "pitch"]].abs().values.max(),
                   yaw=d.yaw.iloc[3999]-d.yaw.iloc[3199], takeoff=d.z.iloc[:1200].max(),
                   stdR=h.roll.std(ddof=0), stdP=h.pitch.std(ddof=0), rms=run.spectrum(h.iloc[::2])["peak"])
    return results


def terrain(d):
    def measure(sub):
        return dict(swing=np.ptp(sub.z.to_numpy()), swingEst=np.ptp(sub.zEst.to_numpy()),
                    error=(sub.z-.60).abs().max(), effMin=sub.eff.min(), effMax=sub.eff.max(),
                    spike=sub.eff.diff().abs().max(), terrainMax=sub.terrainEst.max())
    return dict(step=measure(d.iloc[1050:1550]), ramp=measure(d.iloc[1550:2100]))


def simulate(fly, save=None, **options):
    results = {}
    for name in ("normal", "shift", "terrain"):
        script = scenario(name)
        d = fly(script, **(run.GOOD | options))
        if len(d) != len(script) or not np.isfinite(d.values).all():
            raise RuntimeError(f"{name} 异常中止于 {len(d)*.01:.2f} 秒")
        results[name] = terrain(d) if name == "terrain" else handling(d)
        if save:
            d.to_csv(OUT/f"{save}_{name}.csv", index=False, float_format="%.9g")
    return results


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    results = {"base": run.V80}
    for version in sys.argv[1:] or ("v80", "v81"):
        assert version in ("v80", "v81")
        with run.build(terrain=True, baseline=version == "v80") as fly:
            results[version] = simulate(fly, version)
        print(version, json.dumps(results[version], default=float), flush=True)
    if "v80" in results and "v81" in results:
        (OUT/"metrics.json").write_text(json.dumps(results, indent=2, default=float, allow_nan=False)+"\n",
                                        encoding="utf8")
