"""追加离线敏感性分析，执行 python -B sim/stress_v81.py。"""
if __package__:
    from . import run, v81
else:
    import run
    import v81

import numpy as np
import pandas as pd
from itertools import product

SEEDS = (739, 43, 432, 512, *range(1, 11), 168, 27, 1024, 131, 83)


def manual():
    # 仅把驾驶员输入保持到下一帧，机体和传感器仍由闭环生成。
    log = pd.read_csv(run.ROOT / "records/flight_20270102_174245_1798882965711332900.csv")
    g = log.query("arm == 1 and hov == 1 and fault == 0").drop_duplicates("ms").sort_values("ms")
    t = np.arange(g.ms.iloc[0], g.ms.iloc[-1]+1, 10)
    rows = g.iloc[np.searchsorted(g.ms, t, side="right")-1]
    script = np.zeros((len(t), 7))
    script[:, :4] = rows[["cmdRoll", "cmdPitch", "cmdYaw", "cmdAltCm"]].values * [.001, .001, .001, .01]
    return script


def trials(fly):
    for height, bias in ((.40, 0), (.40, .092), (.30, .092), (.50, .092)):
        script = v81.scenario("terrain")
        script[1100:1400, 6] = height
        for noise in (.05, .065, .08):
            for seed in SEEDS:
                params = dict(azPad=.064 if bias else 0, azAir=bias, baroNoise=noise, seed=seed)
                d = fly(script, **run.GOOD, **params)
                row = dict(height=height, **params, complete=len(d) == len(script))
                if row["complete"]:
                    for stage, measurements in v81.terrain(d).items():
                        row.update({stage+"_"+k: v for k, v in measurements.items()})
                yield row


def controls(fly):
    for name in ("normal", "shift"):
        for seed, bias in product(SEEDS, (0, .092)):
            script = v81.scenario(name)
            params = dict(azPad=.064 if bias else 0, azAir=bias, seed=seed)
            d = fly(script, **run.GOOD, **params)
            row = dict(mode=name, **params, complete=len(d) == len(script))
            if row["complete"]:
                stats = v81.handling(d)
                row.update({k: v for k, v in stats.items() if not isinstance(v, dict)})
                row["heightError"] = (d.z.iloc[800:] - .45).abs().max()
                for metric in ("cruise", "tilt", "peak"):
                    row["diff_"+metric] = max(stats[f][pair][metric] for f in ("before", "after")
                                              for pair in ("AD", "WS"))
                row["rebound"] = max(stats[f][k]["rebound"] for f in ("before", "after") for k in "WASD")
            yield row


if __name__ == "__main__":
    v81.OUT.mkdir(parents=True, exist_ok=True)
    script = manual()
    for baseline in (True, False):
        with run.build(terrain=True, baseline=baseline) as fly:
            d = fly(script, **run.GOOD)
            print("V8.0" if baseline else "V8.1", "实飞输入回放", len(d), "/", len(script),
                  d[["trueR", "trueP", "roll", "pitch"]].abs().max().to_dict(), flush=True)
            if not baseline:
                for path, fn in (("terrain_sweep", trials), ("handling_sweep", controls)):
                    df = pd.DataFrame(fn(fly))
                    df.to_csv(v81.OUT/(path+".csv"), index=False)
                    print(path, "完整运行", int(df.complete.sum()), "/", len(df), flush=True)
