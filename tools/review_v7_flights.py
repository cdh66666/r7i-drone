"""只读取项目内四份历史遥测。运行 python tools/review_v7_flights.py，依赖 numpy 和 pandas。"""

from pathlib import Path

import numpy as np
import pandas as pd


RECORDS = Path(__file__).resolve().parents[1] / "records"
FILES = (
    "flight_20270101_101035_1798769435603775400.csv",
    "flight_20270101_201242_1798805562936567000.csv",
    "flight_20270102_142403_1798871043276582300.csv",
    "flight_20270102_151143_1798873903244662500.csv",
)
MOTORS = ["m0", "m1", "m2", "m3"]
TIMES = ["imuReadUs", "controllerUs", "outputUs"]
STICKS = ["cmdRoll", "cmdPitch", "cmdYaw"]


def span(rows):
    return f"行 {rows.index[0]}–{rows.index[-1]}，n={len(rows)}"


def timing(name, rows):
    if rows.empty:
        print(f"  {name}无样本")
        return
    # 逐条相加再统计。各字段峰值未必同帧，不能直接累加。
    total = rows[TIMES].sum(axis=1)
    peak = " / ".join(f"{rows[k].max():g}(行{rows[k].idxmax()})" for k in TIMES)
    med = " / ".join(f"{v:g}" for v in rows[TIMES].median())
    print(f"  {name} {span(rows)}，imuHz 中位 {rows.imuHz.median():.2f}，读/控/出中位 {med} us")
    print(f"    峰值 {peak} us，合计最小/中位 {total.min():g}/{total.median():g} us，"
          f"超 896 Hz 周期 {(total > 1e6 / 896).mean():.2%}")


def tracking(name, rows):
    sd = rows[["roll", "pitch", "errR", "errP"]].std(ddof=0)
    max_r = rows.errR.abs()
    print(f"  {name} {span(rows)}，横滚/俯仰标准差 {sd.roll:.3f}/{sd.pitch:.3f}°，"
          f"跟踪误差标准差 {sd.errR:.3f}/{sd.errP:.3f}°，"
          f"最大横滚绝对误差 {max_r.max():.2f}°(行{max_r.idxmax()})")


def oscillation(rows):
    # 对不等间距飞控时间直接拟合正弦项及线性趋势，不把遥测当作 896 Hz 等间隔 IMU。
    t = (rows.ms - rows.ms.iloc[0]).to_numpy() / 1000
    if t[-1] < 2:
        print("  首段短于 2 秒，跳过频谱估计")
        return
    signals = rows[["roll", "rollSp", "vy"]].to_numpy()
    base = np.column_stack((np.ones_like(t), t - t.mean()))
    best = -1.0
    for freq in np.arange(30, 1301) / 100:
        angle = 2 * np.pi * freq * t
        design = np.column_stack((base, np.sin(angle), np.cos(angle)))
        coeff = np.linalg.lstsq(design, signals, rcond=None)[0]
        residual = design @ coeff[:, 0] - signals[:, 0]
        score = residual @ residual
        if best < 0 or score < best:
            best, peak = score, freq
            amp = np.hypot(coeff[2], coeff[3])
            phase = np.degrees(np.arctan2(coeff[3], coeff[2]))
    lag = (phase[1] - phase[0] + 180) % 360 - 180
    print(f"    估计横滚峰 {peak:.2f} Hz，窗口分辨率约 {1 / t[-1]:.2f} Hz，"
          f"同频横滚/目标幅值 {amp[0]:.2f}/{amp[1]:.2f}°，相位滞后 {lag:.1f}°，vy 幅值 {amp[2]:.3f} m/s")


def old_filter(sample_rate):
    # 仅用于 c02a669 版旧系数，比较理想匀速采样下的频响，不等于实测环路相位。
    def response(hz):
        z = np.exp(-2j * np.pi * hz / sample_rate)
        return (.03479 + .06957 * z + .03479 * z**2) / (1 - 1.40751 * z + .54666 * z**2)

    lo, hi = 0, sample_rate / 2
    for _ in range(32):
        mid = (lo + hi) / 2
        if abs(response(mid)) > 2**-.5:
            lo = mid
        else:
            hi = mid
    print(f"  V6.10 系数按 {sample_rate:g} Hz 匀速推算，半功率点 {mid:.2f} Hz，"
          f"20 Hz 低通相位 {np.angle(response(20), deg=True):.2f}°，16 帧延迟 {16000 / sample_rate:.2f} ms")


def review(path):
    data = pd.read_csv(path, encoding="utf-8-sig", skip_blank_lines=False)
    raw_count = len(data)
    data.index += 2  # 四份文件均一行一条，表头为第 1 行。
    if data.boot.nunique() != 1 or not data.ms.is_monotonic_increasing:
        raise ValueError(f"{path.name} 飞控时间跨启动或倒序，不能直接按 ms 去重")
    data = data.drop_duplicates("ms", keep="first").copy()
    print(f"\n{path.name}，原始 {raw_count} 行，按 ms 保留首条后 {len(data)} 行")
    moving = data[MOTORS].gt(0).any(axis=1)
    idle = data.arm.eq(1) & data[MOTORS].eq(0).all(axis=1)
    timing("已解锁零输出", data[idle])
    timing("任一电机非零", data[moving])
    data["errR"] = data.rollSp - data.roll
    data["errP"] = data.pitchSp - data.pitch
    tracking("任一电机非零", data[moving])
    # 按安装前的原生混控符号做逆变换，单位为电机指令千分值，不能用它推算实际转速或重心。
    a, b, c, d = (data[key] for key in MOTORS)
    data["uR"] = (-a - b + c + d) / 4
    data["uP"] = (-a + b - c + d) / 4
    data["uY"] = (-a + b + c - d) / 4
    airborne = moving & data.hov.eq(1) & data.altEst.ge(300)
    sticks_zero = data[STICKS].eq(0).all(axis=1)
    neutral = airborne & sticks_zero
    tracking("零杆合计", data[neutral])
    # 先按全表划分连续区间，以免跳过一次短促按键后把两段悬停接起来。
    groups = (neutral.ne(neutral.shift()) | data.ms.diff().gt(100)).cumsum()
    first = data[neutral & groups.eq(groups[neutral].iloc[0])]
    tracking("首段连续零杆", first)
    print(f"    电机均值 {first[MOTORS].mean().round(2).tolist()}，"
          f"原生 uR/uP/uY 均值 {first[['uR', 'uP', 'uY']].mean().round(2).tolist()}")
    oscillation(first)
    # 用飞控实际收到的偏航指令，剔除各次换向后的 350 ms 过渡。
    turning = data.yawIn.where(airborne, 0)
    groups = (turning.ne(turning.shift()) | data.ms.diff().gt(100)).cumsum()
    for _, rows in data[turning.ne(0)].groupby(groups):
        stable = rows[rows.ms >= rows.ms.iloc[0] + 350]
        if len(stable) >= 5:
            print(f"  偏航 {span(stable)}，yawIn/yawRate 均值 "
                  f"{stable.yawIn.mean():+.0f}/{stable.yawRate.mean():+.1f} mrad/s，uY 均值 {stable.uY.mean():+.2f}")
    if path.name == FILES[-1]:
        # 复核用户给出的 2.17/1.26 度。这个口径也收进了部分下降段。
        broad = data[moving & data.altEst.ge(250) & sticks_zero]
        tracking("对照口径（≥250 mm，含降落）", broad)
        print(f"    其中 hov=2 的降落样本 {span(broad[broad.hov.eq(2)])}")
        example = data[data[MOTORS].eq([644, 591, 586, 612]).all(axis=1)]
        print(f"  [644, 591, 586, 612] 在行 {example.index[0]}，"
              f"原生 uR/uP/uY {example[['uR', 'uP', 'uY']].iloc[0].tolist()}")
        takeoff = data[moving & data.ms.lt(data.ms[moving].iloc[0] + 2000)]
        idx = takeoff.rollSp.abs().idxmax()
        keys = ["ms", "altEst", *STICKS, "rollSp", "pitchSp", "px", "py", "vx", "vy", "trust"]
        print(f"  起转后 2 秒内最大横滚目标在行 {idx}，{data.loc[idx, keys].to_dict()}")
        old_filter(896)
        old_filter(data.loc[moving, "imuHz"].median())


if __name__ == "__main__":
    print("统计口径为遥测行，行号为原 CSV 的首末范围，标准差用总体值。"
          "零杆要求电机非零、hov=1、altEst≥300 mm、三轴命令全零，间隔超过 100 ms 另分段。")
    for filename in FILES:
        review(RECORDS / filename)
    print("\n频率为 0.30–13 Hz 范围拟合估计，弱峰相位参考价值有限。"
          "这些记录无法测量缓存失效率、实际桨速或新版实飞性能。")
