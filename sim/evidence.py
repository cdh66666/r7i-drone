"""用离线线性模型和双版本闭环轨迹生成中文频响与机动证据图。"""
from pathlib import Path
import json
import numpy as np
import pandas as pd
from run import ROOT, HERE, OUT, build, recorded, standard, score

OUTPUT = ROOT / "docs/validation/v80-response.svg"
INK, DIM, GRID, OLD, NEW = "#102a41", "#4a657b", "#d7e3eb", "#bc571e", "#007b72"


def loop(f, old):
    # 单轴悬停工作点，忽略饱和和位置环，计算依据见链路审查附录。
    s, h = 2j*np.pi*f, 1/896
    q = np.exp(-s*h)
    d = (1-q)/h
    u = np.pi*60*h
    g = u*(105-10*u*u)/(105+u*u*(u*u-45))
    z = (1-q)/((1+q)*g)
    h_diff = d/(1+np.sqrt(2)*z+z*z)
    plant = 60.1*np.exp(-.0325*s)/((s+1.7)*(1+.02786*s))

    def lag(t):
        return h/(h+t-t*q)

    if old:
        att, p, i, kd = 10.5, .58, .72, .0185
        correction = .65*q*(1-lag(.032))
    else:
        att, p, i, kd = 5.9, .85, .74, .0178
        correction = 3.4*q*lag(.055)*(1-lag(.064))
    return plant*((1+att/d)*(p+i/d)+kd*h_diff)/(1+p*correction)


def chart():
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="1440" height="955" viewBox="0 0 1440 955">',
           '<rect width="1440" height="955" fill="#f4f8fa"/>',
           '<g font-family="Microsoft YaHei, Noto Sans CJK SC, sans-serif">']

    def text(x, y, name, size=17, fill=INK, weight=400, anchor="start"):
        svg.append(f'<text x="{x}" y="{y}" font-weight="{weight}" font-size="{size}" fill="{fill}"'
                   f' text-anchor="{anchor}">{name}</text>')

    def stroke(x1, y1, x2, y2, color, w=1):
        svg.append(f'<path d="M{x1} {y1}L{x2} {y2}" stroke="{color}" stroke-width="{w}"/>')

    def panel(i, title, subtitle, curves, x_ticks, y_ticks, xname, log=False, band=False):
        x, y = 34 + 702*(i%2), 110 + 394*(i//2)
        svg.append(f'<rect x="{x}" y="{y}" rx="12" width="668" height="370" fill="white"/>')
        text(x+22, y+37, title, 23, weight=700)
        text(x+22, y+68, subtitle, 17, DIM)
        x0, y0 = x+76, y+95
        w, h = 558, 206
        scale = np.log if log else np.asarray

        def px(v):
            return x0 + w*(scale(v)-scale(x_ticks[0]))/(scale(x_ticks[-1])-scale(x_ticks[0]))

        def py(v):
            return y0+h-h*(v-y_ticks[0])/(y_ticks[-1]-y_ticks[0])

        if band:
            svg.append(f'<rect x="{px(2.2)}" y="{y0}" width="{px(2.8)-px(2.2)}" height="{h}" fill="#fdf0d4"/>')
        for v in x_ticks:
            stroke(px(v), y0, px(v), y0+h, GRID)
            text(px(v), y0+h+25, str(v), 16, DIM, anchor="middle")
        for v in y_ticks:
            stroke(x0, py(v), x0+w, py(v), "#9bb2c2" if v in (0, -180) else GRID)
            text(x0-10, py(v)+6, str(v), 16, DIM, anchor="end")
        text(x0+w/2, y0+h+54, xname, 16, DIM, anchor="middle")
        for (xx, yy), color in zip(curves, (OLD, NEW)):
            assert yy.min() >= y_ticks[0] and yy.max() <= y_ticks[-1]
            xy = " ".join(f"{a:.2f},{b:.2f}" for a,b in zip(px(xx),py(yy)))
            svg.append(f'<polyline points="{xy}" fill="none" stroke="{color}" stroke-width="3" stroke-linejoin="round"/>')

    text(40, 55, "滚转稳定裕度与前向机动", 34, weight=700)
    text(42, 88, "上排为辨识对象的线性开环估计，浅黄色为 2.2–2.8 赫兹。下排采用两版控制器的非线性仿真真值。", 18, DIM)
    for x, color, title in [(1030, OLD, "V7.3 原版"), (1220, NEW, "V8.0 优化版")]:
        stroke(x, 48, x+45, 48, color, 5)
        text(x+57, 55, title, 20, color, 700)
    f = np.geomspace(.5, 10, 500)
    gain, phase, velocity, braking, crossover, margin = [], [], [], [], [], []
    for old, key in ((True, "v73"), (False, "v80")):
        response = loop(f, old)
        gain.append((f, 20*np.log10(abs(response))))
        phase.append((f, np.unwrap(np.angle(response))*180/np.pi))
        freq = np.arange(.05,12,.001)
        L = loop(freq, old)
        j = np.flatnonzero(abs(L) >= 1)[-1]
        crossover.append(f"{freq[j]:.2f}")
        margin.append(f"{180+np.angle(L[j],deg=True):.1f}°")
        t = pd.read_csv(OUT/f"{key}_damaged.csv")
        velocity.append((t.t.values[1000:1251]-10, t.vx.values[1000:1251]))
        braking.append((t.t.values[1200:1401]-12, 100*(t.x.values[1200:1401]-t.x.iloc[1200])))
    xt = [.5, 1, 2, 3, 5, 7, 10]
    panel(0, "开环增益 / 分贝", "零分贝交越频率为 "+" 和 ".join(crossover)+" 赫兹", gain,
          xt, [-20,-10,0,10,20,30,40], "频率 / 赫兹（对数轴）", True, True)
    panel(1, "开环相位 / 度", "名义相位裕度分别为 "+" 和 ".join(margin), phase,
          xt, [-300,-260,-220,-180,-140,-100,-60], "频率 / 赫兹（对数轴）", True, True)
    panel(2, "按下前进键后的速度 / 米每秒", "普通档，按住 2 秒后松键。速度投影至起始前向轴。", velocity,
          [0,.5,1,1.5,2,2.5], [-.2,0,.2,.4,.6,.8], "按下后的时间 / 秒")
    panel(3, "松键后相对位置 / 厘米", "曲线的最高点为最大前冲，最高点到终点的落差为回摆。", braking,
          [0,.5,1,1.5,2], [-5,0,5,10,15,20], "松开后的时间 / 秒")
    text(42, 934, "断角桨工况，目标高度 0.45 米。单轴裕度只描述名义工作点，不能代表整机在全部工况下的稳定裕度。", 17, DIM)
    OUTPUT.write_text("\n".join(svg+["</g></svg>"])+"\n", encoding="utf8")


def additional_checks():
    cmd, air, bb, start = recorded()
    steps = json.loads((HERE/"identification.json").read_text(encoding="utf8"))["steps"]
    for old in (True, False):
        with build(old) as run:
            data = run(cmd)
            d = data.iloc[np.round((air.ms.values-start)*.1).astype(int)]
            translating = air[["cmdPitch","cmdRoll"]].ne(0).any(axis=1).values
            print("平移样本速度中位数", np.median(np.hypot(d.vxEst, d.vyEst)[translating]))
            projected = []
            for edge in steps:
                k = int(np.ceil((edge["ms"]-start)/10))
                u = complex(-cmd[k,1],cmd[k,0])*np.exp(1j*np.deg2rad(data.yaw.iloc[k]))
                speed = data.vxEst.values[k:k+51:10]+1j*data.vyEst.values[k:k+51:10]
                projected.append((speed * abs(u) / u).real)
            print("每 100 毫秒的沿向速度中位数", np.median(projected, axis=0))
            print("接近同速时的前冲和回摆", score(run(standard(.095 if old else .050))))


if __name__ == "__main__":
    chart()
    additional_checks()
