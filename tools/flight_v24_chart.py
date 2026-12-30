"""Render the measured V2.4 flight only. Run from the project root on the Windows station."""

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from flight_v24_review import ARCHIVE, review


def main():
    result = review()
    rows, m = result["board"], result["meta"]
    t = [r["t"] / 1000 for r in rows]
    z = [r["altEst"] / 10 for r in rows]
    avg = [sum(r[f"m{k}"] for k in range(4)) / 4 for r in rows]
    az = [r["azMg"] / 1000 for r in rows]
    link, lock = m["linkT"] / 1000, m["disarmT"] / 1000
    first, second = [t.index(s) for s in (3.501, 3.86)]

    plt.rcParams.update({"font.sans-serif": ["Microsoft YaHei"], "axes.unicode_minus": False})
    text, dim, green, yellow, red = "#f0f5fc", "#aac0d6", "#64e0d0", "#ffbd64", "#ff909f"
    fig, axes = plt.subplots(
        3, 1, figsize=(10.6, 5.5), dpi=132, sharex=True, gridspec_kw={"height_ratios": [1.35, 1, 0.85]}
    )
    fig.patch.set_facecolor("#101924")
    fig.subplots_adjust(left=0.093, right=0.964, bottom=0.147, top=0.797, hspace=0.22)
    fig.text(
        0.038, 0.91, "R7i   /   最高 13.9 cm，控制超时后进入保护降落", color=text, size=17, weight="bold"
    )
    fig.text(0.963, 0.918, "V2.4    ·    15:52:58    ·    215 帧", ha="right", color=dim, size=11)
    fig.text(0.04, 0.849, "机载黑匣子实测    /    目标高度 45 cm", color=dim, size=10)
    for ax, y, label, lim, ticks, c in zip(
        axes,
        (z, avg, az),
        ("估高  cm", "指令  ‰", "Z 轴  g"),
        ((0, 16), (0, 710), (-1.2, 5.35)),
        ([0, 7, 14], [0, 300, 600], [0, 2, 4]),
        (green, yellow, red),
    ):
        ax.set_facecolor("#152231")
        ax.set_xlim(0, t[-1])
        ax.set_ylim(*lim)
        ax.set_xticks([i / 2 for i in range(9)])
        ax.set_yticks(ticks)
        ax.tick_params(colors=dim, length=0, labelsize=9, pad=6)
        ax.set_ylabel(label, color=c, fontsize=10, labelpad=9)
        ax.yaxis.set_label_coords(-0.064, 0.5)
        ax.grid(color="#283849", linewidth=0.65)
        for spine in ax.spines.values():
            spine.set_visible(False)
        ax.axvspan(link, lock, color=yellow, alpha=0.075)
        for time, col in [(link, yellow), (lock, dim)]:
            ax.axvline(time, color=col, ls=(0, (3, 3)), lw=1)
        ax.plot(t, y, lw=1.7, color=c)
    for time, col, msg in [(link, yellow, "2.940 s   保护降落"), (lock, dim, "3.800 s   输出归零")]:
        axes[0].text(time, 17.6, msg, color=col, ha="center", fontsize=10, weight="bold")
    axes[0].scatter([link], [13.8], color=yellow, s=22, zorder=4)
    axes[0].text(link - 0.18, 9.6, "13.8 cm", color=text, ha="right", size=10)
    axes[1].scatter([link], [avg[t.index(link)]], color=yellow, s=20, zorder=4)
    axes[1].text(2.81, 260, "四路均值骤降 12.2%", color=yellow, ha="right", size=10, weight="bold")
    for i, dx, dy in [(first, -0.06, 0.7), (second, 0.08, -0.36)]:
        axes[2].scatter([t[i]], [az[i]], color=red, s=22, zorder=4)
        axes[2].text(
            t[i] + dx, az[i] + dy, f"{az[i]:.2f} g", color=red, ha="right" if dx < 0 else "left", size=10
        )
    fig.text(0.092, 0.038, "时刻从首帧算起，单位为秒。四路指令均值不代表实测转速。", size=9, color=dim)
    fig.text(0.966, 0.038, "前摄仅存两条贴地观测，缺少空中画面", ha="right", size=9, color=dim)
    fig.savefig(ARCHIVE / "timeline.png")
    plt.close(fig)


if __name__ == "__main__":
    main()
