#!/usr/bin/env python3
"""sim_view.py — 差速小车轨迹查看器（读 trace.csv）

用法：
    python3 sim_view.py trace.csv                 # 弹出动画窗口
    python3 sim_view.py trace.csv --save out.png  # 无头导出汇总图
    python3 sim_view.py trace.csv --anim out.gif  # 导出动画

只依赖 numpy + matplotlib。
"""
import sys
import numpy as np

# ---------- 参数 ----------
def parse_args(argv):
    path, out, anim = None, None, False
    i = 1
    while i < len(argv):
        a = argv[i]
        if a == "--save" and i + 1 < len(argv):
            out, anim = argv[i + 1], False
            i += 2
        elif a == "--anim" and i + 1 < len(argv):
            out, anim = argv[i + 1], True
            i += 2
        elif not a.startswith("-") and path is None:
            path = a
            i += 1
        else:
            i += 1
    return path, out, anim


PATH, OUT, IS_ANIM = parse_args(sys.argv)
if PATH is None:
    print("用法: python3 sim_view.py trace.csv [--save out.png | --anim out.gif]")
    sys.exit(1)
if OUT:
    import matplotlib
    matplotlib.use("Agg")

import matplotlib.pyplot as plt
from matplotlib import animation
from matplotlib.patches import Polygon, Circle

CAR_L, CAR_W = 0.17, 0.12          # 车身长宽（米），仅用于画图


# ---------- 数据 ----------
def load(path):
    d = np.genfromtxt(path, delimiter=",", names=True)
    need = ("t", "goal", "x_m", "y_m", "yaw_rad",
            "gyro_rad_s", "left_mps", "right_mps", "pwm_l", "pwm_r")
    for k in need:
        if k not in d.dtype.names:
            raise SystemExit(f"trace.csv 缺少列: {k}")
    return d


def car_shape(x, y, yaw, scale=1.0):
    """车身四角（世界坐标）"""
    l, w = CAR_L * scale, CAR_W * scale
    pts = np.array([[l * 0.5, 0], [l * 0.15, w * 0.5], [-l * 0.5, w * 0.5],
                    [-l * 0.5, -w * 0.5], [l * 0.15, -w * 0.5]])
    c, s = np.cos(yaw), np.sin(yaw)
    return np.column_stack([x + pts[:, 0] * c - pts[:, 1] * s,
                            y + pts[:, 0] * s + pts[:, 1] * c])


def metrics(d):
    t, goal = d["t"], d["goal"].astype(int)
    x, y, yaw = d["x_m"], d["y_m"], d["yaw_rad"]
    v = 0.5 * (d["left_mps"] + d["right_mps"])
    gz = d["gyro_rad_s"]
    pwm = np.maximum(np.abs(d["pwm_l"]), np.abs(d["pwm_r"]))

    arrivals = []
    for i in range(1, len(goal)):
        if goal[i] != goal[i - 1]:
            arrivals.append((int(goal[i]), float(t[i]), float(x[i]), float(y[i])))

    seglen = np.hypot(np.diff(x), np.diff(y)).sum()
    m = {
        "duration": float(t[-1]),
        "path_len": float(seglen),
        "v_mean": float(v.mean()),
        "v_max": float(np.abs(v).max()),
        "gyro_std": float(gz.std()),
        "gyro_maxabs": float(np.abs(gz).max()),
        "pwm_sat": float((pwm > 0.95).mean() * 100),
        "arrivals": arrivals,
        "final_goal": int(goal[-1]),
        "yaw_drift": float(np.abs(gz).mean() * t[-1]),
    }
    return m


# ---------- 静态汇总图 ----------
def draw_static(d, m):
    t = d["t"]
    x, y, yaw = d["x_m"], d["y_m"], d["yaw_rad"]
    v = 0.5 * (d["left_mps"] + d["right_mps"])

    fig = plt.figure(figsize=(13.5, 7.6))
    gs = fig.add_gridspec(3, 3, width_ratios=[2.15, 1, 1],
                          hspace=0.45, wspace=0.28)
    ax = fig.add_subplot(gs[:, 0])
    ax_v = fig.add_subplot(gs[0, 1:])
    ax_g = fig.add_subplot(gs[1, 1:])
    ax_p = fig.add_subplot(gs[2, 1:])

    # 轨迹（按时间渐变）
    ax.plot(x, y, color="0.8", lw=0.8, zorder=1)
    ax.scatter(x, y, c=t, s=7, cmap="viridis", zorder=2)

    # 若干时刻的车身
    idxs = np.linspace(0, len(t) - 1, 6).astype(int)
    for i in idxs:
        poly = car_shape(x[i], y[i], yaw[i], scale=0.7)
        ax.add_patch(Polygon(poly, closed=True, facecolor="none",
                             edgecolor="tab:blue", lw=1.1, alpha=0.9, zorder=4))
        ax.annotate(f"{t[i]:.1f}s", (x[i], y[i]), textcoords="offset points",
                    xytext=(7, 7), fontsize=7.5, color="tab:blue")

    # 目标点（用 goal 变化的位置近似）
    for k, (gid, gt, gx, gy) in enumerate(m["arrivals"]):
        ax.plot(gx, gy, marker="*", ms=14, color="crimson", zorder=5,
                mec="white", mew=0.6)
        ax.annotate(f"goal {gid - 1}\n{gt:.2f}s", (gx, gy),
                    textcoords="offset points",
                    xytext=(10 if k % 2 == 0 else -34, -22),
                    fontsize=7.5, color="crimson", linespacing=1.1)

    ax.plot(x[0], y[0], "o", ms=8, mfc="none", mec="tab:green", mew=2, zorder=6)
    ax.annotate("start", (x[0], y[0]), textcoords="offset points",
                xytext=(-26, -16), fontsize=8, color="tab:green")

    ax.set_aspect("equal")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.grid(alpha=0.25)
    ax.set_title("Trajectory (top view)", fontsize=11, loc="left")

    ax_v.plot(t, v, lw=1.4, color="tab:blue")
    ax_v.set_ylabel("v (m/s)")
    ax_v.grid(alpha=0.25)
    ax_v.set_title(f"speed  mean {m['v_mean']:.3f}  max {m['v_max']:.3f}", fontsize=10, loc="left")

    ax_g.plot(t, d["gyro_rad_s"], lw=1.2, color="tab:orange")
    ax_g.set_ylabel("yaw rate (rad/s)")
    ax_g.grid(alpha=0.25)
    ax_g.set_title(f"gyro  std {m['gyro_std']:.4f}  max {m['gyro_maxabs']:.3f}", fontsize=10, loc="left")

    ax_p.plot(t, d["pwm_l"], lw=1.0, label="pwm_l")
    ax_p.plot(t, d["pwm_r"], lw=1.0, label="pwm_r", alpha=0.8)
    ax_p.set_ylabel("pwm")
    ax_p.set_xlabel("t (s)")
    ax_p.grid(alpha=0.25)
    ax_p.legend(fontsize=8, loc="upper right")
    ax_p.set_title(f"PWM  saturated {m['pwm_sat']:.1f}% (|pwm|>0.95)", fontsize=10, loc="left")

    for a in (ax_v, ax_g):
        a.set_xticklabels([])

    fig.suptitle("ChuheControl trace — sim result", fontsize=13, x=0.01, ha="left", y=0.985)
    fig.subplots_adjust(left=0.05, right=0.98, top=0.92, bottom=0.08,
                        wspace=0.25, hspace=0.42)
    return fig


# ---------- 动画 ----------
def draw_anim(d, m, out=None):
    t = d["t"]
    x, y, yaw = d["x_m"], d["y_m"], d["yaw_rad"]
    v = 0.5 * (d["left_mps"] + d["right_mps"])

    fig, (ax, ax_v) = plt.subplots(1, 2, figsize=(11, 5.2),
                                   gridspec_kw={"width_ratios": [2.0, 1]})
    ax.set_aspect("equal")
    pad = 0.25
    ax.set_xlim(x.min() - pad, x.max() + pad)
    ax.set_ylim(y.min() - pad, y.max() + pad)
    ax.grid(alpha=0.25)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")

    trail, = ax.plot([], [], "-", lw=1.0, color="0.6")
    body = Polygon(car_shape(x[0], y[0], yaw[0]), closed=True,
                   facecolor="tab:blue", edgecolor="k", alpha=0.9)
    ax.add_patch(body)
    for gid, gt, gx, gy in m["arrivals"]:
        ax.plot(gx, gy, marker="*", ms=15, color="crimson")

    ax_v.set_xlim(0, t[-1])
    ax_v.set_ylim(min(-0.05, v.min() - 0.02), v.max() + 0.05)
    ax_v.grid(alpha=0.25)
    ax_v.set_xlabel("t (s)")
    ax_v.set_ylabel("v (m/s)")
    vs, = ax_v.plot([], [], lw=1.3)
    txt = ax.text(0.02, 0.97, "", transform=ax.transAxes,
                  va="top", fontsize=9, family="monospace")

    step = max(1, len(t) // 400)

    def update(i):
        i = min(i * step, len(t) - 1)
        trail.set_data(x[:i + 1], y[:i + 1])
        body.set_xy(car_shape(x[i], y[i], yaw[i]))
        vs.set_data(t[:i + 1], v[:i + 1])
        txt.set_text(f"t={t[i]:5.2f}s  v={v[i]:.3f}m/s  "
                     f"goal={int(d['goal'][i])}")
        return trail, body, vs, txt

    frames = len(range(0, len(t), step))
    ani = animation.FuncAnimation(fig, update, frames=frames,
                                  interval=20, blit=False)
    if out:
        if out.endswith(".gif"):
            ani.save(out, writer="pillow", fps=50)
        else:
            ani.save(out, fps=50)
        print(f"已保存动画: {out}")
        return None
    plt.show()
    return ani


# ---------- main ----------
def main():
    d = load(PATH)
    m = metrics(d)

    print(f"轨迹文件: {PATH}")
    print(f"  时长        {m['duration']:.2f} s   ({len(d['t'])} 帧)")
    print(f"  路程        {m['path_len']:.3f} m")
    print(f"  平均速度    {m['v_mean']:.3f} m/s    最大 {m['v_max']:.3f} m/s")
    print(f"  角速度抖动  std {m['gyro_std']:.4f} rad/s   峰值 {m['gyro_maxabs']:.3f}")
    print(f"  PWM 饱和    {m['pwm_sat']:.1f}%")
    print(f"  最终目标    {m['final_goal']}")
    print("  到达时刻:")
    for gid, gt, gx, gy in m["arrivals"]:
        print(f"    goal {gid - 1} -> ({gx:+.3f}, {gy:+.3f})  at {gt:.2f} s")

    if IS_ANIM:
        draw_anim(d, m, OUT)
    elif OUT:
        fig = draw_static(d, m)
        fig.savefig(OUT, dpi=130)
        print(f"已保存汇总图: {OUT}")
    else:
        draw_anim(d, m, None)


if __name__ == "__main__":
    main()
