import argparse
import csv

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def load(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    data = {k: [] for k in rows[0]}
    for r in rows:
        for k, v in r.items():
            if k == "mode":
                data[k].append(v)
            else:
                data[k].append(float(v) if v not in ("", "nan") else float("nan"))
    return data


def main():
    p = argparse.ArgumentParser(description="Plot the IMU log from controller_imu.py")
    p.add_argument("log", nargs="?", default="imu_log.csv")
    p.add_argument("--out", default="imu_plot.png")
    args = p.parse_args()

    d = load(args.log)
    t = d["t"]
    fig, axs = plt.subplots(5, 1, figsize=(11, 12), sharex=True)

    panels = [
        ("Stick input (RC PWM)", [("rc_thr", "throttle"), ("rc_yaw", "yaw"), ("rc_pitch", "pitch"), ("rc_roll", "roll")], "PWM"),
        ("Accelerometer", [("ax", "x"), ("ay", "y"), ("az", "z")], "m/s²"),
        ("Gyroscope", [("gx", "x (roll rate)"), ("gy", "y (pitch rate)"), ("gz", "z (yaw rate)")], "deg/s"),
        ("Attitude", [("roll", "roll"), ("pitch", "pitch")], "deg"),
        ("Altitude", [("alt", "relative alt")], "m"),
    ]
    for ax, (title, series, unit) in zip(axs, panels):
        for key, label in series:
            ax.plot(t, d[key], label=label, linewidth=1.2)
        ax.set_title(title, loc="left", fontsize=11, pad=16 if ax is axs[0] else 6)
        ax.set_ylabel(unit)
        ax.grid(alpha=0.3)
        ax.legend(loc="upper right", fontsize=8, ncol=4)

    armed = d["armed"]
    for ax in axs:
        start = None
        for i, a in enumerate(armed):
            if a == 1 and start is None:
                start = t[i]
            if (a != 1 or i == len(armed) - 1) and start is not None:
                ax.axvspan(start, t[i], color="green", alpha=0.06)
                start = None

    changes = [i for i, m in enumerate(d["mode"]) if i == 0 or m != d["mode"][i - 1]]
    changes.append(len(t) - 1)
    for i, nxt in zip(changes, changes[1:]):
        if t[nxt] - t[i] < 1:
            continue
        for ax in axs:
            ax.axvline(t[i], color="grey", linestyle="--", linewidth=0.7)
        axs[0].annotate(d["mode"][i], (t[i] + 0.3, 1.01), xycoords=("data", "axes fraction"), fontsize=8, color="grey")

    axs[-1].set_xlabel("time (s)   [green = armed, dashed = mode change]")
    fig.tight_layout()
    fig.savefig(args.out, dpi=130)
    print(f"Saved {args.out}")


if __name__ == "__main__":
    main()
