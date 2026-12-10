#!/usr/bin/env python3
"""Plot a Lab 08 voice run: python3 plot_lab08.py runs/lab08_wheels_20261209.csv   -> <csv name>.png
Panels: target speed and turn, left and right PWM; each accepted word is marked with a line and its name."""
import csv, sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

path = sys.argv[1]
rows = list(csv.DictReader(open(path)))
t = [float(r["time_ms"]) / 1000 for r in rows]
col = lambda k: [float(r[k]) for r in rows]
words = [(float(r["time_ms"]) / 1000, r["recognized_command"]) for r in rows if r["recognized_command"]]

fig, ax = plt.subplots(3, 1, sharex=True, figsize=(10, 8))
ax[0].plot(t, col("target_speed"), color="tab:blue"); ax[0].set_ylabel("target speed (edges/s)")
ax[1].plot(t, col("target_turn"), color="tab:orange"); ax[1].set_ylabel("target turn (+1 = left)")
ax[2].plot(t, col("left_pwm"), label="left PWM"); ax[2].plot(t, col("right_pwm"), label="right PWM", linestyle="--")
ax[2].set_ylabel("duty (+ = forward)"); ax[2].set_xlabel("time (s)"); ax[2].legend(loc="upper right")
for a in ax:
    a.grid(alpha=0.3)
    for x, w in words:
        a.axvline(x, color="gray", lw=0.6, alpha=0.6)
for x, w in words:
    ax[0].text(x, ax[0].get_ylim()[1], w, rotation=90, va="top", ha="right", fontsize=8)
ax[0].set_title("Lab 08 voice run (wheel demo, robot on a block, no balancing): " + path.split("/")[-1])
fig.tight_layout()
out = path.rsplit(".", 1)[0] + ".png"
fig.savefig(out, dpi=120)
print("wrote", out)
