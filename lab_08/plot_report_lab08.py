#!/usr/bin/env python3
"""Lab 8 report plots from one voice run.  python3 plot_report_lab08.py runs/<csv>  -> plots/Lab08_*.png
Style: Times New Roman (or the closest installed serif), 12 pt, 6.5 in wide, 300 dpi, time in seconds."""
import csv, os, sys
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
plt.rcParams.update({"font.family": "serif", "font.serif": ["Times New Roman", "Liberation Serif", "Tinos", "DejaVu Serif"],
                     "font.size": 12, "axes.labelsize": 12, "axes.titlesize": 12, "legend.fontsize": 10, "mathtext.fontset": "stix"})
path = sys.argv[1]
rows = [r for r in csv.DictReader(open(path)) if r.get("measured_speed") not in (None, "")]
f = lambda k: [float(r[k]) for r in rows]
t = [x / 1000 for x in f("time_ms")]
words = [(ti, r["recognized_command"]) for ti, r in zip(t, rows) if r["recognized_command"]]
outdir = os.path.join(os.path.dirname(os.path.abspath(path)), "..", "plots"); os.makedirs(outdir, exist_ok=True)
def new(title, ylabel):
    fig, ax = plt.subplots(figsize=(6.5, 3.6)); ax.set_title(title); ax.set_xlabel("Time (s)"); ax.set_ylabel(ylabel); ax.grid(True, alpha=0.4); return fig, ax
def save(fig, name, legend_ax=None):
    if legend_ax: legend_ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.2), ncol=2, frameon=False)
    fig.tight_layout(); p = os.path.join(outdir, name); fig.savefig(p, dpi=300, bbox_inches="tight"); plt.close(fig); print(os.path.abspath(p))

fig, ax = new("Lab 8: target speed versus time, with the recognized word", "Target speed (edges/s)")
ax.plot(t, f("target_speed"), color="tab:blue", lw=1.2, drawstyle="steps-post")
ymax = max(abs(v) for v in f("target_speed")) or 1; ax.set_ylim(-1.35 * ymax, 1.35 * ymax)
for i, (ti, w) in enumerate(words):
    ax.axvline(ti, color="k", ls=":", lw=0.8); ax.text(ti, (1.3 if i % 2 == 0 else 1.15) * ymax, w, rotation=0, ha="center", va="center", fontsize=9, bbox=dict(fc="white", ec="none", pad=0.5))
save(fig, "Lab08_target_speed.png")
fig, ax = plt.subplots(figsize=(6.5, 3.6)); ax.set_title("Lab 8: measured robot speed versus time"); ax.set_xlabel("Time (s)"); ax.set_ylabel("Speed (edges/s)"); ax.grid(True, alpha=0.4)
ax.plot(t, f("measured_speed"), color="tab:green", lw=1, label="Measured speed (mean of both encoders)"); ax.plot(t, f("target_speed"), color="tab:blue", lw=1, ls="--", label="Target speed")
save(fig, "Lab08_robot_speed.png", ax)
fig, ax = new("Lab 8: left and right wheel PWM versus time", "PWM duty")
ax.plot(t, f("left_pwm"), color="tab:purple", lw=1, label="Left PWM"); ax.plot(t, f("right_pwm"), color="tab:orange", lw=1, ls="--", label="Right PWM")
save(fig, "Lab08_pwm.png", ax)
print("words:", [(round(a, 1), w) for a, w in words])
