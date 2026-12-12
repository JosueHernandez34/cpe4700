#!/usr/bin/env python3
"""Lab 9 report plots from one wheels run.  python3 plot_report_lab09.py runs/<csv>  -> plots/Lab09_*.png
Style: Times New Roman (or the closest installed serif), 12 pt, 6.5 in wide, 300 dpi, time in seconds."""
import csv, os, sys
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
plt.rcParams.update({"font.family": "serif", "font.serif": ["Times New Roman", "Liberation Serif", "Tinos", "DejaVu Serif"],
                     "font.size": 12, "axes.labelsize": 12, "axes.titlesize": 12, "legend.fontsize": 10, "mathtext.fontset": "stix"})
path = sys.argv[1]
rows = [r for r in csv.DictReader(open(path)) if r.get("thr_percent") not in (None, "")]
rows = [r for r in rows if float(r["avg_r"]) + float(r["avg_g"]) + float(r["avg_b"]) > 0]   # drop rows before the first camera frame
f = lambda k: [float(r[k]) for r in rows]
t0 = float(rows[0]["time_ms"]); t = [(float(r["time_ms"]) - t0) / 1000 for r in rows]
thr = float(rows[0]["thr_percent"]); det = [r["detected_color"] for r in rows]
outdir = os.path.join(os.path.dirname(os.path.abspath(path)), "..", "plots"); os.makedirs(outdir, exist_ok=True)

def events():   # times where the confirmed card changes
    ev, prev = [], "none"
    for ti, d in zip(t, det):
        if d != "none" and d != prev: ev.append((ti, d))
        if d != "none": prev = d
    return ev
EV = events()
def moving_spans():
    sp, start = [], None
    for ti, v in zip(t, f("target_speed")):
        if abs(v) > 0 and start is None: start = ti
        if abs(v) == 0 and start is not None: sp.append((start, ti)); start = None
    if start is not None: sp.append((start, t[-1]))
    return sp
def new(title, ylabel):
    fig, ax = plt.subplots(figsize=(6.5, 3.4)); ax.set_title(title); ax.set_xlabel("Time (s)"); ax.set_ylabel(ylabel); ax.grid(True, alpha=0.4); return fig, ax
def save(fig, ax, name, legend=False):
    if legend: ax.legend(loc="upper right")
    fig.tight_layout(); p = os.path.join(outdir, name); fig.savefig(p, dpi=300); plt.close(fig); print(os.path.abspath(p))

fig, ax = new("Lab 9: red pixel percent versus time", "Red pixels (%)")
ax.plot(t, f("red_percent"), color="tab:red", lw=1, label="Red percent"); ax.axhline(thr, color="k", ls="--", lw=1, label="Threshold %.0f %%" % thr)
save(fig, ax, "Lab09_red_percent.png", True)
fig, ax = new("Lab 9: green pixel percent versus time", "Green pixels (%)")
ax.plot(t, f("green_percent"), color="tab:green", lw=1, label="Green percent"); ax.axhline(thr, color="k", ls="--", lw=1, label="Threshold %.0f %%" % thr)
save(fig, ax, "Lab09_green_percent.png", True)
fig, ax = new("Lab 9: target speed versus time", "Target speed (edges/s)")
ax.plot(t, f("target_speed"), color="tab:blue", lw=1); save(fig, ax, "Lab09_target_speed.png")
fig, ax = new("Lab 9: left wheel PWM versus time", "Left PWM duty")
ax.plot(t, f("left_pwm"), color="tab:purple", lw=1); save(fig, ax, "Lab09_left_pwm.png")
fig, ax = new("Lab 9: right wheel PWM versus time", "Right PWM duty")
ax.plot(t, f("right_pwm"), color="tab:orange", lw=1); save(fig, ax, "Lab09_right_pwm.png")
fig, ax = new("Lab 9: average R, G and B of each camera frame versus time", "Average pixel value (0 to 255)")
ax.plot(t, f("avg_r"), color="red", lw=1, label="Average R"); ax.plot(t, f("avg_g"), color="green", lw=1, label="Average G"); ax.plot(t, f("avg_b"), color="blue", lw=1, label="Average B")
for i, (a, b) in enumerate(moving_spans()): ax.axvspan(a, b, color="0.85", zorder=0, label="Robot moving (target speed above 0)" if i == 0 else None)
for ti, d in EV: ax.axvline(ti, color="k", ls=":", lw=0.8)
ax.set_ylim(0, 270)
ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.22), ncol=2, frameon=False)
fig.set_size_inches(6.5, 3.9); fig.tight_layout(); p = os.path.join(outdir, "Lab09_rgb.png"); fig.savefig(p, dpi=300, bbox_inches="tight"); plt.close(fig); print(os.path.abspath(p))
print("card events (s):", [(round(a, 1), d) for a, d in EV], "| moving spans:", [(round(a, 1), round(b, 1)) for a, b in moving_spans()])
