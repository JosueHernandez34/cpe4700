#!/usr/bin/env python3
"""Lab 7 report plots from two runs.  python3 plot_report_lab07.py <stationary.csv> <drive.csv>  -> plots/Lab07_*.png
Drive run gives Lab07_speed/pitch/pid_output/pwm.png; stationary run gives the same four with _stationary.
Style: Times New Roman (or closest installed serif), 12 pt, 6.5 in wide, 300 dpi, time in seconds."""
import csv, os, sys
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
plt.rcParams.update({"font.family": "serif", "font.serif": ["Times New Roman", "Liberation Serif", "Tinos", "DejaVu Serif"],
                     "font.size": 12, "axes.labelsize": 12, "axes.titlesize": 12, "legend.fontsize": 10, "mathtext.fontset": "stix"})
outdir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "plots"); os.makedirs(outdir, exist_ok=True)

def load(path):
    rows = [r for r in csv.DictReader(open(path)) if r.get("right_pwm") not in (None, "")]
    f = lambda k: [float(r[k]) for r in rows]
    return [x / 1000 for x in f("time_ms")], f

def make(path, label, suffix):
    t, f = load(path)
    def new(title, ylabel):
        fig, ax = plt.subplots(figsize=(6.5, 3.4)); ax.set_title("Lab 7: %s (%s)" % (title, label)); ax.set_xlabel("Time (s)"); ax.set_ylabel(ylabel); ax.grid(True, alpha=0.4); return fig, ax
    def save(fig, ax, name, legend=True):
        if legend: ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.22), ncol=2, frameon=False)
        fig.tight_layout(); p = os.path.join(outdir, name + suffix + ".png"); fig.savefig(p, dpi=300, bbox_inches="tight"); plt.close(fig); print(os.path.abspath(p))
    fig, ax = new("target and measured speed", "Speed (edges/s)")
    ax.plot(t, f("target_speed"), "--", color="tab:orange", lw=1.2, label="Target speed"); ax.plot(t, f("measured_speed"), color="tab:blue", lw=1, label="Measured speed"); save(fig, ax, "Lab07_speed")
    fig, ax = new("pitch angle and pitch target", "Angle (deg)")
    ax.plot(t, f("pitch_deg"), color="tab:blue", lw=1, label="Pitch angle"); ax.plot(t, f("pitch_target_deg"), "--", color="tab:orange", lw=1.2, label="Pitch target"); save(fig, ax, "Lab07_pitch")
    fig, ax = new("PID output", "PID output (duty)")
    ax.plot(t, f("pid_output"), color="tab:green", lw=1); save(fig, ax, "Lab07_pid_output", False)
    fig, ax = new("left and right PWM", "PWM duty")
    ax.plot(t, f("left_pwm"), color="tab:purple", lw=1, label="Left PWM"); ax.plot(t, f("right_pwm"), color="tab:orange", lw=1, label="Right PWM"); save(fig, ax, "Lab07_pwm")

stat, drive = sys.argv[1], sys.argv[2]
make(drive, "forward and reverse run 12/07 14:01", "")
make(stat, "stationary run 12/07 13:04", "_stationary")
