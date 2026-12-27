"""Turn a viewer log (run_*.csv) into results: one averaged point per throttle step.

    python plot_run.py                 # newest run_*.csv in this folder
    python plot_run.py run_2026....csv

Writes <run>_summary.csv and <run>_plots.png (thrust, RPM, thrust vs RPM).
Works best on a `sweep` (stepped throttle). For each throttle step it skips the first
SETTLE_S seconds (ramp + motor spin-up) and averages the rest. Needs matplotlib + numpy.
"""
import csv
import glob
import os
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

SETTLE_S = 1.0          # ignore this long after each throttle change
MIN_TELEM = 50          # ignore RPM samples while telemetry is below this %

here = os.path.dirname(os.path.abspath(__file__))
runs = [p for p in glob.glob(os.path.join(here, "run_*.csv")) if not p.endswith("_summary.csv")]
path = sys.argv[1] if len(sys.argv) > 1 else max(runs, key=os.path.getmtime)

rows = []
with open(path, newline="") as f:
    for r in csv.DictReader(f):
        try:
            rows.append({k: float(v) for k, v in r.items() if v not in ("", None)})
        except (ValueError, TypeError):
            pass                                   # repeated header lines etc.
if not rows:
    sys.exit("no data rows in " + path)

# group consecutive rows with the same throttle setpoint
groups, cur = [], [rows[0]]
for r in rows[1:]:
    if r["throttle_set_pct"] == cur[-1]["throttle_set_pct"]:
        cur.append(r)
    else:
        groups.append(cur)
        cur = [r]
groups.append(cur)

summary = []
for g in groups:
    thr = g[0]["throttle_set_pct"]
    t0 = g[0]["time_ms"]
    g = [r for r in g if r["time_ms"] - t0 >= SETTLE_S * 1000 and r["throttle_out_pct"] == thr]
    if len(g) < 3 or thr <= 0:
        continue
    rpm = [r["rpm"] for r in g if r["rpm"] >= 0 and r["telem_ok_pct"] >= MIN_TELEM]
    thrust = [r["thrust_g"] for r in g]
    summary.append((thr, np.mean(thrust), np.std(thrust), np.mean(rpm) if rpm else np.nan, len(g)))

if not summary:
    sys.exit("no settled steps found - run a sweep, e.g.:  sweep 5 30 5 4000")

summary.sort(key=lambda r: r[0])        # slider steps arrive in any order: plot by throttle
s = np.array(summary)
base = os.path.splitext(path)[0]
with open(base + "_summary.csv", "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["throttle_pct", "thrust_g_mean", "thrust_g_std", "rpm_mean", "samples"])
    w.writerows(summary)

fig, ax = plt.subplots(1, 3, figsize=(15, 4.5))
ax[0].errorbar(s[:, 0], s[:, 1], s[:, 2], marker="o", capsize=3)
ax[0].set(xlabel="throttle %", ylabel="thrust (g)", title="Thrust vs throttle")
ax[1].plot(s[:, 0], s[:, 3], marker="o")
ax[1].set(xlabel="throttle %", ylabel="RPM", title="RPM vs throttle")
ax[2].plot(s[:, 3], s[:, 1], marker="o")
ax[2].set(xlabel="RPM", ylabel="thrust (g)", title="Thrust vs RPM")
for a in ax:
    a.grid(True)
fig.suptitle(os.path.basename(path))
fig.tight_layout()
fig.savefig(base + "_plots.png", dpi=130)
print("steps:", len(summary))
print("wrote", base + "_summary.csv")
print("wrote", base + "_plots.png")
