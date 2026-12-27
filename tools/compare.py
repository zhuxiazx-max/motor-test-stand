"""Overlay saved motor tests (tools/tests/*.json) so motors can be compared.

    python compare.py            # also opened by the COMPARE button in viewer.py

Tick the tests on the left to show or hide them (the list is also the legend). The View button switches between everything-vs-throttle and the classic layout. All plots use the same axes
and the same test profile, so the curves are directly comparable.
"""
import glob
import json
import os
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.widgets import CheckButtons, Button

HERE = os.path.dirname(os.path.abspath(__file__))
files = sorted(glob.glob(os.path.join(HERE, "tests", "*.json")), key=os.path.getmtime)
tests = []
for p in files:
    try:
        with open(p) as f:
            d = json.load(f)
        is_kv = d.get("kv_test") or str(d.get("name", "")).startswith("kv_")      # KV tests have their own plot (Logs panel)
        if d.get("steps") and not is_kv and all("thrust_g" in x for x in d["steps"]):
            tests.append(d)
    except (OSError, ValueError):
        pass

fig = plt.figure(figsize=(15, 8))
fig.canvas.manager.set_window_title("Compare motor tests")
if not tests:
    fig.text(0.5, 0.5, "No saved prop tests yet.\nRun a test in viewer.py (RUN TEST) first.\n(KV tests are compared from the Logs panel.)", ha="center", va="center", fontsize=16)
    plt.show()
    raise SystemExit

ax_t = fig.add_axes([0.33, 0.55, 0.30, 0.38])
ax_e = fig.add_axes([0.68, 0.55, 0.30, 0.38])
ax_a = fig.add_axes([0.33, 0.08, 0.30, 0.38])
ax_b = fig.add_axes([0.68, 0.08, 0.30, 0.38])
AXES = (ax_t, ax_e, ax_a, ax_b)
for a_ in AXES:
    a_.grid(True)

# Two layouts, switched with a button. "throttle": everything against throttle %, so one throttle value reads
# across all four plots. "classic": thrust vs RPM, efficiency vs thrust, thrust and RPM vs throttle.
LAYOUTS = {
    "throttle": [("thrust_g", "thrust (g)", "Thrust vs throttle"), ("rpm", "RPM", "RPM vs throttle"),
                 ("current_a", "current (A)", "Current vs throttle (needs INA226)"),
                 ("g_per_w", "efficiency (g/W)", "Efficiency vs throttle (needs INA226)")],
    "classic": [("rpm|thrust_g", "thrust (g)", "Thrust vs RPM"), ("thrust_g|g_per_w", "efficiency (g/W)", "Efficiency vs thrust (needs INA226)"),
                ("thr|thrust_g", "thrust (g)", "Thrust vs throttle"), ("thr|rpm", "RPM", "RPM vs throttle")],
}
XLAB = {"rpm": "RPM", "thrust_g": "thrust (g)", "thr": "throttle %"}
mode = ["throttle"]


cmap = plt.get_cmap("tab10")
labels, entries, ln_series = [], [], []
for i, d in enumerate(tests):
    s = d["steps"]
    thr = [x["throttle_pct"] for x in s]
    thrust = [x["thrust_g"] for x in s]
    rpm = [x["rpm"] if x["rpm"] is not None else np.nan for x in s]
    style = "-" if d.get("complete", True) else "--"
    col = cmap(i % 10)
    lab = f'{d["name"]}  {d["date"][5:16]}' + ("" if d.get("complete", True) else "  [partial]")
    series = {"thr": thr, "thrust_g": thrust, "rpm": rpm}
    for k in ("current_a", "g_per_w"):                       # older tests have no INA226 data
        series[k] = [x[k] if x.get(k) is not None else np.nan for x in s]
    ln = [a_.plot([], [], style, marker="o", color=col)[0] for a_ in AXES]
    ln_series.append(series)
    labels.append(lab)
    entries.append(ln)

# The checklist doubles as the legend: each entry is drawn in the colour of its curves. It is only as tall as
# it needs to be (0.035 of the window per test), pinned to the top, so it never grows over the plots.
ch = min(0.80, 0.035 * len(labels) + 0.04)
cax = fig.add_axes([0.01, 0.92 - ch, 0.27, ch])
cax.set_title("Tests (tick to show; colour = curve)", fontsize=10)
chk = CheckButtons(cax, labels, [True] * len(labels))
for i, t in enumerate(chk.labels):
    t.set_fontsize(7)
    t.set_color(cmap(i % 10))
    t.set_fontweight("bold")


def apply_layout():
    for a_, (key, ylab, title) in zip(AXES, LAYOUTS[mode[0]]):
        xk, yk = key.split("|") if "|" in key else ("thr", key)
        a_.set(xlabel=XLAB.get(xk, "throttle %"), ylabel=ylab, title=title)
        for lines, ser in zip(entries, ln_series):
            lines[AXES.index(a_)].set_data(ser[xk], ser[yk])


def redraw(_=None):
    vis = chk.get_status()
    for lines, v in zip(entries, vis):
        for ln in lines:
            ln.set_visible(v)
    for a_ in AXES:
        a_.relim(visible_only=True)
        a_.autoscale_view()
    fig.canvas.draw_idle()


def toggle(_e):
    mode[0] = "classic" if mode[0] == "throttle" else "throttle"
    bmode.label.set_text("View: all vs throttle" if mode[0] == "throttle" else "View: classic")
    apply_layout()
    redraw()


def save(_e):
    out = os.path.join(HERE, "tests", "comparison.png")
    fig.savefig(out, dpi=130)
    print("saved", out)


chk.on_clicked(redraw)
bsave = Button(fig.add_axes([0.01, 0.03, 0.12, 0.05]), "Save PNG")
bsave.on_clicked(save)
bmode = Button(fig.add_axes([0.15, 0.03, 0.14, 0.05]), "View: all vs throttle")
bmode.on_clicked(toggle)
apply_layout()
redraw()
plt.show()
