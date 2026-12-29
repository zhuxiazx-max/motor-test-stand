"""Live viewer + one-button motor test for the motor stand, over USB serial.

    python -m pip install -r requirements.txt
    python viewer.py                 # finds the board by itself (or: python viewer.py COM11)

Live readouts and plots (Tkinter window), Tare / Cal / STOP, a command box, RUN TEST and KV TEST:
a fixed stepped throttle sweep that is analysed and saved to tools/tests/
so every motor gets the same plot. COMPARE overlays any saved tests.
"""
import sys
import os
import re
import json
import time
import subprocess
import threading
import collections
try:
    import numpy as np
    import serial
    import tkinter as tk
    import matplotlib
except ImportError as e:
    sys.exit("Missing Python package: %s\n\nInstall everything with:\n    python -m pip install -r requirements.txt\n"
             "(the serial package must be 'pyserial', not 'serial'; Tkinter comes with the python.org installer, "
             "on Linux: sudo apt install python3-tk)" % e.name)
if not hasattr(serial, "Serial"):
    sys.exit("The wrong 'serial' package is installed.\nFix:  python -m pip uninstall serial   then   python -m pip install pyserial")
from tkinter import ttk, messagebox
matplotlib.use("TkAgg")
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg



def pick_port():
    """COM port from the command line, else find the board: an ESP32-C3 shows up as USB 303A:1001
    (USB Serial/JTAG). One match = use it, several or none = a small window to choose / wait."""
    if len(sys.argv) > 1:
        return sys.argv[1]
    from serial.tools import list_ports

    def scan():
        ps = list(list_ports.comports())
        return ps, [p for p in ps if p.vid == 0x303A]
    ps, esp = scan()
    if len(esp) == 1:
        return esp[0].device
    bg, card, fg, mu, ac = "#111418", "#1e232b", "#e8eaed", "#8b93a1", "#4c9aff"
    w = tk.Tk()
    w.title("Motor stand - choose the board")
    w.configure(bg=bg)
    w.geometry("460x360")
    tk.Label(w, text="Motor stand", bg=bg, fg=fg, font=("Segoe UI Semibold", 15)).pack(anchor="w", padx=20, pady=(18, 0))
    msg = tk.Label(w, text="", bg=bg, fg=mu, font=("Segoe UI", 10), justify="left", anchor="w")
    msg.pack(fill="x", padx=20, pady=(4, 10))
    lb = tk.Listbox(w, bg=card, fg=fg, selectbackground=ac, selectforeground="white", relief="flat", bd=0,
                    highlightthickness=0, font=("Segoe UI", 11), activestyle="none")
    lb.pack(fill="both", expand=True, padx=20)
    chosen = [None]
    devs = []

    def refresh():
        ps, esp = scan()
        devs[:] = [p.device for p in ps]
        sel = lb.curselection()
        lb.delete(0, "end")
        for p in ps:
            lb.insert("end", f"{p.device}   {p.description}" + ("   <- ESP32-C3" if p.vid == 0x303A else ""))
        if len(esp) == 1:
            chosen[0] = esp[0].device
            w.destroy()
            return
        if esp:
            lb.selection_set(devs.index(esp[0].device))
            msg.config(text="More than one board found. Pick yours and press Connect.")
        elif ps:
            msg.config(text="No ESP32-C3 found. Plug the board in (USB), or pick a port by hand.")
        else:
            msg.config(text="No serial ports found. Plug the board in with a data USB cable.")
        w.after(1500, refresh)

    def go(_e=None):
        i = lb.curselection()
        if i:
            chosen[0] = devs[i[0]]
            w.destroy()
    tk.Button(w, text="Connect", command=go, bg=ac, fg="white", activebackground="#6aaeff", relief="flat", bd=0,
              font=("Segoe UI Semibold", 10), padx=14, pady=8, cursor="hand2").pack(anchor="e", padx=20, pady=14)
    lb.bind("<Double-1>", go)
    refresh()
    if chosen[0] is None:
        w.mainloop()
    if chosen[0] is None:
        sys.exit("No port chosen")
    return chosen[0]


PORT = pick_port()
HERE = os.path.dirname(os.path.abspath(__file__))
TESTS = os.path.join(HERE, "tests")
WINDOW = 600                       # samples kept on the live plot
SHUNT_MOHM = 10                    # INA226 module shunt (R010 = 10 mohm); sent on connect (0 = leave firmware default 2.0)
ILIMIT_A = 7.0                  # overcurrent trip in the firmware (INA226 current, ~50 ms); 0 = off. INA226 + 10 mohm reads max ~8.2 A
POLES = 12                      # motor magnets; sent to the firmware on connect (0 = leave default 14)
PLOT_COLS = ["thrust_g", "rpm", "raw"]   # first ones found in the header get plotted
THROTTLE_MAX = 30                  # manual slider range; keep <= the firmware cap (30 after every boot)

# --- the standard test: identical for every motor so the plots are comparable ---
THRUST_SIGN = 1                    # +1: prop blowing UP (thrust pushes the cell down, same as a press) reads positive; -1 for the old mounting (thrust pulled the cell up)
TEST_START = 10                    # % throttle of the first step
TEST_STEP = 10                     # % between steps
TEST_HOLD_MS = 4000                # time per step
TEST_SETTLE_S = 1.5                # ignored at the start of each step (ramp + spin-up)
TEST_BASELINE_S = 2.0              # motor stopped, measures the thrust zero
TEST_KICK_PCT = 0                # start kick before the sweep (tiny 1S motors need a jump to 30-40 %); 0 = off
TEST_KICK_S = 1.5                  # max time to wait for the motor to spin up after a kick
TEST_KICK_TRIES = (40, 40, 50)     # kick levels tried in turn until the motor spins; test aborted if none does
KICK_OK_RPM = 3000                 # "spinning" = telemetry RPM above this ...
KICK_OK_G = 1.0                    # ... or thrust above the zero by this much
TEST_COUNTDOWN_S = 3              # warning time before the motor starts
MIN_TELEM = 50                     # RPM samples below this telemetry % are ignored

try:
    ser = serial.Serial(PORT, 115200, timeout=0.1)
except serial.SerialException as e:
    _r = tk.Tk()
    _r.withdraw()
    messagebox.showerror("Motor stand", f"Cannot open {PORT}.\n\nIt is probably in use by another viewer, a terminal "
                         f"or the Arduino/IDF monitor. Close that and start again.\n\n{e}")
    sys.exit(1)
logname = time.strftime("run_%Y%m%d_%H%M%S.csv")
logf = open(os.path.join(HERE, logname), "w", buffering=1)

header = []
data = collections.defaultdict(lambda: collections.deque(maxlen=WINDOW))
latest = {}
messages = collections.deque(maxlen=500)     # firmware "#" lines, shown in a scrollable box
msg_total = [0]                              # lines ever received (the box shows the ones it has not drawn yet)
lock = threading.Lock()
running = True
last_h = [0.0]

test = {"active": False, "rows": [], "status": "", "end": threading.Event(), "not_armed": False}


link = {"up": True}               # False while the COM port is gone and we are trying to reopen it
ui = {"top": None}                 # text to put in the Top % box (applied on the GUI thread in refresh)


def send(cmd):
    try:
        ser.write((cmd + "\n").encode())
    except Exception:              # port dropped: reader() notices and reconnects
        pass


def reconnect():
    """COM port dropped (USB glitch, board reset): reopen it. The board resets when the port opens."""
    global ser, header
    link["up"] = False
    if test["active"]:             # the firmware watchdog stops the motor within 1.5 s
        test["result"] = "aborted"
        test["end"].set()
    test["status"] = f"ESP connection lost on {PORT} - reconnecting..."
    try:
        ser.close()
    except Exception:
        pass
    while running:
        try:
            ser = serial.Serial(PORT, 115200, timeout=0.1)
            break
        except Exception:
            time.sleep(0.5)
    with lock:
        header = []                # the board resets on open and sends a fresh header
        cap["value"] = 30          # firmware cap is back at its default after the reset
        cap["dirty"] = True
    ui["top"] = "30"
    link["up"] = True
    test["status"] = "Reconnected - the board was reset (throttle cap back to 30 %, ESC may need a power-cycle)"


def reader():
    global header
    buf = b""
    while running:
        try:
            buf += ser.read(256)
        except Exception:
            buf = b""
            reconnect()
            continue
        while b"\n" in buf:
            raw, buf = buf.split(b"\n", 1)
            line = raw.decode(errors="replace").strip()
            if not line:
                continue
            if line.startswith("#"):
                with lock:
                    messages.append(line)
                    msg_total[0] += 1
                if line.startswith(("# sweep aborted", "# WATCHDOG", "# OVERCURRENT", "# ESTOP")):
                    test["why"] = line
                if line.startswith("# sweep done"):
                    test["result"] = "done"
                    test["end"].set()
                elif line.startswith("# sweep aborted") or line.startswith("# WATCHDOG") or line.startswith("# OVERCURRENT") or line.startswith("# ESTOP"):
                    test["result"] = "aborted"
                    test["end"].set()
                if line.startswith("# not armed"):
                    test["not_armed"] = True
                    test["end"].set()
                continue
            parts = line.split(",")
            with lock:
                if not parts[0].lstrip("-").isdigit():   # header row
                    header = parts
                    logf.write(line + "\n")
                    if POLES:
                        send(f"p {POLES}")      # the firmware forgets it on every reset
                    if SHUNT_MOHM:
                        send(f"shunt {SHUNT_MOHM}")     # INA226 shunt value, also forgotten on reset
                    send(f"ilimit {ILIMIT_A}")          # overcurrent trip, also forgotten on reset
                    continue
                if not header:                      # connected after boot: ask for the header
                    now = time.time()
                    if now - last_h[0] > 1.0:
                        last_h[0] = now
                        send("h")
                    continue
                if len(parts) != len(header):
                    continue
                logf.write(line + "\n")
                row = {}
                for k, v in zip(header, parts):
                    try:
                        f = float(v)
                    except ValueError:
                        continue
                    if k == "thrust_g":
                        f *= THRUST_SIGN
                    row[k] = f
                    data[k].append(f)
                    latest[k] = f
                if test["active"]:
                    test["rows"].append(row)


def heartbeat():
    # The firmware cuts throttle if it hears nothing from the PC for 1.5 s.
    while running:
        try:
            send("k")
        except Exception:
            pass
        time.sleep(0.2)


threading.Thread(target=reader, daemon=True).start()
threading.Thread(target=heartbeat, daemon=True).start()


# ---------------------------------------------------------------- analysis
def summarize(rows, n_base):
    """rows: all rows of a test, the first n_base were taken with the motor stopped."""
    base = [r["thrust_g"] for r in rows[:n_base] if "thrust_g" in r]
    zero = float(np.mean(base)) if len(base) >= 5 else 0.0
    sweep = rows[n_base:]
    steps, group = [], []
    for r in sweep + [{"throttle_set_pct": -1.0, "time_ms": 0}]:   # sentinel closes the last group
        if group and r["throttle_set_pct"] != group[0]["throttle_set_pct"]:
            thr = group[0]["throttle_set_pct"]
            if thr > 0:
                at = [x["time_ms"] for x in group if x.get("throttle_out_pct") == thr]
                t0 = (at[0] if at else group[0]["time_ms"]) + TEST_SETTLE_S * 1000
                g = [x for x in group if x["time_ms"] >= t0]
                if len(g) >= 3:
                    th = [x["thrust_g"] - zero for x in g]
                    rp = [x["rpm"] for x in g if x["rpm"] >= 0 and x["telem_ok_pct"] >= MIN_TELEM]
                    pw = [x for x in g if x.get("voltage_v", 0) > 0]          # INA226 present?
                    volt = float(np.mean([x["voltage_v"] for x in pw])) if pw else None
                    amps = float(np.mean([x["current_a"] for x in pw])) if pw else None
                    watt = float(np.mean([x["power_w"] for x in pw])) if pw else None
                    mean_thrust = float(np.mean(th))
                    steps.append({
                        "throttle_pct": thr,
                        "voltage_v": volt, "current_a": amps, "power_w": watt,
                        "g_per_w": mean_thrust / watt if watt and watt >= 0.05 else None,
                        "thrust_g": mean_thrust, "thrust_std": float(np.std(th)),
                        "rpm": float(np.mean(rp)) if rp else None,
                        "rpm_std": float(np.std(rp)) if rp else None,
                        "telem_pct": float(np.mean([x["telem_ok_pct"] for x in g])),
                        "samples": len(g),
                    })
            group = []
        group.append(r)
    return zero, steps


def make_png(path, name, steps):
    has_p = any(s.get("power_w") is not None for s in steps)
    fig = Figure(figsize=(15, 9 if has_p else 4.6))
    axs = fig.subplots(2 if has_p else 1, 3)
    ax = list(axs[0]) if has_p else list(axs)
    thr = [s["throttle_pct"] for s in steps]
    thrust = [s["thrust_g"] for s in steps]
    rpm = [s["rpm"] if s["rpm"] is not None else np.nan for s in steps]
    ax[0].errorbar(thr, thrust, [s["thrust_std"] for s in steps], marker="o", capsize=3)
    ax[0].set(xlabel="throttle %", ylabel="thrust (g)", title="Thrust vs throttle")
    ax[1].plot(thr, rpm, marker="o")
    ax[1].set(xlabel="throttle %", ylabel="RPM", title="RPM vs throttle")
    ax[2].plot(rpm, thrust, marker="o")
    ax[2].set(xlabel="RPM", ylabel="thrust (g)", title="Thrust vs RPM")
    if has_p:
        nan = float("nan")
        cur = [s["current_a"] if s.get("current_a") is not None else nan for s in steps]
        pwr = [s["power_w"] if s.get("power_w") is not None else nan for s in steps]
        eff = [s["g_per_w"] if s.get("g_per_w") is not None else nan for s in steps]
        ax2 = list(axs[1])
        ax2[0].plot(thr, cur, marker="o")
        ax2[0].set(xlabel="throttle %", ylabel="current (A)", title="Current vs throttle")
        ax2[1].plot(thrust, pwr, marker="o")
        ax2[1].set(xlabel="thrust (g)", ylabel="power (W)", title="Power vs thrust")
        ax2[2].plot(thrust, eff, marker="o")
        ax2[2].set(xlabel="thrust (g)", ylabel="efficiency (g/W)", title="Efficiency vs thrust")
        ax += ax2
    for a in ax:
        a.grid(True)
    fig.suptitle(name)
    fig.tight_layout()
    fig.savefig(path, dpi=130)


def kv_fit(steps):
    """Bare-motor KV. RPM/(V*throttle) is not flat because the ESC has a start-up offset, so also fit
    RPM = KV * (V*throttle) + offset over the steps >= 20 %. Steps after the RPM saturates (the curve
    flattens: local slope < half of the first slope, e.g. an ESC/commutation limit) are left out."""
    pts = [(s["voltage_v"] * s["throttle_pct"] / 100, s["rpm"], s["throttle_pct"]) for s in steps
           if s.get("voltage_v") and s.get("rpm")]
    res = {"ratio": [{"throttle_pct": t, "kv": r / x} for x, r, t in pts]}
    use = [p for p in pts if p[2] >= 20]
    if len(use) >= 3:
        s0 = (use[1][1] - use[0][1]) / max(use[1][0] - use[0][0], 1e-9)
        keep = [use[0], use[1]]
        for a, b in zip(use[1:], use[2:]):
            if s0 > 0 and (b[1] - a[1]) / max(b[0] - a[0], 1e-9) < 0.5 * s0:
                res["saturated_from_pct"] = b[2]
                break
            keep.append(b)
        use = keep
    if len(use) >= 2:
        k, b = np.polyfit([p[0] for p in use], [p[1] for p in use], 1)
        res["kv_slope"], res["offset_rpm"] = float(k), float(b)
        res["fit_pcts"] = [p[2] for p in use]
    return res


def make_kv_png(path, name, steps, fit):
    fig = Figure(figsize=(17, 5))
    a1, a2, a3 = fig.subplots(1, 3)
    r = fit["ratio"]
    a1.plot([x["throttle_pct"] for x in r], [x["kv"] for x in r], marker="o")
    a1.set(xlabel="throttle %", ylabel="RPM / (V x throttle)", title="Ratio KV (not flat: ESC offset)")
    pts = [(s["voltage_v"] * s["throttle_pct"] / 100, s["rpm"]) for s in steps if s.get("voltage_v") and s.get("rpm")]
    sat = fit.get("saturated_from_pct")
    used = [p for p, st in zip(pts, [s_ for s_ in steps if s_.get("voltage_v") and s_.get("rpm")])
            if not sat or st["throttle_pct"] < sat]
    out_ = [p for p in pts if p not in used]
    a2.plot([p[0] for p in used], [p[1] for p in used], "o", label="measured")
    if out_:
        a2.plot([p[0] for p in out_], [p[1] for p in out_], "o", mfc="none", color="gray",
                label=f"RPM stops rising from {sat:.0f} % (left out of the fit)")
    if "kv_slope" in fit:
        xs = np.linspace(0, max(p[0] for p in pts) * 1.05, 10)
        a2.plot(xs, fit["kv_slope"] * xs + fit["offset_rpm"], "--",
                label=f"fit over {fit['fit_pcts']} %: KV {fit['kv_slope']:.0f}, offset {fit['offset_rpm']:.0f} rpm")
    a2.set(xlabel="V x throttle (V)", ylabel="RPM", title="RPM vs effective volts")
    a2.legend()
    # local KV between consecutive steps = d(RPM) / d(V x throttle): the real KV where the motor responds, ~0 at the ESC ceiling
    ok = [t for t in steps if t.get("voltage_v") and t.get("rpm")]
    lx, ly = [], []
    for t0, t1 in zip(ok, ok[1:]):
        dx = t1["voltage_v"] * t1["throttle_pct"] / 100 - t0["voltage_v"] * t0["throttle_pct"] / 100
        if dx > 1e-6:
            lx.append((t0["throttle_pct"] + t1["throttle_pct"]) / 2)
            ly.append((t1["rpm"] - t0["rpm"]) / dx)
    a3.plot(lx, ly, marker="o", color="tab:green")
    a3.axhline(0, color="gray", lw=0.8)
    a3.set(xlabel="throttle % (midpoint of the two steps)", ylabel="d(RPM) / d(V x throttle)",
           title="Local KV between steps (falls to 0 at the ESC ceiling)")
    for a in (a1, a2, a3):
        a.grid(True)
    fig.suptitle(name + "  (bare motor)")
    fig.tight_layout()
    fig.savefig(path, dpi=130)


def make_compare_png(paths, out):
    """One figure that overlays the chosen saved tests (6 panels, or 2 for bare-motor KV tests)."""
    docs = []
    for pth in paths:
        with open(pth) as f:
            docs.append(json.load(f))
    kvs = [bool(d.get("kv_test")) or d["name"].startswith("kv_") for d in docs]
    for d in docs:
        d.setdefault("date", "0000-00-00 00:00")
        if d.get("kv_test") or d["name"].startswith("kv_"):
            d["kv_fit"] = kv_fit(d["steps"])          # always recompute with the current rules
    if any(kvs) and not all(kvs):
        raise ValueError("Select either prop tests or KV tests, not a mix")
    nan = float("nan")
    names = [f'{d["name"]}  {d["date"][5:16]}' + ("" if d.get("complete", True) else " [partial]") for d in docs]
    cm = matplotlib.colormaps["tab10"]
    if all(kvs):
        fig = Figure(figsize=(13, 5.2))
        a1, a2 = fig.subplots(1, 2)
        for i, (d, n) in enumerate(zip(docs, names)):
            st = [x for x in d["steps"] if x.get("voltage_v") and x.get("rpm")]
            xs = [x["voltage_v"] * x["throttle_pct"] / 100 for x in st]
            a1.plot(xs, [x["rpm"] for x in st], "o-", color=cm(i % 10), label=n)
            a2.plot([x["throttle_pct"] for x in st], [x["rpm"] / v if v else nan for x, v in zip(st, xs)], "o-", color=cm(i % 10))
            k = (d.get("kv_fit") or {}).get("kv_slope")
            if k:
                a1.plot([0, max(xs)], [d["kv_fit"]["offset_rpm"], d["kv_fit"]["offset_rpm"] + k * max(xs)], "--", color=cm(i % 10), alpha=.6)
                names[i] = n + f"  (KV {k:.0f})"
        a1.set(xlabel="V x throttle (V)", ylabel="RPM", title="RPM vs effective volts (dashed: fit >= 20 %)")
        a2.set(xlabel="throttle %", ylabel="RPM / (V x throttle)", title="Ratio KV")
        a1.legend([l for l in a1.get_lines() if l.get_label() and not l.get_label().startswith("_")], names, fontsize=8)
        for a in (a1, a2):
            a.grid(True)
    else:
        fig = Figure(figsize=(16, 9))
        axs = fig.subplots(2, 3)
        titles = [("throttle %", "thrust (g)", "Thrust vs throttle"), ("throttle %", "RPM", "RPM vs throttle"),
                  ("RPM", "thrust (g)", "Thrust vs RPM"), ("throttle %", "current (A)", "Current vs throttle"),
                  ("thrust (g)", "power (W)", "Power vs thrust"), ("thrust (g)", "efficiency (g/W)", "Efficiency vs thrust")]
        for a, (xl, yl, t) in zip(axs.flat, titles):
            a.set(xlabel=xl, ylabel=yl, title=t)
            a.grid(True)
        for i, (d, n) in enumerate(zip(docs, names)):
            st = d["steps"]
            g = lambda k: [x[k] if x.get(k) is not None else nan for x in st]
            thr, th, rp, cu, pw, ef = (g("throttle_pct"), g("thrust_g"), g("rpm"), g("current_a"), g("power_w"), g("g_per_w"))
            ls = "-" if d.get("complete", True) else "--"
            c = cm(i % 10)
            for a, (x, y) in zip(axs.flat, [(thr, th), (thr, rp), (rp, th), (thr, cu), (th, pw), (th, ef)]):
                a.plot(x, y, ls, marker="o", color=c, label=n)
        axs[0, 0].legend(fontsize=8)
    fig.suptitle("Motor comparison: " + ", ".join(d["name"] for d in docs))
    fig.tight_layout()
    fig.savefig(out, dpi=130)


cap = {"value": 30, "dirty": False}


def set_cap(n):
    """Throttle cap in the firmware; the slider range follows (applied on the GUI thread in refresh)."""
    send(f"max {int(n)}")
    cap["value"] = int(n)
    cap["dirty"] = True


def run_test(kv=False):
    try:
        name = re.sub(r"[^A-Za-z0-9._-]+", "_", namebox.text.strip()) or "motor"
        if kv:
            name = "kv_" + name
        try:
            step = int(float(stepbox.text))
            if step not in (5, 10, 20):
                raise ValueError
        except ValueError:
            test["status"] = "Step % must be 5, 10 or 20"
            return
        start = step                                          # first step = one step (5/10/20 %)
        try:
            top = max(start, min(100, int(float(topbox.text))))
        except ValueError:
            test["status"] = "Top % must be a number"
            return
        top = start + ((top - start) // step) * step      # a whole number of steps
        if "thrust_g" not in latest:
            test["status"] = "No data yet - is the ESP connected?"
            return
        nsteps = (top - start) // step + 1
        test["end"].clear()
        for i in range(TEST_COUNTDOWN_S, 0, -1):
            test["status"] = (f"KV TEST '{name}' {start}-{top}% step {step} starts in {i} s - PROPS OFF, bare motor, STOP/space aborts"
                              if kv else f"TEST '{name}' {start}-{top}% step {step} starts in {i} s - prop guard on, STOP/space aborts")
            time.sleep(1)
        if test["end"].is_set():                            # STOP pressed during the countdown
            raise RuntimeError("stopped during the countdown")
        test["result"] = None
        test.pop("why", None)
        test["not_armed"] = False
        set_cap(top)
        send("log 20")
        time.sleep(0.3)
        with lock:
            test["rows"] = []
            test["active"] = True
        test["status"] = f"TEST '{name}': measuring thrust zero ({TEST_BASELINE_S:.0f} s)"
        time.sleep(TEST_BASELINE_S)
        with lock:
            n_base = len(test["rows"])
        n_skip = None
        if test["end"].is_set():                            # STOP pressed during the baseline
            raise RuntimeError("stopped before the motor started")
        if TEST_KICK_PCT > 0:                               # tiny motors only start from a high throttle jump
            with lock:
                base_th = [r["thrust_g"] for r in test["rows"][:n_base] if "thrust_g" in r]
            zero_now = float(np.mean(base_th)) if base_th else 0.0
            started = False
            for attempt, pct in enumerate(TEST_KICK_TRIES, 1):
                set_cap(max(top, pct))
                test["status"] = f"TEST '{name}': start kick {pct}% (try {attempt}/{len(TEST_KICK_TRIES)})"
                send("slew 5000")                           # instant jump, starts tiny motors more reliably
                time.sleep(0.1)
                send(f"t {pct}")
                t_k = time.time()
                while time.time() - t_k < TEST_KICK_S and not test["end"].is_set():
                    time.sleep(0.1)
                    with lock:
                        rpm_k = latest.get("rpm", -1)
                        th_k = latest.get("thrust_g", 0.0)
                    if rpm_k > KICK_OK_RPM or th_k - zero_now > KICK_OK_G:      # spinning
                        started = True
                        break
                if started:
                    time.sleep(0.5)                         # let it settle before the sweep
                    break
                send("t 0")
                time.sleep(1.0)
                if test["end"].is_set():
                    break
            send("slew 200")                                # normal ramp for the sweep
            if not started:
                send("s")
                raise RuntimeError(f"motor did not start after {len(TEST_KICK_TRIES)} kicks - test not saved")
            with lock:
                n_skip = len(test["rows"])                  # kick rows are not part of the sweep
        send(f"sweep {start} {top} {step} {TEST_HOLD_MS}")
        t_end = time.time() + nsteps * TEST_HOLD_MS / 1000 + 15
        while not test["end"].is_set() and time.time() < t_end:
            with lock:
                thr = latest.get("throttle_out_pct", 0)
                rpm = latest.get("rpm", -1)
            test["status"] = f"TEST '{name}': throttle {thr:.0f}% of {top}%   rpm {rpm:.0f}"
            time.sleep(0.2)
        aborted = test.get("result") != "done"
        why = test.pop("why", "") if aborted else ""
        time.sleep(0.5)
        with lock:
            test["active"] = False
            rows = list(test["rows"])
        if n_skip is not None:
            rows = rows[:n_base] + rows[n_skip:]
        send("s")
        set_cap(30)                        # back to the safe default cap
        ui["top"] = "30"                   # and the Top % box shows it
        capnote = "  | Top % reset to 30 (cap back to 30 %)"
        send("log 10")
        if test["not_armed"]:
            test["status"] = "Not armed yet - wait 3 s after power-up and try again" + capnote
            return
        zero, steps = summarize(rows, n_base)
        kvfit = kv_fit(steps) if kv else None
        if not steps:
            test["status"] = "Test produced no usable steps (aborted?)" + capnote
            return
        os.makedirs(TESTS, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        base = os.path.join(TESTS, f"{name}_{stamp}")
        pwm_tag = pwm_var.get().strip()
        if pwm_tag:
            name = f"{name}_{pwm_tag}kHz"
        doc = {"name": name, "esc_pwm_khz": pwm_tag or None, "date": time.strftime("%Y-%m-%d %H:%M:%S"), "poles": POLES, "zero_thrust_g": zero,
               "profile": {"start": start, "step": step, "top": top, "hold_ms": TEST_HOLD_MS,
                           "settle_s": TEST_SETTLE_S},
               "complete": not aborted and steps[-1]["throttle_pct"] == top, "steps": steps}
        if kv:
            doc["kv_test"] = True
            doc["kv_fit"] = kvfit
        with open(base + ".json", "w") as f:
            json.dump(doc, f, indent=1)
        if kv:
            make_kv_png(base + ".png", name, steps, kvfit)
        else:
            make_png(base + ".png", name, steps)
        test["status"] = f"Saved {os.path.basename(base)}.json + .png ({len(steps)} steps)" + \
                         ("" if doc["complete"] else "  [PARTIAL" + (f": {why.lstrip('# ')}" if why else ": stopped early") + "]") + capnote
    except Exception as e:                  # never leave the motor running because of a script error
        send("s")
        set_cap(30)
        ui["top"] = "30"
        test["status"] = f"TEST STOPPED: {e}  | Top % reset to 30"
    finally:
        test["active"] = False


def on_run(_e, kv=False):
    if test["active"] or ("starts in" in test["status"] and "TEST" in test["status"]):
        return
    threading.Thread(target=run_test, kwargs={"kv": kv}, daemon=True).start()


def on_compare(_e):
    subprocess.Popen([sys.executable, os.path.join(HERE, "compare.py")])


# ---------------------------------------------------------------- window (Tkinter)
C = {"bg": "#111418", "panel": "#181c22", "card": "#1e232b", "line": "#2a303a", "text": "#e8eaed",
     "muted": "#8b93a1", "accent": "#4c9aff", "ok": "#30a46c", "warn": "#f5a524", "danger": "#e5484d"}
F_UI, F_NUM = "Segoe UI", "Segoe UI Semibold"

root = tk.Tk()
root.title("Motor stand")
root.configure(bg=C["bg"])
root.geometry("1280x800")
root.minsize(1100, 700)


class Field:
    """Same `.text` interface the test code uses on its input boxes."""
    def __init__(self, var):
        self.var = var

    @property
    def text(self):
        return self.var.get()


def label(parent, text, size=9, color=None, font=None, **kw):
    return tk.Label(parent, text=text, bg=kw.pop("bg", parent["bg"]), fg=color or C["muted"],
                    font=(font or F_UI, size), anchor="w", **kw)


def button(parent, text, cmd, bg=None, fg=None, hover=None, bold=False, **kw):
    bg = bg or C["card"]
    hover = hover or C["line"]

    def run():
        try:
            cmd()
        finally:
            root.focus_set()          # never leave focus on a button: space must always mean STOP
    b = tk.Button(parent, text=text, command=run, bg=bg, fg=fg or C["text"], activebackground=hover,
                  activeforeground=fg or C["text"], relief="flat", bd=0, highlightthickness=0, takefocus=0,
                  font=(F_NUM if bold else F_UI, 10), cursor="hand2", padx=12, pady=7, **kw)
    b.bind("<Enter>", lambda e: b.config(bg=hover))
    b.bind("<Leave>", lambda e: b.config(bg=bg))
    return b


def entry(parent, var, width=8, on_commit=None):
    e = tk.Entry(parent, textvariable=var, width=width, bg=C["card"], fg=C["text"], insertbackground=C["text"],
                 relief="flat", bd=0, highlightthickness=1, highlightbackground=C["line"],
                 highlightcolor=C["accent"], font=(F_UI, 10), justify="right")
    if on_commit:
        e.bind("<Return>", lambda ev: (on_commit(var.get()), root.focus_set()))
        e.bind("<FocusOut>", lambda ev: on_commit(var.get()))
    return e


def section(parent, title):
    f = tk.Frame(parent, bg=C["panel"])
    f.pack(fill="x", padx=16, pady=(14, 0))
    label(f, title.upper(), 8, C["muted"], F_NUM).pack(fill="x", pady=(0, 6))
    return f


def row(parent, text, widget_fn):
    r = tk.Frame(parent, bg=C["panel"])
    r.pack(fill="x", pady=3)
    label(r, text, 10, C["text"]).pack(side="left")
    w = widget_fn(r)
    w.pack(side="right")
    return r


# ---- layout: sidebar | main
side = tk.Frame(root, bg=C["panel"], width=300)
side.pack(side="left", fill="y")
side.pack_propagate(False)
main = tk.Frame(root, bg=C["bg"])
main.pack(side="left", fill="both", expand=True)

# ---- sidebar: title, STOP, then grouped controls
hdr = tk.Frame(side, bg=C["panel"])
hdr.pack(fill="x", padx=16, pady=(16, 0))
label(hdr, "Motor stand", 15, C["text"], F_NUM).pack(side="left")
conn = label(hdr, "● connecting", 9, C["muted"])
conn.pack(side="right")


def do_stop(_e=None):
    send("s")
    if test["active"] or "starts in" in test["status"]:
        test["end"].set()                       # also ends a test that is still in its kick phase
    thr_var.set(0)


stop_btn = button(side, "STOP   (space)", do_stop, bg=C["danger"], hover="#f2555a", fg="white", bold=True)
stop_btn.config(font=(F_NUM, 12), pady=12)
stop_btn.pack(fill="x", padx=16, pady=(14, 0))

sec = section(side, "Throttle")
thr_var = tk.IntVar(value=0)
thr_lbl = label(sec, "0 %", 22, C["text"], F_NUM)
thr_lbl.pack(fill="x")
last_t = [0.0]


def on_slider(v):
    thr_lbl.config(text=f"{int(float(v))} %")
    if test["active"]:
        return
    now = time.time()
    if now - last_t[0] > 0.1:                  # limit the command rate while dragging
        last_t[0] = now
        send(f"t {int(float(v))}")


thr_scale = tk.Scale(sec, from_=0, to=THROTTLE_MAX, orient="horizontal", variable=thr_var, command=on_slider,
                     showvalue=0, bg=C["panel"], troughcolor=C["card"], activebackground=C["accent"],
                     highlightthickness=0, bd=0, sliderrelief="flat", sliderlength=22, width=14, takefocus=0)
thr_scale.pack(fill="x", pady=(4, 0))
thr_scale.bind("<ButtonRelease-1>", lambda e: None if test["active"] else send(f"t {thr_var.get()}"))

sec = section(side, "Calibration")
r = tk.Frame(sec, bg=C["panel"])
r.pack(fill="x")
button(r, "Tare", lambda: send("tare")).pack(side="left")
cal_var = tk.StringVar(value="500")
button(r, "Cal", lambda: send("cal " + cal_var.get())).pack(side="right")
entry(r, cal_var, 6).pack(side="right", padx=8)
label(r, "g", 10, C["muted"]).pack(side="right")

sec = section(side, "Motor and limits")
mag_var = tk.StringVar(value=str(POLES))
il_var = tk.StringVar(value=f"{ILIMIT_A:g}")
top_var = tk.StringVar(value="30")


def on_mag(text):
    global POLES
    try:
        n = int(float(text))
        if n < 2 or n % 2:
            raise ValueError
    except ValueError:
        test["status"] = "Magnets must be an even number (e.g. 12 or 14)"
        return
    if n != POLES:
        POLES = n                   # sent again on every reconnect and stored in test files
        send(f"p {n}")
        test["status"] = f"Magnet count set to {n} (RPM = eRPM / {n // 2})"


def on_il(text):
    global ILIMIT_A
    try:
        a = float(text)
        if a < 0:
            raise ValueError
    except ValueError:
        test["status"] = "Max A must be a number (0 = off)"
        return
    if a != ILIMIT_A:
        ILIMIT_A = a                # sent again on every reconnect
        send(f"ilimit {a}")
        test["status"] = f"Overcurrent limit {a:g} A" if a else "Overcurrent limit OFF"


def on_top(text):
    try:
        n = int(max(5, min(100, float(text))))
    except ValueError:
        test["status"] = "Top % must be a number"
        return
    if n != cap["value"]:
        set_cap(n)
        test["status"] = f"Throttle cap set to {n} % (slider range 0-{n}); back to 30 % after a test or reboot"


row(sec, "Magnets", lambda p: entry(p, mag_var, 6, on_mag))
row(sec, "Overcurrent limit (A)", lambda p: entry(p, il_var, 6, on_il))
row(sec, "Top throttle (%)", lambda p: entry(p, top_var, 6, on_top))

sec = section(side, "Test")
name_var = tk.StringVar(value="motor1")
step_var = tk.IntVar(value=TEST_STEP)
pwm_var = tk.StringVar(value="")
row(sec, "Name", lambda p: entry(p, name_var, 16))
row(sec, "ESC PWM (kHz, label)", lambda p: entry(p, pwm_var, 6))
sr = tk.Frame(sec, bg=C["panel"])
sr.pack(fill="x", pady=3)
label(sr, "Step", 10, C["text"]).pack(side="left")
step_btns = {}


def pick_step(n):
    step_var.set(n)
    for k, b in step_btns.items():
        b.config(bg=C["accent"] if k == n else C["card"], fg="white" if k == n else C["text"])


for n in (20, 10, 5):
    b = button(sr, f"{n} %", lambda n=n: pick_step(n))
    b.config(padx=10, pady=4)
    b.pack(side="right", padx=(4, 0))
    step_btns[n] = b
    b.unbind("<Enter>")
    b.unbind("<Leave>")
pick_step(TEST_STEP)
namebox, topbox, stepbox = Field(name_var), Field(top_var), Field(step_var)

tr = tk.Frame(sec, bg=C["panel"])
tr.pack(fill="x", pady=(8, 0))
button(tr, "Run test", lambda: on_run(None), bg=C["accent"], hover="#6aaeff", fg="white", bold=True).pack(
    side="left", fill="x", expand=True)
button(tr, "KV test", lambda: on_run(None, kv=True), bold=True).pack(side="left", fill="x", expand=True, padx=(8, 0))
label(sec, "KV test is for a bare motor: props off.", 8, C["muted"]).pack(fill="x", pady=(4, 0))
button(sec, "Compare saved tests", lambda: on_compare(None)).pack(fill="x", pady=(8, 0))
button(sec, "Logs and tests...", lambda: open_logs()).pack(fill="x", pady=(8, 0))

sec = section(side, "Command")
cmd_var = tk.StringVar()


def on_cmd(text):
    text = text.strip()
    if text:
        send(text)
        cmd_var.set("")


ce = entry(sec, cmd_var, 20, None)
ce.config(justify="left")
ce.bind("<Return>", lambda ev: on_cmd(cmd_var.get()))
ce.pack(fill="x")


# ---- logs panel: every run CSV and saved test, open / show / delete
logs_win = [None]


def open_logs():
    if logs_win[0] is not None and logs_win[0].winfo_exists():
        logs_win[0].lift()
        return
    w = tk.Toplevel(root)
    logs_win[0] = w
    w.title("Logs and tests")
    w.configure(bg=C["bg"])
    w.geometry("820x560")
    st = ttk.Style(w)
    st.theme_use("clam")
    st.configure("L.Treeview", background=C["card"], fieldbackground=C["card"], foreground=C["text"],
                 rowheight=26, borderwidth=0, font=(F_UI, 10))
    st.configure("L.Treeview.Heading", background=C["panel"], foreground=C["muted"], relief="flat", font=(F_UI, 9))
    st.map("L.Treeview", background=[("selected", C["accent"])], foreground=[("selected", "white")])
    tree = ttk.Treeview(w, style="L.Treeview", columns=("kind", "date", "size"), selectmode="extended")
    tree.heading("#0", text="File", anchor="w")
    tree.heading("kind", text="Type", anchor="w")
    tree.heading("date", text="Modified", anchor="w")
    tree.heading("size", text="Size", anchor="e")
    tree.column("#0", width=380)
    tree.column("kind", width=110)
    tree.column("date", width=150)
    tree.column("size", width=80, anchor="e")
    bar = tk.Frame(w, bg=C["bg"])
    bar.pack(side="bottom", fill="x", padx=14, pady=12)
    info = label(bar, "", 9, C["muted"])
    info.pack(side="left")
    tree.pack(fill="both", expand=True, padx=14, pady=(14, 0))
    items = {}                                   # tree iid -> list of file paths (a saved test = its json + png)

    def fmt_size(n):
        return f"{n / 1024:.0f} KB" if n < 1048576 else f"{n / 1048576:.1f} MB"

    def fill():
        tree.delete(*tree.get_children())
        items.clear()
        runs = sorted((f for f in os.listdir(HERE) if re.match(r"run_.*\.csv$", f) and not f.endswith("_summary.csv")),
                      reverse=True)
        for f in runs:
            fp = os.path.join(HERE, f)
            rec = f == logname
            iid = tree.insert("", "end", text=f + ("   (recording now)" if rec else ""),
                              values=("run log", time.strftime("%Y-%m-%d %H:%M", time.localtime(os.path.getmtime(fp))),
                                      fmt_size(os.path.getsize(fp))))
            items[iid] = (None if rec else [fp], "run", fp)
        if os.path.isdir(TESTS):
            names = sorted({os.path.splitext(f)[0] for f in os.listdir(TESTS)
                            if f.endswith(".json") and not f.startswith("compare")}, reverse=True)
            for n in names:
                fs = [os.path.join(TESTS, n + e) for e in (".json", ".png") if os.path.exists(os.path.join(TESTS, n + e))]
                iid = tree.insert("", "end", text=n, values=(
                    "KV test" if n.startswith("kv_") else "test",
                    time.strftime("%Y-%m-%d %H:%M", time.localtime(os.path.getmtime(fs[0]))),
                    fmt_size(sum(os.path.getsize(x) for x in fs))))
                items[iid] = (fs, "test", os.path.join(TESTS, n + ".png"))
        if os.path.isdir(TESTS):
            for f in sorted((f for f in os.listdir(TESTS) if re.match(r"(comparison|compare).*\.png$", f)), reverse=True):
                fp = os.path.join(TESTS, f)
                iid = tree.insert("", "end", text=f, values=("comparison", time.strftime(
                    "%Y-%m-%d %H:%M", time.localtime(os.path.getmtime(fp))), fmt_size(os.path.getsize(fp))))
                items[iid] = ([fp], "image", fp)
        info.config(text=f"{len(items)} items")

    def sel():
        return [i for i in tree.selection() if i in items]

    def do_open(_e=None):
        for i in sel():
            files, kind, main_file = items[i]
            if kind in ("test", "image"):
                if os.path.exists(main_file):
                    os.startfile(main_file)
            else:                                            # run log: averaged plots via plot_run.py
                subprocess.Popen([sys.executable, os.path.join(HERE, "plot_run.py"), main_file])

    def do_compare():
        paths = [os.path.splitext(items[i][2])[0] + ".json" for i in sel() if items[i][1] == "test"]
        paths = [x for x in paths if os.path.exists(x)]
        if len(paths) < 2:
            messagebox.showinfo("Compare", "Select two or more saved tests (Ctrl or Shift + click).", parent=w)
            return
        try:
            out = os.path.join(TESTS, "comparison_" + time.strftime("%Y%m%d_%H%M%S") + ".png")
            make_compare_png(paths, out)
        except Exception as e:
            messagebox.showerror("Compare", str(e), parent=w)
            return
        fill()
        os.startfile(out)

    def do_show():
        for i in sel()[:1]:
            subprocess.Popen(["explorer", "/select,", os.path.normpath(items[i][2])])

    def do_delete():
        chosen = sel()
        rec = [i for i in chosen if items[i][0] is None]
        chosen = [i for i in chosen if items[i][0] is not None]
        if rec and not chosen:
            messagebox.showinfo("Logs", "The log being recorded now cannot be deleted.", parent=w)
            return
        if not chosen:
            return
        nfiles = sum(len(items[i][0]) for i in chosen)
        if not messagebox.askyesno("Delete", f"Permanently delete {len(chosen)} item(s) ({nfiles} files)?\n"
                                   "This cannot be undone.", icon="warning", parent=w):
            return
        for i in chosen:
            for fp in items[i][0]:
                try:
                    os.remove(fp)
                except OSError as e:
                    messagebox.showerror("Delete", f"{fp}\n{e}", parent=w)
        fill()

    button(bar, "Compare selected", do_compare, bg=C["ok"], hover="#3bbf80", fg="white").pack(side="right", padx=(8, 0))
    button(bar, "Open", do_open, bg=C["accent"], hover="#6aaeff", fg="white").pack(side="right", padx=(8, 0))
    button(bar, "Show in folder", do_show).pack(side="right", padx=(8, 0))
    button(bar, "Refresh", fill).pack(side="right", padx=(8, 0))
    button(bar, "Delete", do_delete, bg=C["danger"], hover="#f2555a", fg="white").pack(side="right", padx=(8, 0))
    tree.bind("<Double-1>", do_open)
    tree.bind("<Delete>", lambda e: do_delete())
    fill()


# ---- main: readout cards, plots, status
cards_f = tk.Frame(main, bg=C["bg"])
cards_f.pack(fill="x", padx=20, pady=(18, 0))
CARDS = [("thrust_g", "Thrust", "g", "{:.1f}"), ("rpm", "Speed", "rpm", "{:.0f}"),
         ("throttle_out_pct", "Throttle", "%", "{:.0f}"), ("voltage_v", "Voltage", "V", "{:.2f}"),
         ("current_a", "Current", "A", "{:.2f}"), ("power_w", "Power", "W", "{:.1f}"),
         ("eff", "Efficiency", "g/W", "{:.2f}"), ("telem_ok_pct", "Telemetry", "%", "{:.0f}")]
card_val = {}
for i, (key, name, unit, fmt) in enumerate(CARDS):
    cf = tk.Frame(cards_f, bg=C["card"])
    cf.grid(row=0, column=i, sticky="nsew", padx=(0 if i == 0 else 8, 0))
    cards_f.grid_columnconfigure(i, weight=1, uniform="c")
    label(cf, f"{name}  ({unit})", 8, C["muted"], bg=C["card"]).pack(fill="x", padx=12, pady=(10, 0))
    v = label(cf, "--", 20, C["text"], F_NUM, bg=C["card"])
    v.pack(fill="x", padx=12, pady=(0, 10))
    card_val[key] = v

status = label(main, "", 10, C["accent"])
status.pack(side="bottom", fill="x", padx=20, pady=(0, 6))
msg_frame = tk.Frame(main, bg=C["bg"])
msg_frame.pack(side="bottom", fill="x", padx=20, pady=(0, 2))
msgs = tk.Text(msg_frame, height=6, wrap="none", bg=C["bg"], fg=C["muted"], font=("Consolas", 8), relief="flat",
               highlightthickness=0, state="disabled")
msg_sy = tk.Scrollbar(msg_frame, orient="vertical", command=msgs.yview)
msg_sx = tk.Scrollbar(msg_frame, orient="horizontal", command=msgs.xview)
msgs.config(yscrollcommand=msg_sy.set, xscrollcommand=msg_sx.set)
msg_sy.pack(side="right", fill="y")
msg_sx.pack(side="bottom", fill="x")
msgs.pack(side="left", fill="x", expand=True)
msg_drawn = [0]                                   # how many of msg_total are already in the box

fig = Figure(figsize=(8, 5), dpi=100, facecolor=C["bg"])
canvas = FigureCanvasTkAgg(fig, master=main)
canvas.get_tk_widget().configure(bg=C["bg"], highlightthickness=0)
canvas.get_tk_widget().pack(fill="both", expand=True, padx=14, pady=(10, 4))
axes, lines = {}, {}
PLOT_LABEL = {"thrust_g": "Thrust (g)", "rpm": "Speed (rpm)", "raw": "Load cell (raw counts)"}


def ensure_axes():
    cols = [c for c in PLOT_COLS if c in header][:2]
    if not cols or axes:
        return
    for i, c in enumerate(cols):
        ax = fig.add_subplot(len(cols), 1, i + 1)
        ax.set_facecolor(C["panel"])
        for sp in ax.spines.values():
            sp.set_color(C["line"])
        ax.tick_params(colors=C["muted"], labelsize=8)
        ax.grid(True, color=C["line"], lw=0.6)
        ax.set_title(PLOT_LABEL.get(c, c), loc="left", color=C["text"], fontsize=10, pad=6)
        (ln,) = ax.plot([], [], color=C["accent"], lw=1.6)
        axes[c], lines[c] = ax, ln
    fig.subplots_adjust(left=0.07, right=0.985, top=0.93, bottom=0.06, hspace=0.35)


def on_key(e):
    if isinstance(root.focus_get(), tk.Entry):      # typing a space in a box must not STOP
        return
    do_stop()
    return "break"


root.bind_all("<space>", on_key)


def refresh():
    if not running:
        return
    with lock:
        ensure_axes()
        vals = dict(latest)
        msg_lines = list(messages)
        total = msg_total[0]
    if vals.get("power_w", 0.0) >= 0.5 and vals.get("thrust_g", 0.0) > 0:
        vals["eff"] = vals["thrust_g"] / vals["power_w"]
    have_ina = vals.get("voltage_v", 0) > 0
    for key, w in card_val.items():
        fmt = next(c[3] for c in CARDS if c[0] == key)
        if key in vals and (have_ina or key not in ("voltage_v", "current_a", "power_w", "eff")):
            w.config(text=fmt.format(vals[key]), fg=C["text"])
        else:
            w.config(text="--", fg=C["muted"])
    if have_ina and ILIMIT_A and vals.get("current_a", 0) >= 0.8 * ILIMIT_A:      # close to the trip
        card_val["current_a"].config(fg=C["danger"] if vals["current_a"] >= ILIMIT_A else C["warn"])
    if not link["up"]:
        conn.config(text="● disconnected", fg=C["danger"])
    elif "rpm" in vals or "thrust_g" in vals:
        conn.config(text=f"● {PORT}", fg=C["ok"])
    if ui["top"] is not None:                 # Top % box follows the firmware cap after a test / reconnect
        top_var.set(ui["top"])
        ui["top"] = None
    for c, ln in lines.items():
        y = list(data[c])
        ln.set_data(range(len(y)), y)
        axes[c].set_xlim(0, max(len(y), 10))
        if y:
            lo, hi = min(y), max(y)
            pad = max((hi - lo) * 0.1, 1.0)
            axes[c].set_ylim(lo - pad, hi + pad)
    if cap["dirty"]:                          # slider range follows the firmware cap
        cap["dirty"] = False
        thr_scale.config(to=cap["value"])
        if thr_var.get() > cap["value"]:
            thr_var.set(cap["value"])
    st = test["status"]
    status.config(text=st if link["up"] else "ESP disconnected - reconnecting...",
                  fg=C["warn"] if any(w in st for w in ("must be", "STOPPED", "lost", "Not armed", "No data"))
                  else C["accent"])
    new = total - msg_drawn[0]
    if new > 0:                               # append only the new lines; keep the view where the user scrolled it
        at_end = msgs.yview()[1] >= 0.999
        msgs.config(state="normal")
        msgs.insert("end", "\n".join(msg_lines[-min(new, len(msg_lines)):]) + "\n")
        if int(msgs.index("end-1c").split(".")[0]) > 600:      # keep the box small
            msgs.delete("1.0", "100.0")
        msgs.config(state="disabled")
        if at_end:
            msgs.see("end")
        msg_drawn[0] = total
    canvas.draw_idle()
    root.after(100, refresh)


def on_close():
    global running
    running = False
    try:
        send("s")        # always stop the motor when the viewer closes
    except Exception:
        pass
    root.destroy()


root.protocol("WM_DELETE_WINDOW", on_close)
root.after(100, refresh)
try:
    root.mainloop()
finally:
    running = False
    try:
        send("s")
    except Exception:
        pass
    ser.close()
    logf.close()
