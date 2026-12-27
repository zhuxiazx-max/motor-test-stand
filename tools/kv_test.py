"""Headless bare-motor KV test (PROPS OFF).  Usage: python tools\\kv_test.py COM11 [top_pct] [name]

Opens the port (this resets the board), sets poles/shunt/max, runs `sweep 10 <top> 10 4000`
while sending the 'k' heartbeat, then computes KV = RPM / (V * throttle) per step and writes
tools\\tests\\kv_<name>_<time>.json/.png. Aborts (sends 's') on any error or Ctrl-C.
"""
import sys, time, json, os, threading
import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM11"
TOP = int(sys.argv[2]) if len(sys.argv) > 2 else 50
NAME = sys.argv[3] if len(sys.argv) > 3 else "bare"
POLES, SHUNT_MOHM, HOLD_MS, SETTLE_S = 12, 10, 4000, 1.5
HERE = os.path.dirname(os.path.abspath(__file__))

ser = serial.Serial(PORT, 115200, timeout=0.1)
alive = True


def send(c):
    ser.write((c + "\n").encode())


def hb():
    while alive:
        try:
            send("k")
        except Exception:
            pass
        time.sleep(0.2)


threading.Thread(target=hb, daemon=True).start()
header, rows, done = [], [], False
t0 = time.time()
stage = 0
buf = b""
try:
    while time.time() - t0 < 120 and not done:
        buf += ser.read(256)
        while b"\n" in buf:
            raw, buf = buf.split(b"\n", 1)
            line = raw.decode(errors="replace").strip()
            if not line:
                continue
            if line.startswith("#"):
                print(line)
                if "sweep done" in line:
                    done = True
                if "sweep aborted" in line or "WATCHDOG" in line or "ESTOP" in line or "not armed" in line:
                    raise RuntimeError(line)
                continue
            p = line.split(",")
            if not p[0].lstrip("-").isdigit():
                header = p
                send(f"p {POLES}"); send(f"shunt {SHUNT_MOHM}")
                t_hdr = time.time()
                continue
            if header and len(p) == len(header):
                def fl(x):
                    try:
                        return float(x)
                    except ValueError:
                        return 0.0
                rows.append(dict(zip(header, [fl(x) for x in p])))
        if not header and int(time.time() * 2) % 4 == 0:        # board did not reset: ask for the header
            send("h")
        if header and stage == 0 and time.time() - t_hdr > 6:    # ESC arming (3 s) + margin
            send(f"max {TOP}"); time.sleep(0.2); send("slew 200")
            send(f"sweep 10 {TOP} 10 {HOLD_MS}")
            stage = 1; n0 = len(rows)
            print("sweep started")
finally:
    try:
        send("s")
    except Exception:
        pass
    send("max 30")
    alive = False

if not done:
    sys.exit("sweep did not finish")
sw = rows[n0:]
steps = {}
for r in sw:
    steps.setdefault(r["throttle_set_pct"], []).append(r)
out = []
for thr in sorted(steps):
    g = steps[thr]
    ts = g[0]["time_ms"] + SETTLE_S * 1000
    g = [r for r in g if r["time_ms"] >= ts and r.get("telem_ok_pct", 0) >= 50 and r["rpm"] > 0]
    if thr <= 0 or len(g) < 5:
        continue
    m = lambda k: sum(r[k] for r in g) / len(g)
    rpm, v = m("rpm"), m("voltage_v")
    out.append(dict(throttle_pct=thr, rpm=rpm, voltage_v=v, current_a=m("current_a"), samples=len(g),
                    kv=rpm / (v * thr / 100) if v > 0 else None))
name = time.strftime(f"kv_{NAME}_%Y%m%d_%H%M%S")
json.dump(dict(name=NAME, kv_test=True, poles=POLES, steps=out), open(os.path.join(HERE, "tests", name + ".json"), "w"), indent=1)
for s in out:
    print(f"{s['throttle_pct']:5.0f} %  {s['rpm']:8.0f} rpm  {s['voltage_v']:.2f} V  {s['current_a']:.2f} A  KV {s['kv']:.0f}")
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
fig, ax = plt.subplots(figsize=(8, 5))
x = [s["throttle_pct"] for s in out]; y = [s["kv"] for s in out]
ax.plot(x, y, "o-", lw=2)
for a, b in zip(x, y):
    ax.annotate(f"{b:.0f}", (a, b), textcoords="offset points", xytext=(8, 8))
ax.axhline(27000, ls="--", c="gray"); ax.set_ylim(0, max(30000, max(y) * 1.15))
ax.set_xlabel("Throttle (%)"); ax.set_ylabel("KV = RPM / (V x throttle)"); ax.grid(alpha=.3)
ax.set_title(f"Bare-motor KV vs throttle ({NAME})")
fig.tight_layout(); fig.savefig(os.path.join(HERE, "tests", name + ".png"), dpi=130)
print("saved", name)
