#!/usr/bin/env python3
"""Phase 10 acceptance: drive the A2D test board and check the hotel board's raw outputs.

Drives outputs on the test board -- run only with the owner's approval and the five
Jn->Jn cables fitted. Observes the hotel over HTTP (/api/snapshot, /api/status), MQTT (mosquitto_sub)
and ROS 2 (ros2 topic echo in the Lyrical container). Always sends /api/stop on exit. No setup arguments: the broker, hotel, test board and ROS 2
environment are discovered (tools/hh_discover.py).

usage: phase10_acceptance.py [--only analog,leaks,uart,power,ros] [--report out.md] [--hotel NAME]
"""
import argparse, ast, atexit, json, math, os, re, statistics, subprocess, sys, threading, time, urllib.request

# Nothing to configure: tools/hh_discover.py finds the broker, hotel, test board and ROS 2 environment.
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import hh_discover  # noqa: E402

TB = HOTEL = BROKER = NS = ROOT = ROS = None
ROS_CONTAINER = False


def discover(want):
    global TB, HOTEL, BROKER, NS, ROOT, ROS, ROS_CONTAINER
    d = hh_discover.discover(want)
    TB, HOTEL, BROKER, NS, ROOT, ROS, ROS_CONTAINER = d.tb, d.hotel, d.broker, d.ns, d.root, d.ros, d.ros_container


FS = 6.144
LSB = FS / 32768.0

results = []  # (test, pass/fail/note, detail)


def rec(test, ok, detail):
    tag = {True: "PASS", False: "FAIL", None: "NOTE"}[ok]
    results.append((test, tag, detail))
    print(f"[{tag}] {test}: {detail}", flush=True)


def http(url, data=None, timeout=5, ctype="application/json"):
    req = urllib.request.Request(url, data=data, method="POST" if data is not None else "GET")
    if data is not None:
        req.add_header("Content-Type", ctype)
    with urllib.request.urlopen(req, timeout=timeout) as r:
        body = r.read()
    try:
        return json.loads(body)
    except ValueError:
        return body


# ---------------------------------------------------------------- test board
BENDER = [{"status": 1, "period_us": 100000, "high_us": 5000, "resistance_kohm": 50000} for _ in range(4)]


def tb_cfg(power=False, armed=False, press=(None,) * 4, level=(None,) * 2, temp=None, leaks=(False,) * 5, uart=0):
    return {
        "power": power, "armed": armed, "seconds": 600,
        "pressure": [{"enabled": v is not None, "value": v if v is not None else 0} for v in press],
        "level": [{"enabled": v is not None, "value": v if v is not None else 4} for v in level],
        "temperature": {"enabled": temp is not None, "value": temp if temp is not None else 300},
        "leaks": list(leaks), "uart_mode": uart, "bender": BENDER,
    }


class TestBoard:
    def __init__(self):
        self._stop = threading.Event()
        self.t = threading.Thread(target=self._hb, daemon=True)
        self.t.start()
        atexit.register(self.stop)

    def _hb(self):
        while not self._stop.wait(3.0):
            try:
                http(TB + "/api/heartbeat", data=b"")
            except Exception as e:  # noqa: BLE001
                print("heartbeat error:", e, flush=True)

    def apply(self, cfg):
        t0 = time.time()
        r = http(TB + "/api/config", data=json.dumps(cfg).encode())
        t1 = time.time()
        if isinstance(r, dict) and r.get("error"):
            raise RuntimeError("test board rejected config: " + str(r))
        return t0, t1, r

    def stop(self):
        self._stop.set()
        try:
            http(TB + "/api/stop", data=b"")
            print("test board: STOP sent", flush=True)
        except Exception as e:  # noqa: BLE001
            print("test board STOP failed:", e, flush=True)

    def status(self):
        return http(TB + "/status")


# ---------------------------------------------------------------- hotel observers
def snapshot():
    return http(HOTEL + "/api/snapshot", timeout=3)


def health():
    return http(HOTEL + "/api/status", timeout=3)


def chan(snap, port, ch):
    return snap["analog"][port][f"ch{ch}"]


class Mqtt:
    """Background mosquitto_sub; lines are (recv_time, topic, payload_bytes)."""

    def __init__(self, *topics):
        args = ["mosquitto_sub", "-h", BROKER, "-F", "%t %x"]
        for t in topics:
            args += ["-t", t]
        self.p = subprocess.Popen(args, stdout=subprocess.PIPE, text=True)
        self.lines = []
        self.lock = threading.Lock()
        threading.Thread(target=self._rd, daemon=True).start()
        time.sleep(0.5)

    def _rd(self):
        for line in self.p.stdout:
            t, _, hx = line.rstrip("\n").partition(" ")
            with self.lock:
                self.lines.append((time.time(), t, bytes.fromhex(hx)))

    def since(self, t0, topic_sub=None):
        with self.lock:
            return [x for x in self.lines if x[0] >= t0 and (topic_sub is None or topic_sub in x[1])]

    def close(self):
        self.p.terminate()


def ros_echo(topic, field=None, timeout=40):
    cmd = ROS + ["ros2", "topic", "echo", "--once"] + (["--field", field] if field else []) + [topic]
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
    return r.stdout


def packet_bytes(echo_out):
    """ros2 topic echo --field data prints uint8[] as a Python list of bytes literals on one line."""
    for line in echo_out.splitlines():
        line = line.strip()
        if line.startswith("["):
            return b"".join(ast.literal_eval(line))
    return b""


def expected_counts(volts):
    return volts / LSB


def tol_counts(volts, rel=0.002, lsb=3):
    return abs(expected_counts(volts)) * rel + lsb


def wait_until(pred, timeout, period=0.05):
    t0 = time.time()
    while time.time() - t0 < timeout:
        try:
            v = pred()
            if v:
                return time.time() - t0, v
        except Exception:  # noqa: BLE001
            pass
        time.sleep(period)
    return None, None


def mean_raw(port, ch, n=20, period=0.1):
    vals, stat = [], set()
    for _ in range(n):
        c = chan(snapshot(), port, ch)
        stat.add(c["status"])
        if c["valid"]:
            vals.append(c["raw"])
        time.sleep(period)
    return (statistics.mean(vals) if vals else None), (statistics.pstdev(vals) if len(vals) > 1 else 0), stat, len(vals)


# ---------------------------------------------------------------- tests
def check_analog(label, port, ch, volts, rel=0.002, lsb=3):
    m, sd, stat, n = mean_raw(port, ch)
    if m is None:
        rec(f"{label} {port} ch{ch} {volts:.3f} V", False, f"no valid samples, status={sorted(stat)}")
        return
    exp = expected_counts(volts)
    tol = abs(exp) * rel + lsb
    err = m - exp
    rec(f"{label} {port} ch{ch} {volts:.3f} V", abs(err) <= tol,
        f"raw mean {m:.1f} (sd {sd:.1f}, n={n}) = {m*LSB:.4f} V; expected {exp:.0f} ±{tol:.0f}; err {err:+.1f} LSB")


def test_power_and_analog(tb):
    # baseline with the test board off: 0x4A/0x4B must be absent and nulls, J1 ~0 V valid
    s = snapshot()
    j4 = chan(s, "j4_analog", 0); j3 = chan(s, "j3_analog", 0); j1 = chan(s, "j1_analog", 0)
    rec("baseline 24 V off: j3/j4 absent, j1 valid", j4["status"] == "absent" and j3["status"] == "absent"
        and j4["raw"] is None and j1["valid"], f"j4={j4['status']} j3={j3['status']} j1 raw={j1['raw']}")

    # 24 V appears: time to valid
    cfg = tb_cfg(power=True, armed=True, press=(1.0, 2.0, 3.0, 4.0), level=(4.0, 20.0), temp=100)
    t0, t1, _ = tb.apply(cfg)
    dt, _ = wait_until(lambda: chan(snapshot(), "j4_analog", 0)["valid"] and chan(snapshot(), "j3_analog", 0)["valid"], 5.0)
    rec("24 V restore -> j3/j4 valid within 1.1 s", dt is not None and dt <= 1.1,
        f"{'%.2f s' % dt if dt is not None else 'timeout'} after config reply (apply took {t1-t0:.2f} s)")
    time.sleep(2.0)  # settle (sampling 10 Hz, test-board DAC/op-amp)

    for i, v in enumerate((1.0, 2.0, 3.0, 4.0)):
        check_analog("A", "j4_analog", i, v)
    for i, ma in enumerate((4.0, 20.0)):
        check_analog("A", "j3_analog", i, ma * 0.25)
    check_analog("A", "j1_analog", 0, 100e-6 * 2700.0, rel=0.01)   # 2.7 kOhm tolerance dominates

    # second point per channel
    tb.apply(tb_cfg(power=True, armed=True, press=(4.0, 3.0, 2.0, 1.0), level=(12.0, 12.0), temp=300))
    time.sleep(2.5)
    for i, v in enumerate((4.0, 3.0, 2.0, 1.0)):
        check_analog("B", "j4_analog", i, v)
    for i in range(2):
        check_analog("B", "j3_analog", i, 3.0)
    check_analog("B", "j1_analog", 0, 300e-6 * 2700.0, rel=0.01)

    tb.apply(tb_cfg(power=True, armed=True, press=(2.5, 0.5, 4.5, 5.0), level=(20.0, 4.0), temp=500))
    time.sleep(2.5)
    for i, v in enumerate((2.5, 0.5, 4.5, 5.0)):
        check_analog("C", "j4_analog", i, v)
    for i, ma in enumerate((20.0, 4.0)):
        check_analog("C", "j3_analog", i, ma * 0.25)
    check_analog("C", "j1_analog", 0, 500e-6 * 2700.0, rel=0.01)
    c = chan(snapshot(), "j4_analog", 3)
    rec("C j4 ch3 5.0 V flags", c["saturated"] is False, f"saturated={c['saturated']} over_vdd={c['over_vdd']} volts={c['volts']:.3f}")

    # disabled pressure channel outputs 0 V, disabled level is Hi-Z (ADC input floats: value undefined, must stay valid)
    tb.apply(tb_cfg(power=True, armed=True, press=(None, 2.0, None, None), level=(None, 12.0), temp=None))
    time.sleep(2.0)
    m_, sd_, st_, n_ = mean_raw("j4_analog", 0)
    rec("D disabled pressure ch0 (simulator drives 0 V)", None if m_ is not None and abs(m_) < 100 else False,
        f"raw mean {m_} (sd {sd_:.1f}) = {m_*LSB*1000 if m_ is not None else float('nan'):.1f} mV: the test board's output floor, hotel reports it as measured")
    c = chan(snapshot(), "j3_analog", 0)
    rec("D disabled level ch0 (Hi-Z) stays valid", c["valid"], f"status={c['status']} volts={c['volts']}")
    c = chan(snapshot(), "j1_analog", 0)
    rec("D temp disabled -> J1 ~0 V", c["valid"] and abs(c["raw"]) <= 8, f"raw={c['raw']}")


def test_power_loss(tb):
    tb.apply(tb_cfg(power=True, armed=True, press=(2.0, 2.0, 2.0, 2.0), level=(12.0, 12.0), temp=300))
    dt, _ = wait_until(lambda: chan(snapshot(), "j4_analog", 0)["valid"], 5.0)
    time.sleep(1.0)
    m = Mqtt(f"{ROOT}/j4_analog/ch0/state")
    t0 = time.time()
    http(TB + "/api/stop", data=b"")
    t1 = time.time()
    dt, snap = wait_until(lambda: (lambda s: s if not chan(s, "j4_analog", 0)["valid"] else None)(snapshot()), 5.0)
    c = chan(snap, "j4_analog", 0) if snap else None
    rec("24 V removal -> j4 invalid within 1 s", dt is not None and dt <= 1.0,
        f"{'%.2f s' % dt if dt is not None else 'timeout'} after stop reply; status={c['status'] if c else None} raw={c['raw'] if c else None}")
    time.sleep(2.5)
    msgs = [json.loads(p) for _, _, p in m.since(t1 + 1.5)]
    rec("MQTT j4 ch0 after loss: valid:false with nulls, never 0",
        bool(msgs) and all(x["valid"] is False and x["raw"] is None and x["volts"] is None for x in msgs),
        f"{len(msgs)} msgs, statuses {sorted({x['status'] for x in msgs})}")
    m.close()
    # ROS array omits invalid channels
    out = ros_echo(f"{NS}/j4_analog")
    ids = re.findall(r"channel_id: (\d+)", out)
    rec("ROS j4_analog with 24 V off: channels omitted", out.strip() != "" and not ids, f"channel_ids={ids} ({len(out)} B echoed)")
    # restore
    t0, t1, _ = tb.apply(tb_cfg(power=True, armed=True, press=(2.0, 2.0, 2.0, 2.0), level=(12.0, 12.0), temp=300))
    dt, _ = wait_until(lambda: chan(snapshot(), "j4_analog", 0)["valid"], 5.0)
    rec("24 V restore -> j4 valid within 1.1 s (2nd)", dt is not None and dt <= 1.1, f"{'%.2f s' % dt if dt is not None else 'timeout'}")


def test_ros_both_transports(tb):
    tb.apply(tb_cfg(power=True, armed=True, press=(1.0, 2.0, 3.0, 4.0), level=(4.0, 20.0), temp=300))
    time.sleep(2.5)
    m = Mqtt(f"{ROOT}/j4_analog/+/state", f"{ROOT}/j3_analog/+/state")
    t0 = time.time()
    out = ros_echo(f"{NS}/j4_analog")
    ids = [int(x) for x in re.findall(r"channel_id: (\d+)", out)]
    pv = [float(x) for x in re.findall(r"proportional_value: (-?[\d.e+-]+)", out)]
    sc = [float(x) for x in re.findall(r"scale: (-?[\d.e+-]+)", out)]
    ok = ids == [0, 1, 2, 3] and len(pv) == 4 and all(abs(p * s - v) <= 0.02 for p, s, v in zip(pv, sc, (1.0, 2.0, 3.0, 4.0)))
    rec("ROS j4_analog RawAnalogArray values", ok,
        f"ids={ids} volts={[round(p*s,4) for p,s in zip(pv,sc)]} scale={sc[:1]}")
    out = ros_echo(f"{NS}/j3_analog")
    pv = [float(x) for x in re.findall(r"proportional_value: (-?[\d.e+-]+)", out)]
    rec("ROS j3_analog 4/20 mA -> 1/5 V", len(pv) == 2 and abs(pv[0] * FS - 1.0) <= 0.02 and abs(pv[1] * FS - 5.0) <= 0.03,
        f"volts={[round(p*FS,4) for p in pv]}")
    # unbuffered + SIGINT so ros2 flushes its windows and exits cleanly inside the container
    hz = subprocess.run((ROS[:-1] + ["-e", "PYTHONUNBUFFERED=1", "ros"] if ROS_CONTAINER else ROS)
                        + ["timeout", "-s", "INT", "-k", "3", "12", "ros2", "topic", "hz", "-w", "50", f"{NS}/j4_analog"],
                        capture_output=True, text=True, timeout=60, env=dict(os.environ, PYTHONUNBUFFERED="1")).stdout
    rates = [float(x) for x in re.findall(r"average rate: ([\d.]+)", hz)]
    rec("ROS j4_analog rate ~10 Hz while MQTT publishes", bool(rates) and 9.5 <= rates[-1] <= 10.5, f"rates={rates}")
    mq = m.since(t0)
    per = {}
    for _, t, p in mq:
        per.setdefault(t, []).append(json.loads(p))
    ok = len(per) == 6 and all(all(x["valid"] for x in v) for v in per.values())
    rec("MQTT j3/j4 all 6 channels valid during ROS checks", ok,
        f"{len(mq)} msgs over {time.time()-t0:.0f} s on {len(per)} topics")
    m.close()


def test_leaks(tb):
    m = Mqtt(f"{ROOT}/leak/+/state", f"{ROOT}/event/leak")
    tb.apply(tb_cfg(power=True))  # power only, nothing armed
    time.sleep(2.0)
    base = snapshot()["leak"]
    wet0 = [base[f"ch{i}"]["wet_events"] for i in range(4)]
    rec("leaks all open -> all dry", all(c["label"] == "dry" for c in base.values()),
        " ".join(f"ch{i}={base[f'ch{i}']['volts']:.2f}V/{base[f'ch{i}']['label']}" for i in range(4)))
    exp_ch = [0, 1, 2, 3, 3]
    for i in range(5):
        leaks = [j == i for j in range(5)]
        t0, t1, _ = tb.apply(tb_cfg(power=True, leaks=leaks))
        dt, snap = wait_until(lambda: (lambda s: s if s["leak"][f"ch{exp_ch[i]}"]["state"] else None)(snapshot()), 3.0)
        time.sleep(1.5)
        lk = snapshot()["leak"]
        wet = [c for c in range(4) if lk[f"ch{c}"]["state"]]
        ev = [json.loads(p) for ts, t, p in m.since(t0) if t.endswith("event/leak")]
        ev_dt = (min(ts for ts, t, p in m.since(t0) if t.endswith("event/leak")) - t1) if ev else None
        rec(f"leak input {i+1} closed -> only ch{exp_ch[i]} WET within 0.5 s",
            dt is not None and dt <= 0.5 and wet == [exp_ch[i]],
            f"snapshot WET after {'%.2f s' % dt if dt is not None else 'timeout'} (apply {t1-t0:.2f} s); wet={wet}; "
            f"ch{exp_ch[i]} {lk[f'ch{exp_ch[i]}']['volts']:.3f} V; event/leak {len(ev)} msg(s)"
            f"{', first %.2f s after reply' % ev_dt if ev_dt is not None else ''}")
        t0, t1, _ = tb.apply(tb_cfg(power=True))
        dt, _ = wait_until(lambda: not snapshot()["leak"][f"ch{exp_ch[i]}"]["state"], 3.0)
        rec(f"leak input {i+1} opened -> ch{exp_ch[i]} DRY within 0.5 s", dt is not None and dt <= 0.5,
            f"{'%.2f s' % dt if dt is not None else 'timeout'}")
    lk = snapshot()["leak"]
    wet = [lk[f"ch{i}"]["wet_events"] - wet0[i] for i in range(4)]
    rec("wet_events counters after sweep (+1, +1, +1, +2)", wet == [1, 1, 1, 2],
        " ".join(f"ch{i}=+{wet[i]}" for i in range(4)))
    msgs = [json.loads(p) for _, t, p in m.since(0) if "/leak/" in t]
    rec("MQTT leak payloads never report wet with valid:false", all(x["valid"] for x in msgs), f"{len(msgs)} msgs")
    m.close()


def bender_frame(ch):
    body = f"BGF {ch} 1 100000 5000 50 50000 "
    return (body + "*%02X" % (sum(body.encode()) & 0xFF)).encode()


def test_uart(tb):
    h0 = health()["health"]["serial"]
    m = Mqtt(f"{ROOT}/j5_serial")
    tb.apply(tb_cfg(power=True, armed=True, uart=1))
    t0 = time.time()
    time.sleep(5.2)
    fr = [p for _, _, p in m.since(t0)]
    # 55 AA 00 FF 'H' 'E' 'R' 'C' 0D 0A with delimiters CR/LF/NUL stripped -> "55 AA" and "FF HERC" per burst
    exp = {bytes.fromhex("55aa"), bytes.fromhex("ff") + b"HERC"}
    rec("UART mode 1 (10-byte pattern, 500 ms): frames split at NUL/CR exactly", bool(fr) and set(fr) == exp and 16 <= len(fr) <= 24,
        f"{len(fr)} frames in 5 s, distinct={sorted(x.hex() for x in set(fr))}")
    out = ros_echo(f"{NS}/j5_serial", field="data")
    data = packet_bytes(out)
    rec("ROS RawPacket mode 1 frame bytes", data in exp, f"data={data.hex()}")

    tb.apply(tb_cfg(power=True, armed=True, uart=2))
    t0 = time.time()
    time.sleep(5.2)
    fr = [p for _, _, p in m.since(t0)]
    exp = {bender_frame(c) for c in range(4)}
    bad = [x for x in fr if x not in exp]
    rec("UART mode 2 (4 Bender frames / 500 ms): payload + checksum exact", bool(fr) and not bad and 32 <= len(fr) <= 48,
        f"{len(fr)} frames in 5 s, bad={len(bad)} sample={fr[0].decode(errors='replace') if fr else None}")
    out = ros_echo(f"{NS}/j5_serial", field="data")
    data = packet_bytes(out)
    rec("ROS RawPacket Bender frame bytes", data in exp, f"data={data.decode(errors='replace')}")
    tb.apply(tb_cfg(power=True))
    time.sleep(1.0)
    h1 = health()["health"]["serial"]
    # dropped_empty counts the empty frames between CR, LF and NUL delimiters (drop_empty: true), by design
    rec("serial counters: frames advanced, no overflow/ring/overlong drops", h1["frames"] > h0["frames"]
        and all(h1[k] == h0[k] for k in ("overflow_drops", "ring_drops", "dropped_overlong")),
        f"frames {h0['frames']}->{h1['frames']}, overflow/ring/overlong drops {[h1[k] for k in ('overflow_drops','ring_drops','dropped_overlong')]}, "
        f"dropped_empty {h0['dropped_empty']}->{h1['dropped_empty']} (expected: LF after CR and NUL after CRLF)")
    m.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", default="analog,power,ros,leaks,uart")
    ap.add_argument("--report")
    ap.add_argument("--hotel", help="which board, when several are online: device name, namespace, IP or MAC tail")
    a = ap.parse_args()
    discover(a.hotel)
    st = health()
    boot0 = st["boot"]["boot_id"]
    h0 = st["health"]
    print(f"hotel fw {st['boot']['fw_version']} boot {boot0} uptime {h0['uptime_s']} s; test board {TestBoard.status(None)['firmware'] if False else http(TB + '/status')['firmware']}")
    tb = TestBoard()
    try:
        for name in a.only.split(","):
            print(f"\n=== {name}", flush=True)
            {"analog": test_power_and_analog, "power": test_power_loss, "ros": test_ros_both_transports,
             "leaks": test_leaks, "uart": test_uart}[name](tb)
    finally:
        tb.stop()
    st = health()
    h1 = st["health"]
    rec("hotel stayed up (same boot_id), no overruns/bus errors/pub failures", st["boot"]["boot_id"] == boot0
        and h1["sampler"]["overruns"] == h0["sampler"]["overruns"] and h1["sampler"]["bus_errors"] == h0["sampler"]["bus_errors"]
        and h1["mqtt"]["pub_fail"] == h0["mqtt"]["pub_fail"] and h1["zenoh"]["pub_fail"] == h0["zenoh"]["pub_fail"],
        f"uptime {h1['uptime_s']} s, sweeps {h1['sampler']['sweeps']}, sweep max {h1['sampler']['sweep_ms_max']} ms, "
        f"bus_errors {h1['sampler']['bus_errors']}, bus_resets {h1['sampler']['bus_resets']}, adc errors "
        f"{ {k: v['errors'] for k, v in h1['adc'].items()} }, mqtt pub_fail {h1['mqtt']['pub_fail']}, zenoh pub_fail {h1['zenoh']['pub_fail']}")
    n_fail = sum(1 for r in results if r[1] == "FAIL")
    print(f"\n{len(results)} checks, {n_fail} failed")
    if a.report:
        with open(a.report, "w") as f:
            f.write(f"# Phase 10 acceptance {time.strftime('%Y-%m-%d %H:%M')} hotel {st['boot']['fw_version']}\n\n| Result | Test | Detail |\n|---|---|---|\n")
            for t, tag, d in results:
                f.write(f"| {tag} | {t} | {d} |\n")
    sys.exit(1 if n_fail else 0)


if __name__ == "__main__":
    main()
