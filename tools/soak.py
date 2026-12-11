#!/usr/bin/env python3
"""Multi-day soak of the hotel board from the bench Mac.

  tools/soak.py run DIR [--stimulus] [--hotel NAME]
        log health/boot/online from MQTT, count ROS messages, stop the zenoh router on a schedule, and
        with --stimulus drive the A2D test board (tools/soak_stimulus.py, owner approval required);
        runs until killed. The broker, board, test board and ROS 2 environment are discovered
        (tools/hh_discover.py); --hotel picks a board when several are online.
  tools/soak.py report DIR   summarise the logs written by `run`

Outage schedule: a 120 s router stop every 4 h, and a 20 min stop once a day (12 h after start). Outages are
injected only when the router is this repository's container (hh_lyrical-router-1): a router the script did
not start may carry other systems and is never stopped.
Everything is appended to DIR as plain text so the report can be run at any time."""
import atexit
import json
import os
import signal
import subprocess
import sys
import time
from collections import Counter
from datetime import datetime, timezone

FW = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, f"{FW}/tools")
import hh_discover  # noqa: E402

BROKER = NS = ROOT = None
ROUTER = "hh_lyrical-router-1"
SHORT_OUTAGE_S, SHORT_EVERY_S = 120, 4 * 3600
LONG_OUTAGE_S, LONG_EVERY_S, LONG_FIRST_S = 1200, 24 * 3600, 12 * 3600

if os.path.exists(f"{os.environ['HOME']}/.colima/default/docker.sock"):
    os.environ.setdefault("DOCKER_HOST", f"unix://{os.environ['HOME']}/.colima/default/docker.sock")


def now():
    return datetime.now().strftime("%Y-%m-%dT%H:%M:%S")


def router_is_ours():
    r = subprocess.run(["docker", "inspect", "-f", "{{.State.Running}}", ROUTER], capture_output=True, text=True)
    return r.returncode == 0 and r.stdout.strip() == "true"


def run(d, stimulus=False, want=None):
    global BROKER, NS, ROOT
    s = hh_discover.discover(want, test_board=stimulus)
    BROKER, NS, ROOT = s.broker, s.ns, s.root
    outages = router_is_ours()
    os.makedirs(d, exist_ok=True)
    ev = open(f"{d}/events.log", "a", buffering=1)

    def log(msg):
        ev.write(f"{now()} {msg}\n")

    procs = []
    procs.append(subprocess.Popen(
        ["mosquitto_sub", "-h", BROKER, "-F", "%I %p", "-t", f"{ROOT}/status/health"],
        stdout=open(f"{d}/health.jsonl", "a"), stderr=subprocess.DEVNULL))
    procs.append(subprocess.Popen(
        ["mosquitto_sub", "-h", BROKER, "-F", "%I %t %p", "-t", f"{ROOT}/status/boot",
         "-t", f"{ROOT}/status/online", "-t", f"{ROOT}/event/#"],
        stdout=open(f"{d}/mqtt_events.log", "a"), stderr=subprocess.DEVNULL))
    if s.ros_container:
        counter = s.ros[:-1] + ["--name", "hh_soak_counter", "-e", "PYTHONUNBUFFERED=1", "ros",
                                "python3", "/fw/tools/soak_ros_counter.py", NS]
    else:
        counter = s.ros + ["python3", "-u", f"{FW}/tools/soak_ros_counter.py", NS]
    procs.append(subprocess.Popen(counter, stdout=open(f"{d}/ros.jsonl", "a"), stderr=open(f"{d}/ros.err", "a")))
    if stimulus:
        procs.append(subprocess.Popen([sys.executable, f"{FW}/tools/soak_stimulus.py"], env=dict(os.environ, HH_TB=s.tb),
                                      stdout=open(f"{d}/stimulus.log", "a"), stderr=subprocess.STDOUT))

    def cleanup(*_):
        if outages:
            subprocess.call(["docker", "start", ROUTER], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        if s.ros_container:
            subprocess.call(["docker", "rm", "-f", "hh_soak_counter"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        for p in procs:
            p.send_signal(signal.SIGINT)  # rclpy exits on SIGINT, not SIGTERM
        for p in procs:
            try:
                p.wait(timeout=5)
            except subprocess.TimeoutExpired:
                p.kill()
        log("soak stopped")
        sys.exit(0)

    atexit.register(lambda: None)
    signal.signal(signal.SIGTERM, cleanup)
    signal.signal(signal.SIGINT, cleanup)
    log(f"soak started pid={os.getpid()} ns={NS} broker={BROKER} hotel={s.hotel} stimulus={stimulus}")
    if not outages:
        log(f"router outages disabled: {ROUTER} is not running, the router in use is not this script's to stop")

    t0 = time.time()
    next_short, next_long = t0 + SHORT_EVERY_S, t0 + LONG_FIRST_S
    while True:
        time.sleep(30)
        t = time.time()
        if not outages:
            pass
        elif t >= next_long:
            outage(log, LONG_OUTAGE_S, "long")
            next_long += LONG_EVERY_S
            next_short = max(next_short, time.time() + SHORT_EVERY_S)
        elif t >= next_short:
            outage(log, SHORT_OUTAGE_S, "short")
            next_short += SHORT_EVERY_S
        for p in procs:
            if p.poll() is not None:
                log(f"helper exited rc={p.returncode}: {' '.join(p.args[:3])}")


def outage(log, seconds, kind):
    log(f"router stop ({kind}, {seconds}s)")
    subprocess.call(["docker", "stop", ROUTER], stdout=subprocess.DEVNULL)
    time.sleep(seconds)
    subprocess.call(["docker", "start", ROUTER], stdout=subprocess.DEVNULL)
    log(f"router start ({kind})")


def report(d):
    health = []
    for line in open(f"{d}/health.jsonl"):
        try:
            ts, p = line.rstrip("\n").split(" ", 1)
            h = json.loads(p)
            h["_ts"] = ts
            health.append(h)
        except ValueError:
            continue
    events = open(f"{d}/events.log").read().splitlines()
    mqtt_ev = open(f"{d}/mqtt_events.log").read().splitlines() if os.path.exists(f"{d}/mqtt_events.log") else []
    ros = [json.loads(l) for l in open(f"{d}/ros.jsonl") if l.startswith("{")]

    outages = []
    start = None
    for e in events:
        if "router stop" in e:
            start = e[:19]
        elif "router start" in e and start:
            outages.append((start, e[:19]))
            start = None

    def in_outage(ts, pad_s=90):
        # ros.jsonl times come from the container clock (UTC); events.log is local time
        t = datetime.fromisoformat(ts[:19]).replace(tzinfo=timezone.utc).timestamp()
        for a, b in outages:
            if datetime.fromisoformat(a).timestamp() - pad_s <= t <= datetime.fromisoformat(b).timestamp() + pad_s:
                return True
        return False

    print(f"== soak report for {d}")
    if health:
        boots = Counter(h["boot_id"] for h in health)
        first, last = health[0], health[-1]
        print(f"health samples {len(health)}  {first['_ts'][:19]} .. {last['_ts'][:19]}")
        print(f"boot_ids {dict(boots)}  (more than one = the board rebooted)")
        print(f"uptime_s last {last['uptime_s']}  max {max(h['uptime_s'] for h in health)}")
        print(f"heap internal_free first {first['heap']['internal_free']} last {last['heap']['internal_free']}  "
              f"min-ever {min(h['heap']['internal_min'] for h in health)}")
        z, m, s = last["zenoh"], last["mqtt"], last["sampler"]
        print(f"zenoh state {z['state']} reconnects {z['reconnects']} pub_fail {z['pub_fail']} rx_count {z['rx_count']} rx_drops {z['rx_drops']}")
        print(f"mqtt reconnects {m['reconnects']} pub_fail {m['pub_fail']}")
        print(f"sampler sweeps {s['sweeps']} overruns {s['overruns']} bus_errors {s['bus_errors']} bus_resets {s['bus_resets']} sweep_max_ms {max(h['sampler']['sweep_ms_max'] for h in health)}")
        print(f"zenoh seen down in {sum(1 for h in health if h['zenoh']['state'] != 'up')} samples, "
              f"mqtt disconnected in {sum(1 for h in health if not h['mqtt']['connected'])} samples")
    print(f"router outages {len(outages)}: " + ", ".join(f"{a[11:19]}-{b[11:19]}" for a, b in outages))
    boot_lines = [l for l in mqtt_ev if "/status/boot" in l]
    online = [l for l in mqtt_ev if "/status/online" in l]
    print(f"status/boot messages {len(boot_lines)}, online/offline transitions {len(online)}, events {len([l for l in mqtt_ev if '/event/' in l])}")
    if ros:
        clean = [r for r in ros if not in_outage(r["t"])]
        tot = sum(r["j2_analog"] for r in ros)
        print(f"ROS minutes {len(ros)} (clean {len(clean)}): j2_analog total {tot}, expected ~{len(ros) * 600} at 10 Hz")
        if clean:
            print(f"  clean minutes: j2_analog min/median {min(r['j2_analog'] for r in clean)}/"
                  f"{sorted(r['j2_analog'] for r in clean)[len(clean) // 2]}, "
                  f"max gap {max(r['max_gap_ms'] for r in clean)} ms, "
                  f"minutes with a gap > 2 s: {sum(1 for r in clean if r['max_gap_ms'] > 2000)}, "
                  f"max |stamp - receive| {max(r['max_stamp_offset_ms'] for r in clean)} ms, "
                  f"leak wet seen: {any(r['leak_wet_seen'] for r in clean)}")
        print(f"  leak total {sum(r.get('leak', r.get('j2_digital', 0)) for r in ros)}, diagnostics total {sum(r['diagnostics'] for r in ros)}")


if __name__ == "__main__":
    want = hh_discover.pop_hotel_arg(sys.argv)
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    if len(args) < 2 or args[0] not in ("run", "report"):
        print(__doc__)
        sys.exit(2)
    if args[0] == "report":
        report(args[1])
    else:
        run(args[1], stimulus="--stimulus" in sys.argv, want=want)
