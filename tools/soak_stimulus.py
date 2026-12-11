#!/usr/bin/env python3
"""Drive the A2D test board (HH_TB, set by tools/soak.py from its discovery) with a fixed scenario for the soak, started by tools/soak.py.

Needs the owner's explicit approval each session: it energises the hotel's J3/J4 24 V rails and all
analog outputs. Scenario: J4 = 1, 2, 3, 4 V; J3 = 4 and 20 mA; J1 = 300 uA; UART mode 2 (Bender frames);
leak 1 toggles every 10 min so the WET/DRY path is exercised. The test board needs a heartbeat every
< 10 s and a run time <= 900 s, so the scenario is re-applied every 600 s. SIGTERM stops the outputs."""
import json
import os
import signal
import sys
import time
import urllib.request

TB = os.environ.get("HH_TB") or sys.exit("HH_TB not set: start this through tools/soak.py run DIR --stimulus")
REAPPLY_S = 600


def http(path, data=None, timeout=5):
    req = urllib.request.Request(TB + path, data=data, method="POST" if data is not None else "GET",
                                 headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        body = r.read()
    return json.loads(body) if body else {}


def scenario(leak1_wet):
    bender = [{"status": 1, "period_us": 100000, "high_us": 5000, "resistance_kohm": 50000}] * 4
    return {
        "power": True, "armed": True, "seconds": 900,
        "pressure": [{"enabled": True, "value": v} for v in (1.0, 2.0, 3.0, 4.0)],
        "level": [{"enabled": True, "value": 4.0}, {"enabled": True, "value": 20.0}],
        "temperature": {"enabled": True, "value": 300},
        "leaks": [leak1_wet, False, False, False, False],
        "uart_mode": 2,
        "bender": bender,
    }


def log(msg):
    print(time.strftime("%Y-%m-%dT%H:%M:%S"), msg, flush=True)


def stop(*_):
    try:
        http("/api/stop", data=b"")
        log("test board STOP sent")
    finally:
        sys.exit(0)


def main():
    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    wet = True
    next_apply = 0.0
    while True:
        now = time.time()
        if now >= next_apply:
            try:
                r = http("/api/config", data=json.dumps(scenario(wet)).encode())
                if isinstance(r, dict) and r.get("error"):
                    log(f"apply rejected: {r}")
                else:
                    log(f"applied scenario, leak1={'WET' if wet else 'DRY'}")
                wet = not wet
                next_apply = now + REAPPLY_S
            except Exception as e:  # noqa: BLE001
                log(f"apply error: {e}")
                next_apply = now + 30
        try:
            http("/api/heartbeat", data=b"")
        except Exception as e:  # noqa: BLE001
            log(f"heartbeat error: {e}")
        time.sleep(3)


if __name__ == "__main__":
    main()
