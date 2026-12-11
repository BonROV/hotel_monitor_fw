#!/usr/bin/env python3
"""Find the bench setup for the test scripts so none of them needs configuring.

  broker      the first reachable MQTT broker named in config/*.yaml
  hotel       the online hotel board's retained status/boot on that broker (address, namespace, site)
  test board  the A2D simulator's /status page on the hotel's /24
  ROS 2       this shell, else a local install plus an io_interfaces build whose type hash matches the
              firmware, else the container in tools/docker

With several hotel boards online, pass --hotel NAME to the script (a device name, namespace, IP or MAC
tail); with none given the script lists them and stops. HH_BROKER, HH_HOTEL, HH_NS, HH_TB and HH_ROS
override a discovered value. Run this file directly to print what would be used."""
import glob
import json
import os
import re
import shlex
import shutil
import socket
import subprocess
import sys
import threading
import urllib.request
from types import SimpleNamespace

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
COMPOSE = ["docker-compose", "-f", os.path.join(REPO, "tools/docker/compose.yaml"), "run", "--rm", "--no-deps", "ros"]


def _tcp_open(host, port, timeout=0.7):
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return True
    except OSError:
        return False


def _get_json(url, timeout=2):
    with urllib.request.urlopen(url, timeout=timeout) as r:
        return json.loads(r.read())


def _brokers():
    out = []
    if os.environ.get("HH_BROKER"):
        out.append(("HH_BROKER", os.environ["HH_BROKER"], 1883))
    for f in sorted(glob.glob(os.path.join(REPO, "config", "*.yaml"))):
        m = re.search(r"^\s*uri:\s*mqtt://([0-9.]+):(\d+)", open(f).read(), re.M)
        if m and (m.group(1), int(m.group(2))) not in [b[1:] for b in out]:
            out.append((os.path.basename(f), m.group(1), int(m.group(2))))
    return out


def _hotels_on(host, port):
    """Boot records of the hotel boards whose status/online is `online` on this broker."""
    r = subprocess.run(["mosquitto_sub", "-h", host, "-p", str(port), "-t", "#", "--retained-only", "-W", "2",
                        "-F", "%t %p"], capture_output=True, text=True)
    boots, online = {}, set()
    for line in r.stdout.splitlines():
        t, _, pl = line.partition(" ")
        if t.endswith("/status/online") and pl == "online":
            online.add(t[: -len("/status/online")])
        elif t.endswith("/status/boot"):
            try:
                boots[t[: -len("/status/boot")]] = json.loads(pl)
            except ValueError:
                pass
    return [b for root, b in sorted(boots.items()) if root in online and b.get("project") == "hotel_monitor_fw"]


def _describe(b):
    name = "hotel_" + b.get("mac", "").replace(":", "")[-6:]
    return f"{name}  ns {b.get('namespace')}  ip {b.get('ip')}  site {b.get('site')}  fw {b.get('fw_version')}"


def _matches(b, want):
    w = want.lower().lstrip("/")
    mac = b.get("mac", "").replace(":", "").lower()
    return w in (b.get("namespace", "").lstrip("/").lower(), b.get("ip"), "hotel_" + mac[-6:], mac[-6:], mac)


def _find_hotel(want):
    tried = []
    for src, host, port in _brokers():
        if not _tcp_open(host, port):
            tried.append(f"{host} ({src}): unreachable")
            continue
        found = _hotels_on(host, port)
        if want:
            found = [b for b in found if _matches(b, want)]
        if len(found) == 1:
            return host, found[0]
        if len(found) > 1:
            sys.exit(f"{len(found)} hotel boards are online on broker {host}. Run again with --hotel NAME:\n  "
                     + "\n  ".join(_describe(b) for b in found))
        tried.append(f"{host} ({src}): no {'matching ' if want else ''}hotel board online")
    sys.exit("no hotel board found. Brokers tried: " + "; ".join(tried))


def _find_test_board(hotel_ip):
    base = hotel_ip.rsplit(".", 1)[0]
    hits = []

    def probe(ip):
        try:
            if _tcp_open(ip, 80, 0.5) and str(_get_json(f"http://{ip}/status").get("device", "")).startswith("herc-simulator"):
                hits.append(ip)
        except Exception:  # noqa: BLE001
            pass

    ths = [threading.Thread(target=probe, args=(f"{base}.{i}",)) for i in range(1, 255)]
    for t in ths:
        t.start()
    for t in ths:
        t.join()
    if len(hits) != 1:
        sys.exit(f"expected one test board on {base}.0/24, found {sorted(hits)}; set HH_TB=http://<ip>")
    return "http://" + hits[0]


def _find_ros():
    def has_io(prefix):
        return subprocess.run(prefix + ["ros2", "pkg", "prefix", "io_interfaces"], capture_output=True).returncode == 0

    if shutil.which("ros2") and has_io([]):
        return [], "this shell"
    # only a workspace whose RawAnalogArray type hash is the one this firmware publishes (others receive nothing)
    hdr = open(os.path.join(REPO, "third_party/hh_ros_types/include/hh_ros_types.h")).read()
    want = re.search(r'"io_interfaces::msg::dds_::RawAnalogArray",\s*\\?\s*"([0-9a-f]{64})"', hdr)
    overlays = []
    for ov in sorted(glob.glob(os.path.expanduser("~/*/*/install/io_interfaces/share/io_interfaces/local_setup.bash"))):
        try:
            if want and want.group(1) in open(os.path.join(os.path.dirname(ov), "msg/RawAnalogArray.json")).read():
                overlays.append(ov)
        except OSError:
            pass
    for su in sorted(glob.glob("/opt/ros/*/setup.bash"), reverse=True):
        for ov in overlays:
            prefix = ["bash", "-c", f'source {shlex.quote(su)} && source {shlex.quote(ov)} && '
                      'export RMW_IMPLEMENTATION=rmw_zenoh_cpp && exec "$@"', "ros"]
            if has_io(prefix):
                return prefix, f"{su} + {ov}"
    return COMPOSE, "container (tools/docker/compose.yaml)"


def pop_hotel_arg(argv):
    """Remove `--hotel NAME` from argv and return NAME (or None)."""
    if "--hotel" in argv:
        i = argv.index("--hotel")
        if i + 1 >= len(argv):
            sys.exit("--hotel needs a name")
        want = argv[i + 1]
        del argv[i:i + 2]
        return want
    return None


def discover(want=None, test_board=True, ros=True):
    """Return broker, hotel (URL), ns, root, site, tb (URL or None), ros (command prefix or None), ros_container."""
    env = os.environ.get
    if env("HH_HOTEL") and env("HH_NS") and env("HH_BROKER"):
        broker, hotel, ns, site = env("HH_BROKER"), env("HH_HOTEL"), env("HH_NS"), "?"
    else:
        broker, boot = _find_hotel(want)
        hotel, ns, site = env("HH_HOTEL", "http://" + boot["ip"]), env("HH_NS", boot["namespace"]), boot.get("site")
    s = SimpleNamespace(broker=broker, hotel=hotel, ns=ns, root=ns.lstrip("/"), site=site, tb=None, ros=None,
                        ros_container=False)
    how = "not used"
    if test_board:
        s.tb = env("HH_TB") or _find_test_board(hotel.split("//")[1])
    if ros:
        s.ros, how = (shlex.split(env("HH_ROS")), "HH_ROS") if env("HH_ROS") else _find_ros()
        s.ros_container = s.ros is COMPOSE
    print(f"setup: site {site}, hotel {hotel} ns {ns}, broker {broker}, test board {s.tb}, ros2 via {how}", flush=True)
    return s


if __name__ == "__main__":
    discover(pop_hotel_arg(sys.argv))
