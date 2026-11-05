#!/usr/bin/env python3
"""Verify every RIHS01 hash in a Pico-ROS generated type header against ROS type descriptions.

For each MSG_LIST entry `XTYPE(name, "pkg::msg::dds_::Type", "<hash>", ...)` the matching
`<share>/<pkg>/msg/<Type>.json` (installed by ROS or by the colcon build of io_interfaces) is loaded and the
`type_hashes[]` entry whose type_name is `pkg/msg/Type` must equal `RIHS01_<hash>`. The header must also contain
exactly the expected type set. Exit status is non-zero on any mismatch, missing file or unexpected type.
"""
import argparse
import json
import re
import sys
from pathlib import Path

EXPECTED = {
    "builtin_interfaces/Time",
    "std_msgs/Header", "std_msgs/ColorRGBA",
    "sensor_msgs/Temperature", "sensor_msgs/RelativeHumidity", "sensor_msgs/FluidPressure",
    "diagnostic_msgs/KeyValue", "diagnostic_msgs/DiagnosticStatus", "diagnostic_msgs/DiagnosticArray",
    "io_interfaces/RawAnalog", "io_interfaces/RawAnalogArray", "io_interfaces/RawAnalogStamped",
    "io_interfaces/RawDigital", "io_interfaces/RawDigitalArray", "io_interfaces/RawDigitalStamped",
    "io_interfaces/RawPacket",
}

ENTRY_RE = re.compile(
    r'\b(?:BTYPE|CTYPE|TTYPE)\(\s*(\w+),\s*\\?\s*"([A-Za-z0-9_]+)::msg::dds_::(\w+)",\s*\\?\s*"([0-9a-f]{64})"',
    re.S)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("header")
    ap.add_argument("--ros-share", default="/opt/ros/lyrical/share")
    ap.add_argument("--io-share", default="/ws/install/io_interfaces/share/io_interfaces")
    args = ap.parse_args()

    text = Path(args.header).read_text()
    entries = ENTRY_RE.findall(text)
    if not entries:
        print("error: no MSG_LIST entries found in", args.header)
        return 1

    found = set()
    bad = 0
    for cname, pkg, typ, h in entries:
        key = f"{pkg}/{typ}"
        found.add(key)
        if pkg == "io_interfaces":
            jpath = Path(args.io_share) / "msg" / f"{typ}.json"
        else:
            jpath = Path(args.ros_share) / pkg / "msg" / f"{typ}.json"
        if not jpath.exists():
            print(f"MISSING  {key:40s} {jpath}")
            bad += 1
            continue
        data = json.loads(jpath.read_text())
        want = None
        for th in data.get("type_hashes", []):
            if th.get("type_name") == f"{pkg}/msg/{typ}":
                want = th.get("hash_string")
        if want is None:
            print(f"NOHASH   {key:40s} no type_hashes entry for {pkg}/msg/{typ} in {jpath}")
            bad += 1
            continue
        got = "RIHS01_" + h
        if got == want:
            print(f"ok       {key:40s} {want}  ({cname})")
        else:
            print(f"MISMATCH {key:40s} header {got} != ros {want}")
            bad += 1

    missing = EXPECTED - found
    extra = found - EXPECTED
    for m in sorted(missing):
        print(f"ABSENT   {m} expected in header but not generated")
    for e in sorted(extra):
        print(f"EXTRA    {e} generated but not in the expected type list")
    bad += len(missing) + len(extra)

    print(f"{len(entries)} types checked, {bad} problem(s)")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
