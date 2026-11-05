#!/usr/bin/env python3
"""Write golden CDR encodings of the hotel firmware's ROS messages with rclpy.

Run inside the hh-lyrical container (rclpy + io_interfaces available):
    docker compose -f tools/docker/compose.yaml run --rm --no-deps ros python3 tools/docker/golden_cdr.py
Output: tests/golden/<name>.bin plus manifest.json. The host test tests/test_golden_cdr.c builds the
same messages with picoserdes and compares byte-for-byte, so the field values below are mirrored there.
"""
import json
import sys
from pathlib import Path

from rclpy.serialization import serialize_message
from builtin_interfaces.msg import Time
from std_msgs.msg import ColorRGBA, Header
from sensor_msgs.msg import Temperature
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from io_interfaces.msg import RawAnalog, RawAnalogArray, RawDigital, RawDigitalArray, RawPacket

OUT = Path(sys.argv[1] if len(sys.argv) > 1 else "/fw/tests/golden")

STAMP = Time(sec=1700000000, nanosec=500000000)


def header(frame_id: str) -> Header:
    return Header(stamp=STAMP, frame_id=frame_id)


messages = {
    "color_rgba": ColorRGBA(r=0.0, g=0.0, b=0.0, a=0.2),
    "raw_analog_array": RawAnalogArray(
        header=header(""),
        analogs=[
            RawAnalog(channel_id=0, type=0, scale=6.144, proportional_value=0.1627807),
            RawAnalog(channel_id=3, type=0, scale=6.144, proportional_value=-0.00012207),
        ]),
    "raw_digital_array": RawDigitalArray(
        header=header(""),
        digitals=[RawDigital(channel_id=0, state=True), RawDigital(channel_id=1, state=False)]),
    "raw_packet": RawPacket(
        header=header(""),
        data=[bytes([b]) for b in (0x42, 0x47, 0x46, 0x0D, 0x0A)]),
    "temperature": Temperature(header=header(""), temperature=29.41, variance=0.0),
    "diagnostic_array": DiagnosticArray(
        header=header(""),
        status=[DiagnosticStatus(
            level=bytes([0]), name="hotel_e19347: adc 0x48", message="ok", hardware_id="hotel_e19347",
            values=[KeyValue(key="present", value="true")])]),
}


def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    manifest = {}
    for name, msg in messages.items():
        blob = serialize_message(msg)
        (OUT / f"{name}.bin").write_bytes(blob)
        manifest[name] = {
            "type": f"{type(msg).__module__.split('.')[0]}/msg/{type(msg).__name__}",
            "length": len(blob),
            "hex": blob.hex(),
            "fields": str(msg),
        }
        print(f"{name:20s} {type(msg).__name__:18s} {len(blob):4d} bytes  {blob[:8].hex()}...")
    (OUT / "manifest.json").write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n")
    print(f"wrote {len(messages)} golden files to {OUT}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
