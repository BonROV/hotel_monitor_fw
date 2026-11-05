# Hotel monitor firmware (`hotel_monitor_fw`)

Sensor-agnostic housekeeping firmware for the Herc Hotel rev-c carrier (Waveshare ESP32-P4-Nano).
It publishes raw, uncalibrated port data as `io_interfaces` messages over ROS 2 (Pico-ROS / zenoh-pico to
`rmw_zenohd`) and over MQTT. Calibration happens topside.

## Layout

| Path | Contents |
|---|---|
| `main/` | boot sequence, Kconfig, embedded web page (`index.html`) |
| `app/` | portable logic and the ADS1115 driver: no SDK headers, host-tested |
| `bsp/` | ESP-IDF side: board pins, tasks, MQTT, zenoh, HTTP, OTA, camera |
| `third_party/` | vendored code and the ROS stack submodule (`picoros`: the picoros-espidf-component, which nests Pico-ROS + zenoh-pico + Micro-CDR), with `VENDOR.md` (sources, pins, licences) |
| `config/` | `default.yaml` plus one overlay per site (`bench.yaml`, `nautilus.yaml`) |
| `tests/` | host unit tests and golden CDR files |
| `tools/` | `env.sh`, `check.sh`, ROS type generation and the Lyrical/rmw_zenohd container, soak and acceptance drivers |
| `docs/` | `DESIGN.md` (hardware, configuration, interfaces, timing, test evidence), `ROS_TRANSPORT.md` (ROS stack provenance and internals), `MIGRATION.md` (updating and recovering boards), `TOPSIDE_CHANGES.md`, acceptance report |

## Build and test

ESP-IDF v5.5.1 at `~/esp/esp-idf-v5.5.1` (`./install.sh esp32p4`, Python 3.12). Host tests need `cmake`,
`ninja` and `clang-format`. The ROS 2 harness under `tools/docker/` needs colima + docker. The ROS stack is a
git submodule with two more levels of nested submodules: clone with `--recurse-submodules --shallow-submodules`, or run
`git submodule update --init --recursive` in an existing checkout (the build stops with that message otherwise).

```sh
source tools/env.sh                   # IDF environment with the Python 3.12 venv
idf.py -DHH_SITE=bench build          # HH_SITE = a file in config/, or empty for none
tools/check.sh                        # clang-format, host tests, firmware build, partition table check
```

## Updating a board

Boards update over Ethernet. Serve `build/` and send the URL:

```sh
python3 -m http.server 8070 --bind <host-ip> --directory build
mosquitto_pub -h <broker> -q 1 -t '<root>/cmd/ota' -m '{"url":"http://<host-ip>:8070/hotel_monitor_fw.bin"}'
```

`POST /api/ota` on the web UI does the same. A new image must pass its self-test within
`ota.self_test_timeout_s` or the board returns to the previous slot. Serial recovery and the bootloader
provisioning step for new units are in `docs/MIGRATION.md`.

## Configuration

Build-time only. `config/default.yaml` (44 keys: names, network, transports, enables, leak thresholds, serial parser,
serial framing, ring) plus the site overlay chosen by `HH_SITE` are embedded and read once at boot. To
change a value on a board, edit the YAML, rebuild and update over OTA. Topic names, rates and ADC settings
are fixed in firmware (`hh_config_apply_fixed`, DESIGN.md §3).
