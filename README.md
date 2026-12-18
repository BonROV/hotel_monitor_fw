# Hotel monitor firmware (`hotel_monitor_fw`)

Sensor-agnostic housekeeping firmware for the Herc Hotel rev-c carrier (Waveshare ESP32-P4-Nano).
It publishes raw, uncalibrated port data as `io_interfaces` messages over ROS 2 (Pico-ROS / zenoh-pico to
`rmw_zenohd`) at 10 Hz and over MQTT at 1 Hz. Calibration happens topside. The firmware also provides a simple web UI 
for diagnostics and OTA updates. The firmware was structured so it can be reused inside other bottles or vehicles, each with a different
yaml config. See link [DESIGN.md](docs/DESIGN.md) for more details.

## Layout

| Path | Contents |
|---|---|
| `main/` | boot sequence, Kconfig, embedded web page (`index.html`) |
| `app/` | portable logic and the ADS1115 driver: no SDK headers, host-tested |
| `bsp/` | ESP-IDF side: board pins, tasks, MQTT, zenoh, HTTP, OTA, camera |
| `third_party/` | vendored code and the ROS stack submodule (`picoros`: the picoros-espidf-component, which nests Pico-ROS + zenoh-pico + Micro-CDR), with `VENDOR.md` (sources, pins, licences) |
| `config/` | `default.yaml` plus one overlay per site (`bench.yaml`, `lab.yaml`, `herc-hotel.yaml`) |
| `tests/` | host unit tests and golden CDR files |
| `tools/` | `env.sh`, `check.sh`, ROS type generation and the Lyrical/rmw_zenohd container, soak and acceptance drivers |
| `docs/` | `DESIGN.md` (hardware, configuration, interfaces, timing, test evidence), `ROS_TRANSPORT.md` (ROS stack provenance and internals), `TOPSIDE_CHANGES.md`, `EMBEDDED_FIRMWARE_GUIDELINES.md` and `MQTT_CONTRACTS.md` (engineering rules; agent entry point is `AGENTS.md` at the root) |

## Build and test

ESP-IDF v5.5.2 at `~/esp/esp-idf-v5.5.2` (`./install.sh esp32p4`, Python 3.12). Host tests need `cmake`,
`ninja` and `clang-format`. The ROS 2 harness under `tools/docker/` needs colima + docker. The ROS stack is a
git submodule with two more levels of nested submodules: clone with `--recurse-submodules --shallow-submodules`, or run
`git submodule update --init --recursive` in an existing checkout (the build stops with that message otherwise).

```sh
source tools/env.sh                   # IDF environment with the Python 3.12 venv
idf.py -DHH_SITE=bench build          # HH_SITE = a file in config/, or empty for none; cached, so always pass it
tools/check.sh                        # clang-format, host tests, firmware build, partition table check
```

## Installing a release

Each [release](https://github.com/BonROV/hotel_monitor_fw/releases) carries the `herc-hotel` build; no ESP-IDF needed.

```sh
sha256sum -c hotel_monitor_fw-herc-hotel.sha256
# new board, USB-C (pip install esptool); wipes both slots:
esptool.py --chip esp32p4 -p <port> write_flash 0x0 hotel_monitor_fw-herc-hotel-full.bin
# running board, Ethernet: serve the file, then paste its URL into the web page's OTA tab
python3 -m http.server 8070 --bind <host-ip>      # http://<host-ip>:8070/hotel_monitor_fw-herc-hotel.bin
```

## First flash of a new board

Over USB-C; writes the bootloader, partition table and app (wipes both slots on a board already in service):

```sh
source tools/env.sh && idf.py -DHH_SITE=<site> build
idf.py -p <port> flash monitor        # /dev/ttyACM0 on Linux, /dev/cu.usbmodem* on macOS; Ctrl-] exits
```

Then open `http://<board-ip>/` and check the Status card shows `self-test pass`.

## Updating a board

Boards update over Ethernet. Serve `build/` and send the URL:

```sh
python3 -m http.server 8070 --bind <host-ip> --directory build
mosquitto_pub -h <broker> -q 1 -t '<root>/cmd/ota' -m '{"url":"http://<host-ip>:8070/hotel_monitor_fw.bin"}'
```

`POST /api/ota` does the same, and so does *Update from URL* on the web page's OTA tab, which follows the update
and reports the outcome: success only once the board is back on the new slot and has passed its self-test
(DESIGN.md §4.3). A new image must pass its self-test within
120 s or the board returns to the previous slot; `{"action":"boot_previous"}` on `cmd/ota`
(or `POST /api/ota/boot_previous`) switches back by hand. Images accept the project names `hotel_monitor_fw`,
`herc_hotel_fw` and `herc_hotel_p4`; a board still running an image built before the 2026-11-05 rename accepts
only the last two and must be updated over serial once.

Boards still on the legacy `herc_hotel_p4` image take the same URL as a bare string on `herc-hotel-p4/cmd/ota`.
Archive the legacy slot first (`esptool.py --chip esp32p4 -p PORT read_flash 0x20000 0x700000 legacy.bin`): the
second OTA overwrites it. Their original bootloader does not roll back a failed image (slot state stays `new`);
`bsp_boot_guard` covers that in software, and `idf.py -p PORT bootloader-flash` installs the rollback-capable
bootloader as a one-time provisioning step (back up the 24 KB at 0x2000 first).

Serial recovery, with USB-C attached (`ls /dev/cu.usbmodem*`):

```sh
source tools/env.sh
idf.py -p /dev/cu.XXXX monitor                                              # boot log, Ctrl-] to exit
esptool.py --chip esp32p4 -p /dev/cu.XXXX write_flash 0x720000 build/hotel_monitor_fw.bin   # ota_1 only
idf.py -p /dev/cu.XXXX erase-otadata                                        # boot ota_0 again
idf.py -p /dev/cu.XXXX flash                                                # everything: wipes both slots
```

Bench: board 192.168.65.148, broker, HTTP server, `rmw_zenohd` and SNTP (chrony: `sudo /opt/homebrew/sbin/chronyd
-f /opt/homebrew/etc/chrony.conf`) on the Mac at 192.168.65.108.

Lab (`-DHH_SITE=lab`): board on the office LAN by DHCP (192.168.1.98 on 2026-12-10), A2D test board 192.168.1.131,
Linux workstation 192.168.1.28 (a DHCP lease: rebuild if it changes) running the broker (`docker start hh-mosquitto`,
eclipse-mosquitto bound to 192.168.1.28:1883) and a native Lyrical `rmw_zenohd` on 7447; SNTP from 216.239.35.0.

Herc hotel bottle on Nautilus (`-DHH_SITE=herc-hotel`): namespace `/herc/hotel`, broker 10.1.70.53:1883 and `rmw_zenohd` 10.1.70.10:7447
(reported, not live-verified), SNTP 10.1.70.2 (confirmed). The board takes its address by DHCP (netsrv1 is reported to
serve DHCP on every VLAN; a lease on the ROV VLAN is not yet confirmed) with hostname `hotel-<last 3 MAC bytes>`;
find it from the lease or the retained `herc/hotel/status/boot` message. Check the image before handing it over: the
`fw` field must end in `-herc-hotel`. A `herc-hotel` image can be installed by OTA away from the ship: the broker and
router are not self-test criteria, so it is kept and reports them as not connected until it is on the ship LAN.

## Configuration

Build-time only, except the ring's default brightness (web page, stored on the board). `config/default.yaml` (50 keys: names, network, transports, enables, leak thresholds, serial parser,
serial framing, ring) plus the site overlay chosen by `HH_SITE` are embedded and read once at boot. To
change a value on a board, edit the YAML, rebuild and update over OTA. Topic names, rates and ADC settings
are fixed in firmware (`hh_config_apply_fixed`, DESIGN.md §3).

## License

Apache-2.0, see [LICENSE](LICENSE). Code under `third_party/` keeps its own licenses, listed in
[third_party/VENDOR.md](third_party/VENDOR.md).
