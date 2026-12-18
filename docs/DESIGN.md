# Hotel monitor firmware design

Status key: **confirmed** (measured or read from source/PCB), **reported** (from documents), **proposed**, **TBD**.

## 1. Hardware (confirmed from rev-c PCB netlist and legacy firmware)

| Port | Function | Front end | ADC / pin |
|---|---|---|---|
| J1 | current-output temperature sensor (AD590 class) | 12 V excitation via 2.2 kΩ; sense across 2.7 kΩ | ADS1115 0x48 AIN0 |
| J2 | leak / contact inputs ×4 (pins 4+5 shared) | 560 kΩ pull-up to isolated LEAK_VDD, 10 nF | ADS1115 0x49 AIN0–3 |
| J3 | 4–20 mA loops ×2 | 250 Ω 0.1 % shunts | ADS1115 0x4A AIN0–1 (powered only with 24 V on J3.4) |
| J4 | 0–5 V ×4 | direct, no conditioning | ADS1115 0x4B AIN0–3 (powered only with 24 V on J4.6) |
| J5 | serial RX only, isolated 5 V TTL | ISO7710 | UART1 RX GPIO22 |
| J6 | ring LED data | AHCT125 buffer, 1.7 A limiter | GPIO3 (SK6812 GRBW) |
| J7 | port / stbd nav LEDs | open-drain sinks, active-low | GPIO25 / GPIO26 |
| J8 | STEMMA QT | host I2C, 130 mA | I2C1 |
| — | BME688 | on board | I2C 0x77 |
| — | camera | OV5647 on the Nano's CSI connector | esp_video |

Host I2C1: SDA GPIO4, SCL GPIO5, 4.7 kΩ pull-ups, each ADS1115 behind an ISO1540 isolator.
Ethernet: IP101 PHY address 1, reset GPIO51, MDC GPIO31, MDIO GPIO52 (on the Nano).
Output inventory: ring pixel data and two nav-LED sinks only. No firmware-controlled power switching.

Power-up: the SK6812 ring lights **bright white for about 2 s** (its own power-on state; GPIO3 is high-impedance
through reset and the bootloader) until the application's first frame starts the configured default (red blink unless the site overlay says otherwise). Only a hardware
change (AHCT125 output-enable, or pixel power held off until the MCU is up) would shorten it. The nav LEDs start
their blink with no glitch (observed 2026-10-29).

## 2. Build identity

Partition table `partitions_ota.csv` is byte-identical to the legacy image and cannot change via OTA.
ESP-IDF v5.5.2. `PROJECT_VER` = `git describe` + `-<site>`.

Chip revision: images target ESP32-P4 < 3.0 (0.1–1.99) by default. `config/<site>.sdkconfig`, if present, is applied
after `sdkconfig.defaults`; `herc-hotel` uses it to target 3.00–3.99. The bottle board (`e7fb1c`) is 3.x and the bench
board (`e19347`) < 3.0 (**confirmed** 2026-12-17 by which OTA image headers each accepts). An image for one range is
refused by the other (`ESP_ERR_INVALID_VERSION`). The 3.x image is **not yet run on hardware**.
ESP-IDF is held at v5.5.2 for esp_video 1.4.1. From v5.5.3 the camera fails at `VIDIOC_STREAMON` on revision 3.x
(`isp_start_wbg: failed to start wbg`, **confirmed** on the bottle board with v5.5.5, 2026-12-17); from v5.5.6 it also
fails below 3.0 (CSI "failed to configure format conversion", **confirmed** on the bench board with v5.5.7).

## 3. Configuration

Two embedded YAML layers, read once at boot: `config/default.yaml` and the build-time site overlay
`config/<HH_SITE>.yaml` (maps merge by key, sequences replace). There is no runtime overlay: changing a
value means editing the YAML, rebuilding and updating over OTA, and a board can never be left with a
configuration that was not built and tested. Unknown keys, wrong types, out-of-range values, duplicate
keys, anchors, aliases, tags, multiple documents and nesting deeper than 8 are build bugs: the board logs
line:column and the dotted path and aborts, so they surface on the bench before any OTA.

**Schema 2 (2026-11-02)** has 51 keys: the values that differ between sites or vehicles. Device name and
namespace; network mode, hostname and static addresses; SNTP on/off and server; MQTT on/off, URI and
credentials; zenoh on/off, locator and domain; per-port enable; leak enable, thresholds and debounce;
env (BME688), camera, web and nav-LED enables; serial line settings, framing and parser (`none` or `bender`,
added 2026-11-03); ring enable, pixel count, command enable, command timeout and default (pattern, r/g/b/w, brightness; added 2026-12-17, `herc-hotel` uses steady white at 20 as the camera light, **proposed**); camera auto-exposure target (`camera.ae_target`, 2..235,
sensor default 80; `herc-hotel` uses 10, measured on the bottle board 2026-12-17: clipping 19 % → 1 %, **confirmed**;
applied 4 s after the stream starts, because applied at once it left a green cast there, cause **TBD**). Everything else is fixed in `hh_config_apply_fixed()`
(`app/config_schema.c`): topic names (`jN_analog`, `leak`, `env/*`,
`j5_serial`, `bender/resistance`, `bender/fault`, `cmd/ring`, `state/ring`, `state/nav_leds`, `status/health`, `/diagnostics`),
publish rates (10 Hz ROS, 1 Hz MQTT, 1 Hz env and diagnostics, 10 s state refresh), ADS1115 PGA
±6.144 V at 128 SPS, 100 ms sweep, I2C 100 kHz with a 60 s presence scan, MQTT keep-alive 15 s / publish
timeout 2 s / reconnect 5 s, zenoh reconnect 5 s, serial frame limit 256 B with delimiters stripped and
empty frames dropped, Bender channels stale after 5 s without a frame, ring blink period 500 ms with a 255 level cap, nav LEDs 1 s on / 1 s
off, JPEG quality 95, web port 80, OTA project names `hotel_monitor_fw`, `herc_hotel_fw` and `herc_hotel_p4` with a 120 s
self-test and 30 s stable window, BME688 heater 300 °C for 100 ms.

The defaults must set every schema key (host test `test_config_load` asserts completeness). Cross-field
rules (`hh_config_validate`): one transport enabled, endpoints are `mqtt://ipv4:port` and `tcp/ipv4:port`,
leak thresholds ordered, debounce ≤ 1 s, leak needs `j2_analog` enabled, a delimiter in delimiter mode,
fixed length ≤ 256, every full ROS name ≤ 120 chars and every zenoh key expression ≤ 400 chars. Parsing
allocates heap (libyaml) and runs only at boot. `status/boot.config_schema` reports the schema in use.

Schema 1 (2026-10) had a runtime overlay in NVS with a trial/confirm cycle; removed 2026-11-02 with its HTTP
endpoints and web editor. Current images ignore a stored overlay.

## 4. Interfaces

Namespace `NS` = `device.namespace` (default `/hotel_<mac3>`; both site overlays set `/herc/hotel`); MQTT root `R` =
`NS` without the leading `/`. Topic names are fixed (§3); only the namespace comes from YAML. Raw values are ADC-native: `proportional_value = raw / 32768`,
`scale = PGA full-scale volts`, so `volts = proportional_value × scale` is the ADC-pin voltage; the front-end
constants in §1 are for topside use only.

### 4.1 ROS 2 (domain 0, node `hotel_<mac3>`, reliable / volatile / keep-last 10, zenoh client of `rmw_zenohd`)

| Topic (under `NS`) | Type | Rate | Notes |
|---|---|---|---|
| `j1_analog` … `j4_analog` | `io_interfaces/RawAnalogArray` | 10 Hz, new sweeps only | `TYPE_VOLTAGE`; invalid channels **omitted**; array published even when empty |
| `leak` | `io_interfaces/RawDigitalArray` | 10 Hz | J2 leak channels ch0..3; `state=true` = WET (electrically LOW); `unknown` channels omitted |
| `env/temperature`, `…/relative_humidity`, `…/pressure` | `sensor_msgs/Temperature` (°C), `RelativeHumidity` (0..1), `FluidPressure` (Pa) | 1 Hz | BME688 |
| `j5_serial` | `io_interfaces/RawPacket` | per frame | stamp = frame completion |
| `bender/resistance` | `io_interfaces/RawAnalogArray` | on each accepted frame, ≤ 10 Hz, and when a channel goes stale | `serial_j5.parser: bender` (default). Bender BGF frames decoded on board (`app/bender.c`, checksum enforced): `channel_id` = Bender id 0..3, `scale 1.0`, `proportional_value` = resistance in kΩ, `TYPE_VOLTAGE` — the shape `ixys_driver` uses for its GFD kΩ readings. Channels without a frame for 5 s are omitted. Raw frames keep flowing on `j5_serial` |
| `bender/fault` | `io_interfaces/RawDigitalArray` | with `bender/resistance` | `state=true` = the device sent status 0 (status 1 = healthy, the legacy bridge rule was `ok_if 1`); stale channels omitted |
| `cmd/ring` (subscribe) | `std_msgs/ColorRGBA` | — | a = white 0..1; ≥20 B CDR, encapsulation checked, non-finite / out-of-range rejected |
| `state/ring` | `std_msgs/ColorRGBA` | on change + 10 s | |
| `state/nav_leds` | `io_interfaces/RawDigitalArray` | on change + 10 s | ch0 port, ch1 stbd; `true` = LED on (GPIO low); no command path in v1 |
| `/diagnostics` (absolute) | `diagnostic_msgs/DiagnosticArray` | 1 Hz | Four statuses, named `<ns without '/'>: <component>` with `hardware_id` = the same namespace string (`herc/hotel`), so a board swap keeps the names; the MAC-derived device name and the firmware version are key-values of `system`. `leak` (ERROR on WET, WARN on unknown, per-channel state), `bender` (when the parser is on: ERROR on a device fault, STALE with no frames, WARN when only unparsable frames arrive; per-channel kΩ, `bad_frames`; kΩ thresholds are topside policy), `adc` (one status: WARN when an enabled port's ADC is absent — no 24 V on J3/J4 — or has bus errors; `j1..j4` ok/absent/disabled, `errors`), `system` (WARN until self-test passes or while MQTT is down; `device`, `fw`, `uptime_s`, `internal_free`, `sweeps`, `overruns`, `mqtt`, `pub_fail`, `env`, `serial_drops`) |

`header.stamp` is sweep start in UTC from the first SNTP sync on, 0 before it; a stale sync shows in `health.sntp` only.
`header.frame_id` is empty on every topic: no tf frame is claimed for environmental and power readings. Data
topics sit directly under the namespace; MQTT keeps `status/{online,boot,health,ota}` for board status as distinct
from channel data. RIHS01 type hashes are generated in the Lyrical container and checked in `tests/`.

### 4.2 MQTT (3.1.1, clean session, client id `<name>_<mac12>`, flat JSON objects, common `boot_id`, `seq`, `t_ms`)

| Topic (under `R`) | QoS / retain | Payload |
|---|---|---|
| `status/online` | 1 / R, LWT | `online` / `offline` |
| `status/boot` | 1 / R | fw, idf, partition, `ota_state`, `self_test`, reset reason, namespace, `config_schema` |
| `status/health` | 0 | heap (internal free/min/largest, psram), per-task stack HWM + progress age, sampler sweep stats, adc presence/errors, i2c scan, serial counters (incl. `bender_frames`, `bender_bad_checksum`, `bender_unparsed`), sntp, mqtt/zenoh counters, camera; `status.health_period_s` (10 s) |
| `j{1..4}_analog/ch{N}/state` | 0 | `valid, status, channel_id, type, scale, proportional_value, raw, volts, sps, saturated` — nulls when invalid; 1 Hz |
| `leak/ch{N}/state` | 1 / R | `valid, state, label (wet/dry/unknown), volts, raw, wet_events, last_wet_t_ms` + thresholds; on change + 1 s |
| `event/leak` | 1 | one message per leak transition |
| `env/state` | 0 | `temperature_c`, `relative_humidity` (0..1), `pressure_pa`, `gas_ohm` |
| `j5_serial` | 0 | raw frame bytes (no JSON) |
| `bender/ch{N}/state` | 0 | `valid, channel_id, status (1 ok / 0 fault), fault, resistance_kohm, period_us, high_us, duty_permille`; one per accepted frame, nulls once when a channel goes stale |
| `state/ring`, `state/nav_leds`, `config/leak`, `status/ota` | 1 / R | state readback; OTA progress and result |
| `event/cmd_result` | 1 | `{id?, cmd, result: accepted|rejected, reason, source}` for reboot/OTA and for rejected ring commands; an accepted ring command is acknowledged by the immediate `state/ring` publish |
| `cmd/ring`, `cmd/ota`, `cmd/reboot` (subscribe) | — | JSON ≤256 B (ota 384), one flat object (nested objects or arrays rejected as `parse`), known keys only, finite numbers; retained and fragmented deliveries rejected; everything but `boot_previous` rejected while the image is unverified |

### 4.3 HTTP (port 80, no authentication — trusted network only, banner on `/`)

`GET /` dashboard (status, health, connectivity, raw values, LED state and ring buttons, camera, OTA; the header turns red
when the board has not answered for 5 s); `GET /api/status` (`boot`, `health`, and `links`: the build-time network mode,
hostname, MQTT URI, zenoh locator/domain/node and SNTP server, no credentials); `POST /api/reboot`;
`GET|POST /api/ota` (record / URL, see below), `POST /api/ota/boot_previous`; `POST /api/ring`
(same JSON as MQTT `cmd/ring`, reported as
`source: http`); `POST /api/ring/default` (stored default brightness, see below); `GET|POST /api/labels` (analog channel labels, see below); `GET /api/snapshot` (raw values, ring and nav-LED state, `ring_default_brightness` as JSON);
camera `/snapshot.jpg`, the `/focus` lens-adjustment page and `/camtune?r=&b=&ae=` (live white-balance gains ×1000
and exposure target, not stored). Fourteen routes. While the camera is not ready, the
`/snapshot.jpg` 503 body carries the warning and error log lines from camera start-up (up to 1 KiB).

**Channel labels.** The dashboard lets a user type a note per analog channel (what it is wired to, ≤ 32 printable ASCII
characters, blank by default). They are stored in NVS namespace `labels` (one key per channel, `a<port>c<ch>`), separate
from the build-time configuration, and are display annotations only: nothing in sampling, publishing, leak logic or the
transports reads them, they never appear in MQTT or ROS payloads, and the firmware behaves identically with NVS erased.
Anything else that would change behaviour belongs in the YAML and a rebuild, or topside; it does not go in NVS. Every mutating request, `boot_previous` included, requires `Content-Type: application/json`.

**Ring default brightness** (added 2026-12-17, **proposed**: host-tested, not yet run on a board). The one behaviour
setting kept in NVS, so the camera light can be trimmed in a sealed bottle without a rebuild.
`POST /api/ring/default` `{"brightness":0..255}` stores it (namespace `ringdef`, key `bright`), applies it within 10 ms
and answers `200 {"brightness":N}`; `400 range`, `409 disabled` (ring or commands disabled), `500 nvs`. It overrides
`ring_led.default.brightness` until NVS is erased; pattern and colour stay build-time. HTTP only: no MQTT or ROS
command. `state/ring` reports the new brightness while the default is showing. The dashboard's
`Default −` / `Default +` buttons step it (by 1 at the low end, 25 % above) and cancel any active command.

**Camera during OTA.** The camera stream is stopped for the download and restarted if the update fails (snapshots
return 503 meanwhile). With it streaming, `v0.0.6` panicked mid-download on the bottle board in two
of three updates (**confirmed** 2026-12-17; cause of the panic **TBD**, no crash record).

**OTA feedback.** `POST /api/ota` answers `202` when queued; the supervisor decides within 1 s. `GET /api/ota` adds
`boot_id`, `last_cmd` (`id`, `result`, `reason`; a duplicate `id` is not recorded) and `image` (`project`, `version`
of the downloaded image); `progress_pct` moves in 1 % steps (`status/ota` still publishes at 10 %). RAM only, lost on
restart. The page's *Update from URL* reports success only on a new boot id, the previously inactive slot, the
downloaded version, `self_test: pass` and `ota_state: valid`; refusal, failure and rollback are stated in plain words,
and 180 s of silence as outcome unknown. Page requests time out after 3 s and skip the browser cache. Checked against
a mock board in headless Chromium and on the lab board (2026-12-11, §6); rollback and contact loss **not exercised**
on the board.

## 5. Timing, validity and faults

**Sampling (measured 2026-10-28, bench, `4a1d50e-bench`, 0x4A/0x4B absent):** 10 Hz sweep, average 42 ms,
maximum 77 ms over 2,316 sweeps with both transports publishing, 0 overruns, 0 bus errors. ADS1115 at
100 kHz / 128 SPS / ±6.144 V. Absent ADCs are detected by the configuration write (a transmit NACK is
`HH_ERR_NOT_FOUND`; the IDF `i2c_master_probe` gives false positives on unpowered isolated chips). Three
consecutive sweeps in which every started conversion failed trigger `i2c_master_bus_reset`.

**Tasks (priority / stack / minimum free stack measured after OTA, self-test, broker stall):**
`i2c_sampler` 12 / 4096 / 1932 B, `serial_rx` 11 / 3072 / 1504 B, `led_ctrl` 8 / 3072 / 1092 B,
`supervisor` 6 / 5120 / 1848 B (was 828 B of 4096 → enlarged; handles reboot/OTA/config commands once per second — ring commands bypass it and reach `led_ctrl` through a one-deep overwrite queue, applied on the next 10 ms tick, newest wins), `mqtt_pub` and `zenoh_pub` 5 / 6144,
`zenoh_exec` 6 / 6144 (zenoh-pico executor; also runs the ring-command callback, each sample arriving in a `z_malloc`'d copy of ≤ 20 B), `ota` 4 / 10240, `camera_start` 5 / 8192. All watchdog-fed tasks keep ≥ 35 %
free. Internal heap after boot: 279 KB free, 265 KB minimum, 200 KB largest block; PSRAM 27.9 MB free.
**No core pinning**: the sweep budget (77 ms worst case in a 100 ms period) is met with the default scheduler, so
the extra constraint was not added.

**Fault behaviour exercised on the bench (no build-time injection framework, §6):** forced self-test failure on an
unverified image → boot slot switched; zenoh router restart → session back within 1.3–3.5 s of the router
returning after 2 min and 20 min outages, no reset (zenoh-pico's internal reconnect; `health.zenoh.reconnects`
stays 0 and `pub_fail` counts only during long outages, known gap); unpowered isolated ADCs → `absent`, nulls,
periodic re-detection; broker frozen 45 s (SIGSTOP) → MQTT disconnect noticed at +15 s, zenoh and sampling
unaffected, reconnected within 5 s of resume, same `boot_id`.

**Self-test (new image → `valid`):** config loaded, link, IP, HTTP server, heap, then 30 s with every task making
progress; 120 s limit. The MQTT broker and the zenoh router are **not** criteria (changed 2026-12-11; an MQTT
acknowledgement used to be required): an image is kept when they are unreachable, e.g. flashed on another network.
Their absence is a warning: a log line, `health.mqtt.connected` / `health.zenoh.state`, ROS `system` WARN and the OTA
page's outcome. The board stays reachable over HTTP for another update or `boot_previous`. Consequence: an image whose
MQTT or zenoh addresses are wrong is kept and has to be corrected by a further update over HTTP.

**OTA `sha256` (optional key of `cmd/ota`):** the SHA-256 of the served file (`sha256sum x.bin`); the digest appended
to the image is also accepted. It is checked on the flashed bytes before the boot slot changes: on a mismatch the
state is `rejected`, the running image stays `valid` and the first sector of the rejected image is erased so it
cannot be booted (changed 2026-12-11, exercised on the lab board, §6).

**Boot guard:** `bsp_boot_guard` counts boots of an **unverified** image only (NVS `hh_sys/boot_tries`); the fourth
boot without a self-test pass switches to the other slot. A verified image (otadata state `valid`) clears the count
and is not abandoned, however often it boots with the broker unreachable (fixed 2026-12-10: the count used to include
verified images). A serial-flashed image (`flash`, or after `erase-otadata`) is verified from its first boot: the
v5.5.1 bootloader writes `valid` for the slot it falls back to (**confirmed** 2026-12-10); the firmware also treats a
missing otadata entry as verified, a path that bootloader never leaves open (**not exercised**). **Limit (reported,
from source):** with the original bootloader (no rollback), a failed OTA returns to the previous slot by re-pointing
otadata, which marks that slot `new`, so the previously good image is on trial again. The rollback-capable
bootloader keeps the previous slot `valid`.

**Time:** `t_ms` is `esp_timer` monotonic. `time.sntp` (esp_netif_sntp, server from YAML) sets UTC; `health.sntp`
reports `synced` (last sync within `max_age_s`), `last_sync_age_s` and `utc_ms`; ROS `header.stamp` is 0 until
the first sync and then stays UTC from the running clock, however old the last sync is (changed 2026-12-11: it used
to return to 0 after `max_age_s`, 2 h, without a server). Verified on the bench against chrony on the Mac (2026-10-29, §6): a board that had run 8 h with no
reachable server synchronised 4 min after the server appeared (lwIP retry back-off, no reboot), and the ROS
`header.stamp` then matched the host clock within 1 s. Field SNTP server (`herc-hotel.yaml`): 10.1.70.2, netsrv1
(`ntp.nautilus.oet.org`), the ship's DNS/DHCP/NTP host, which holds .2 on every VLAN. **Confirmed** 2026-12-11:
`ntpdate -q 10.1.70.2` over the ship VPN answered stratum 2, no-leap. Board sync against it not yet observed.

**Validity:** per-channel status OK / DISABLED / ABSENT / BUS_ERROR / TIMEOUT / CFG_MISMATCH at sample
time; readers turn OK samples older than 3 × period into STALE. Invalid channels publish
`valid:false` with null values. Leak: `unknown` until `debounce_samples` consecutive raw samples
agree; WET at or below `wet_below_v`, DRY at or above `dry_above_v`, held in between.

**MQTT delivery:** publishes use `esp_mqtt_client_publish` (sent from the caller, bounded by
`network_timeout_ms`). `esp_mqtt_client_enqueue` is not used: esp-mqtt 1.0.0 drains one queued item
per client-task loop iteration and that loop blocks on a 1 s poll, so the outbox saturated within
seconds at telemetry rates (bench: `pub_fail` 643 in 191 s, health never delivered).

## 6. Test evidence

Image labels are `PROJECT_VER` as reported in `status/boot.fw_version`. Labels before 2026-11-05 refer to the
retired `herc_hotel_fw` repository; from `23570b0-bench` on they are commits of this repository.

| Date | Image | Test | Result |
|---|---|---|---|
| 2026-12-11 | `6f8aaeb-lab`, `6f8aaeb-nautilus` | Handoff images, built from the clean commit. Lab image by OTA with `sha256sum` of the file: `valid` at +34 s; `tools/phase10_acceptance.py` 54 checks, 0 failed. Nautilus image by OTA on the lab LAN, twice, so both slots hold it: `valid` at +37 s and +32 s with broker and router unreachable (`mqtt.connected` false, `zenoh.state` down); `links` show 10.1.70.53:1883, 10.1.70.10:7447, SNTP 10.1.70.2; sampling 0 overruns / bus errors, `/snapshot.jpg` 200. **Not exercised:** MQTT, ROS and SNTP on the Nautilus image (ship addresses), DHCP on the ROV VLAN, LEDs and camera view by eye. | pass |
| 2026-12-11 | `31b79bd-dirty-lab` | Review fixes, lab board (uncommitted tree). OTA from `e68a8ef-dirty-lab`: self-test pass at +33 s. Nested JSON (120–250 levels) on `POST /api/reboot`, `POST /api/labels`, `cmd/reboot` and `cmd/ring`: rejected, same `boot_id`. `POST /api/ota/boot_previous` without `Content-Type: application/json`: 415, no slot change. OTA with a wrong `sha256`: `rejected`, running slot still `valid`, inactive slot unreadable (`project: null`). OTA with `sha256sum` of the file: accepted, `valid` at +34 s. `tools/phase10_acceptance.py`: 54 checks, 0 failed (before the self-test change). Self-test without transports: OTA with the broker stopped → `valid` at +37 s, `health.mqtt.connected` false, still `valid` at +137 s; broker restarted → connected within 12 s and `status/boot` published, same `boot_id`. The router-absent case and the page's warning text were not exercised. `tools/check.sh` exit 0. **Not exercised:** `header.stamp` staying UTC past `max_age_s` without a server (needs 2 h); reboot commands after a rejected OTA were not sent, only the `valid` state read. | pass |
| 2026-12-11 | `e68a8ef-dirty-lab` | OTA feedback, lab board. OTA from `e68a8ef-lab` by `POST /api/ota`: `valid` at +59 s. Then the board's own page in headless Chromium: bad path → "Update failed … [ESP_FAIL]", board unchanged; real update `ota_1` → `ota_0` → "Update confirmed" at 56 s, progress in 1 % steps. Supervisor stack free 2,076 B, 0 overruns. Not tested: rollback, refusal and contact-loss messages. | pass |
| 2026-12-10 | `e68a8ef-lab` | Linux lab (`lab.yaml`, broker and native Lyrical `rmw_zenohd` 0.10.6 on 192.168.1.28, A2D test board 192.168.1.131), image built from commit `e68a8ef`, `tools/check.sh` passing (11 host tests, GCC 15). Boot guard: five reboots of the verified image with the broker stopped stayed on `ota_1`. Forced-fail OTA (`HH_TEST_FORCE_SELFTEST_FAIL`): the bad image got one boot, the bootloader rolled back, good image online again 12 s after going offline, still `valid`. `erase-otadata` over serial: the v5.5.1 bootloader itself wrote `valid` for `ota_0`, and that image (the forced-fail build) stayed in place with `fail:forced`; the firmware's own no-otadata rule was therefore not exercised. `tools/phase10_acceptance.py` with no arguments: 54 checks, J4 within −2.2…+6.3 LSB, J3 within −23.7 LSB, J1 within +5.6 LSB, 24 V removal → `absent` in 0.14 s, restore ≤ 0.79 s, leaks WET in ≤ 0.34 s, UART modes 1 and 2 byte-exact, `j4_analog` 9.99 Hz. Bender decode (50000 / 1200 / 75 fault / 500 kΩ); all channels `valid:false` 4.6 s after the test board stopped (3 runs, 0.1 s polling; 5 s timeout from the last frame). Ring command via MQTT, HTTP and ROS (on `74c2153-dirty-lab`, not repeated). Not tested: original (non-rollback) bootloader. | pass |
| 2026-11-05 | `23570b0-bench` | First image from this repository (ROS stack from the picoros-espidf-component submodule, zenoh-pico 1.10.2 + ESP-IDF fixes, project renamed). Serial flash; self-test pass, zenoh session up at +5 s, MQTT and SNTP up, 14 topics, `j2_analog` 10 Hz, 7 min clean (no lease expiry, reconnect or watchdog). | pass |
| 2026-11-04/05 | `ed51210-bench` | 17.3 h soak, no stimulus, four injected router outages (2, 2, 20, 2 min): 0 reboots, zenoh `reconnects` 0, MQTT `reconnects` 0 / `pub_fail` 0, sampler 622,893 sweeps, 0 overruns / bus errors / resets, sweep max 77 ms, heap flat (min 274,971 B); 996 clean ROS minutes at 599–600 `j2_analog` messages each, max gap 704 ms. zenoh `pub_fail` 30,314 during the 20 min outage only. | pass |
| 2026-11-03 | `b443b24`…`41a92eb-bench` | Bender decoding on board, A2D test board UART mode 2 (ch0 50000 kΩ, ch1 1200, ch2 75 status 0, ch3 500): `bender/resistance` carried exactly those values with `scale 1.0`, `bender/fault` true only on ch2, diagnostics ERROR `fault ch2`, MQTT one object per frame, 356 frames, 0 bad checksums; after stop each channel went `valid:false` within 5 s. Bug found on the first run: a channel stamped after the publisher sampled its clock flapped invalid (unsigned age underflow), fixed in `41a92eb` with a regression test. | pass after fix |
| 2026-11-03 | `bf0643b-bench` | 13.3 h soak with test-board stimulus (leak toggled every 10 min, J5 frames, J1/J3/J4 levels) and three router outages (2, 2, 20 min): same `boot_id`, 478,079 sweeps (10.00 Hz), 0 overruns / bus errors, heap flat, MQTT `pub_fail` 0; 463,126 of 477,600 expected `j2_analog` messages, all 14,474 missing inside the outages; data back 1.3–3.5 s after each router start; 80 `event/leak` transitions, 374,700 J5 frames with 0 drops. | pass |
| 2026-11-02 | `3d94eec-bench` | Build-time-only configuration, trimmed camera component, 9 HTTP routes: OTA from `3762309-bench`, self-test pass → `valid` at +27 s, removed routes 404, ring command → `state/ring` in 25 ms, internal heap free 319,979 B (+40 KB from the removed overlay buffers). | pass |
| 2026-11-02 | `3762309-bench` | Ring commands bypass the supervisor: MQTT `cmd/ring` → `state/ring` in 24 ms (was up to 1 s); burst of 5 within 10 ms → last wins; ROS `ColorRGBA {a: 0.2}` → `state/ring source=ros w=51`. Router stopped 120 s: `zenoh.state up`, sampler unaffected, after restart the node appears exactly once with one publisher per topic. | pass |
| 2026-10-29 | `da54c5f-bench` | Power cycle by the owner: Last Will `offline` within the keepalive window, `reset_reason: power_on`, self-test pass at +28 s; ring white for ≈ 2 s then red blink, nav LEDs clean; three more re-plugs identical. 8.3 h soak: 299,781 sweeps (10.00 Hz), 0 overruns / bus errors, both transports `reconnects` 0 / `pub_fail` 0, heap flat. SNTP: a board 8 h without a server synced 4 min after chrony started, `header.stamp` = host clock. | pass |
| 2026-10-28 | `4a1d50e`→`fb9ab5f-bench` | Bench bootloader replaced with the rollback-capable build (original 24 KB region archived, `legacy/`). Forced-fail OTA proofs: app-level path (`esp_ota_set_boot_partition`) and native path (`esp_ota_mark_app_invalid_rollback_and_reboot` → bootloader rolls back, `ota_1` `invalid`), offline 13 s. | pass |
| 2026-10-28 | `4a1d50e-bench` | Test-board acceptance, 57 checks by `tools/phase10_acceptance.py` (A2D test board 192.168.65.60, tolerance ±0.2 % + 3 LSB, J1 ±1 %): J4 0.5–5.0 V within −2.4…+5.5 LSB, J3 4/12/20 mA within −25 LSB (simulator side), J1 100/300/500 µA within +6.4 LSB; 24 V removal → `absent` in 0.20 s, restore → valid in ≤ 0.37 s; leaks 1–5 → matching channel WET in ≤ 0.32 s; UART modes 1 and 2 byte-exact on MQTT and ROS; `j4_analog` 9.96–9.99 Hz. Broker frozen 45 s: MQTT reconnect noticed at +15 s, zenoh and sampling unaffected. | pass |
| 2026-10-28 | `8c1b6dd`…`c82ea22-bench` | ROS 2 end to end via `rmw_zenohd` (rmw_zenoh_cpp 0.10.6): all topics discovered with the generated type hashes, `j2_analog` 9.98 Hz with a subscriber, `/diagnostics` and `cmd/ring` round trip. Failures found and fixed: `picoros_interface_is_up()` before the first open (load fault), session expiry at 60 s with no subscriber because the idle read starved keep-alives (fixed by `Z_RUNTIME_IDLE_READ_TASK_SLEEP=20` and the zenoh-pico reopen fix), `i2c_master_probe` false positives on unpowered ADCs. | pass after fixes |
| 2026-10-28 | `9108a39`→`e2bd426-bench` | Sampling and telemetry: 10 Hz, 35 ms avg / 98 ms max sweep, 0 overruns; J3/J4 `absent` with nulls when unpowered; BME688 readings. First image failed: esp-mqtt enqueue outbox saturated (`pub_fail` 643 in 191 s) and BME688 read errors; fixed by direct publishes and trigger/wait/get_data. | pass after fix |
| 2026-10-28 | `1e5c1dd`→`e2df7fa-bench` | First OTA from the legacy image crashed in `app_main` (three 4 KB `hh_config_t` locals on the 8 KB main stack) and the original bootloader did not roll back; recovered over USB serial, fixed with static buffers and `bsp_boot_guard`. Then: self-test pass at +27 s, `boot_previous` back to legacy in 7 s, forced-fail OTA abandoned by the guard, `cmd/reboot` rejected while unverified, legacy image archived. | pass after fix |
| 2026-10-28 | host | Configuration core: loader rejections with line/col, overlays, cross-field validation, emit round trip, names, ADS1115 math under UBSan; IDF build with `-Werror -Wconversion`. Skeleton: all legacy component versions resolved identically, chip-rev window = legacy. Apple clang ASan hangs on this host; ASan off by default. | pass |
