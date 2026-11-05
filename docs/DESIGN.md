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

Power-up behaviour of the outputs (observed 2026-10-29, §6): the SK6812 ring lights **bright white for about
2 s** from power-on until the application's first frame turns it off and the default red blink starts. Nothing
in firmware can act earlier: the pixels latch their own power-on state, GPIO3 is high-impedance through reset and
the bootloader, and `bsp_gpio_safe_init()` driving the data line low does not clear already-lit pixels. The 2 s
is dominated by the bootloader's image verification and app load, so only a hardware change (pull the AHCT125
output-enable or hold pixel power off until the MCU is up) or a smaller image would shorten it. The nav LEDs
start their 0.5 Hz blink with no visible glitch.

## 2. Build identity

Partition table `partitions_ota.csv` is byte-identical to the legacy image and cannot change via OTA.
ESP-IDF v5.5.1. `PROJECT_VER` = `git describe` + `-<site>`.

## 3. Configuration

Two embedded YAML layers, read once at boot: `config/default.yaml` and the build-time site overlay
`config/<HH_SITE>.yaml` (maps merge by key, sequences replace). There is no runtime overlay: changing a
value means editing the YAML, rebuilding and updating over OTA, and a board can never be left with a
configuration that was not built and tested. Unknown keys, wrong types, out-of-range values, duplicate
keys, anchors, aliases, tags, multiple documents and nesting deeper than 8 are build bugs: the board logs
line:column and the dotted path and aborts, so they surface on the bench before any OTA.

**Schema 2 (2026-11-02)** has 44 keys: the values that differ between sites or vehicles. Device name and
namespace; network mode, hostname and static addresses; SNTP on/off and server; MQTT on/off, URI and
credentials; zenoh on/off, locator and domain; per-port enable; leak enable, thresholds and debounce;
env (BME688), camera, web and nav-LED enables; serial line settings, framing and parser (`none` or `bender`,
added 2026-11-03); ring enable, pixel count, command enable and command timeout. Everything else is fixed in `hh_config_apply_fixed()`
(`app/config_schema.c`): topic names (`jN_analog`, `leak`, `env/*`,
`j5_serial`, `bender/resistance`, `bender/fault`, `cmd/ring`, `state/ring`, `state/nav_leds`, `status/health`, `/diagnostics`),
publish rates (10 Hz ROS, 1 Hz MQTT, 1 Hz env and diagnostics, 10 s state refresh), ADS1115 PGA
±6.144 V at 128 SPS, 100 ms sweep, I2C 100 kHz with a 60 s presence scan, MQTT keep-alive 15 s / publish
timeout 2 s / reconnect 5 s, zenoh reconnect 5 s, serial frame limit 256 B with delimiters stripped and
empty frames dropped, Bender channels stale after 5 s without a frame, ring default red blink at brightness 1 with a 255 level cap, nav LEDs 1 s on / 1 s
off, JPEG quality 95, web port 80, OTA project names `hotel_monitor_fw`, `herc_hotel_fw` and `herc_hotel_p4` with a 120 s
self-test and 30 s stable window, BME688 heater 300 °C for 100 ms.

The defaults must set every schema key (host test `test_config_load` asserts completeness). Cross-field
rules (`hh_config_validate`): one transport enabled, endpoints are `mqtt://ipv4:port` and `tcp/ipv4:port`,
leak thresholds ordered, debounce ≤ 1 s, leak needs `j2_analog` enabled, a delimiter in delimiter mode,
fixed length ≤ 256, every full ROS name ≤ 120 chars and every zenoh key expression ≤ 400 chars. Parsing
allocates heap (libyaml) and runs only at boot. `status/boot.config_schema` reports the schema in use.

History: schema 1 (149 keys, 2026-10) had a runtime overlay stored in NVS with a trial/confirm cycle; it was
removed on 2026-11-02 along with its five HTTP endpoints and the web editor (§6).

## 4. Interfaces

Namespace `NS` = `device.namespace` (default `/hotel_<mac3>`; both site overlays set `/herc/hotel`, the bench used `/hotel_e19347` until 2026-11-02); MQTT root `R` = `NS` without the
leading `/`. Every topic below is overridable in YAML. Raw values are ADC-native: `proportional_value = raw / 32768`,
`scale = PGA full-scale volts`, so `volts = proportional_value × scale` is the ADC-pin voltage; the front-end
constants in §1 are for topside use only.

### 4.1 ROS 2 (domain 0, node `hotel_<mac3>`, reliable / volatile / keep-last 10, zenoh client of `rmw_zenohd`)

| Topic (under `NS`) | Type | Rate | Notes |
|---|---|---|---|
| `j1_analog` … `j4_analog` | `io_interfaces/RawAnalogArray` | 10 Hz, new sweeps only | `TYPE_VOLTAGE`; invalid channels **omitted**; array published even when empty |
| `leak` | `io_interfaces/RawDigitalArray` | 10 Hz | J2 leak channels ch0..3; `state=true` = WET (electrically LOW); `unknown` channels omitted. Was `j2_digital` until 2026-11-03: J2 is leak hardware and the firmware applies the wet/dry verdict, so the topic says so |
| `env/temperature`, `…/relative_humidity`, `…/pressure` | `sensor_msgs/Temperature` (°C), `RelativeHumidity` (0..1), `FluidPressure` (Pa) | 1 Hz | BME688 |
| `j5_serial` | `io_interfaces/RawPacket` | per frame | stamp = frame completion. Was `j5_serial/from_device` until 2026-11-03 (the suffix is a roship_io output convention; J5 is RX-only) |
| `bender/resistance` | `io_interfaces/RawAnalogArray` | on each accepted frame, ≤ 10 Hz, and when a channel goes stale | `serial_j5.parser: bender` (default). Bender BGF frames decoded on board (`app/bender.c`, checksum enforced): `channel_id` = Bender id 0..3, `scale 1.0`, `proportional_value` = resistance in kΩ, `TYPE_VOLTAGE` — the shape `ixys_driver` uses for its GFD kΩ readings. Channels without a frame for 5 s are omitted. Raw frames keep flowing on `j5_serial` |
| `bender/fault` | `io_interfaces/RawDigitalArray` | with `bender/resistance` | `state=true` = the device sent status 0 (status 1 = healthy, the legacy bridge rule was `ok_if 1`); stale channels omitted |
| `cmd/ring` (subscribe) | `std_msgs/ColorRGBA` | — | a = white 0..1; ≥20 B CDR, encapsulation checked, non-finite / out-of-range rejected |
| `state/ring` | `std_msgs/ColorRGBA` | on change + 10 s | |
| `state/nav_leds` | `io_interfaces/RawDigitalArray` | on change + 10 s | ch0 port, ch1 stbd; `true` = LED on (GPIO low); no command path in v1 |
| `/diagnostics` (absolute) | `diagnostic_msgs/DiagnosticArray` | 1 Hz | Four statuses (trimmed from ten on 2026-11-03), named `<ns without '/'>: <component>` with `hardware_id` = the same namespace string (`herc/hotel`), so a board swap keeps the names; the MAC-derived device name and the firmware version are key-values of `system`. `leak` (ERROR on WET, WARN on unknown, per-channel state), `bender` (when the parser is on: ERROR on a device fault, STALE with no frames, WARN when only unparsable frames arrive; per-channel kΩ, `bad_frames`; kΩ thresholds are topside policy), `adc` (one status: WARN when an enabled port's ADC is absent — no 24 V on J3/J4 — or has bus errors; `j1..j4` ok/absent/disabled, `errors`), `system` (WARN until self-test passes or while MQTT is down; `device`, `fw`, `uptime_s`, `internal_free`, `sweeps`, `overruns`, `mqtt`, `pub_fail`, `env`, `serial_drops`) |

`header.stamp` is sweep start in UTC once SNTP has synchronised (`health.sntp.synced`), otherwise 0. `header.frame_id` is empty on every topic: environmental and power readings have no
transform, so no tf frame is claimed (changed 2026-11-02; until then it was `<device>/jN`). The data topics sit
directly under the namespace (`j4_analog`, not `status/j4_analog`: the prefix was a legacy carry-over, dropped 2026-11-02);
MQTT keeps `status/{online,boot,health,ota}` for board status as distinct from channel data. RIHS01 type
hashes are generated from the Lyrical container and checked in `tests/`.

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
| `cmd/ring`, `cmd/ota`, `cmd/reboot` (subscribe) | — | JSON ≤256 B (ota 384), known keys only, finite numbers; retained and fragmented deliveries rejected; everything but `boot_previous` rejected while the image is unverified |

### 4.3 HTTP (port 80, no authentication — trusted network only, banner on `/`)

`GET /` dashboard (status, raw values, camera, OTA); `GET /api/status`; `POST /api/reboot`; `GET|POST /api/ota`
(URL), `POST /api/ota/boot_previous`; `GET /api/snapshot` (raw values as JSON); camera `/snapshot.jpg` and the
`/focus` lens-adjustment page. Nine routes. Mutating requests require `Content-Type: application/json`.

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

**Fault behaviour exercised on the bench (no build-time injection framework):** forced self-test failure on an
unverified image → boot slot switched (§6, Phase 2); zenoh router restart → session reconnects, no reset (soak 2026-11-03: data back within 1.3–3.5 s of the router returning after 2 min and 20 min outages; health shows `reconnects` 0 throughout and `pub_fail` only during the 20 min outage — zenoh-pico's internal reconnect is not visible in health, known gap)
(Phase 6); unpowered isolated ADCs → `absent`, nulls, periodic re-detection (Phase 3); broker frozen 45 s
(SIGSTOP) → MQTT disconnect noticed at +15 s, 5 reconnect attempts, zenoh and sampling unaffected, `pub_fail` 0,
reconnected within 5 s of resume, same `boot_id` (Phase 7).

**Time:** `t_ms` is `esp_timer` monotonic. `time.sntp` (esp_netif_sntp, server from YAML) sets UTC; `health.sntp`
reports `synced` (last sync within `max_age_s`), `last_sync_age_s` and `utc_ms`; ROS `header.stamp` is 0 until
synced. Verified on the bench against chrony on the Mac (2026-10-29, §6): a board that had run 8 h with no
reachable server synchronised 4 min after the server appeared (lwIP retry back-off, no reboot), and the ROS
`header.stamp` then matched the host clock within 1 s. T3 remains open only for the field server address.

**Validity:** per-channel status OK / DISABLED / ABSENT / BUS_ERROR / TIMEOUT / CFG_MISMATCH at sample
time; readers turn OK samples older than 3 × period into STALE. Invalid channels publish
`valid:false` with null values. Leak: `unknown` until `debounce_samples` consecutive raw samples
agree; WET at or below `wet_below_v`, DRY at or above `dry_above_v`, held in between.

**MQTT delivery:** publishes use `esp_mqtt_client_publish` (sent from the caller, bounded by
`network_timeout_ms`). `esp_mqtt_client_enqueue` is not used: esp-mqtt 1.0.0 drains one queued item
per client-task loop iteration and that loop blocks on a 1 s poll, so the outbox saturated within
seconds at telemetry rates (bench: `pub_fail` 643 in 191 s, health never delivered).

## 6. Test evidence

| Date | Build | Board | Test | Result |
|---|---|---|---|---|
| 2026-11-03 | **Bender decoding on board** (`b443b24`…`41a92eb-bench`) | hotel + A2D test board UART mode 2 (owner approval 2026-11-03 for this session), Lyrical container, mosquitto | Test board set to ch0 50000 kΩ status 1, ch1 1200 status 1, ch2 75 status 0, ch3 500 status 1 (four frames per 500 ms). ROS `bender/resistance` carried exactly those four `proportional_value`s with `scale 1.0`, `bender/fault` true only on channel 2, one array per 4-frame burst (≈ 2 Hz); `/diagnostics` `bender` at level ERROR `fault ch2` with `75 kOhm fault` and the three healthy kΩ values; MQTT `bender/chN/state` one object per frame (89 per channel in 45 s, values exact), health `bender_frames` 356 = `frames` 356, `bender_bad_checksum` 0, `bender_unparsed` 0, no publish failures on either transport. After STOP each channel published one `valid:false` and the arrays emptied (5 s staleness). **Bug found on the first run (`6641d82`)**: channel 3, whose frame lands ≈ 2 ms after the others, flapped to `valid:false` five times in 55 s because the age check `now - t_ms` underflowed when the frame was stamped after the publisher sampled its clock — fixed in `41a92eb` (`hh_bender_ch_valid`, same guard in `hh_sample_status`), regression test added, re-run clean. Without a device: topics present, diagnostics STALE `no frames`, counters 0, snapshot nulls. | pass after fix |
| 2026-11-03 | **13.3 h soak with test-board stimulus** (`bf0643b-bench`) | hotel, A2D test board driven (owner approval 2026-11-02), bench router + mosquitto + chrony, three scheduled router outages (`tools/soak.py run … --stimulus`) | 21:58 → 11:14 (`uptime_s` 47,811), same `boot_id`, `ota_state` `valid`, 1 `status/boot`, no `offline`. Sampler 478,079 sweeps (= 10.00 Hz), 0 overruns, 0 bus errors, 0 bus resets, 51.7 ms avg / 78 ms max; all four ADCs `present` in every one of the 4,778 health samples. Internal heap free 321,435 → 321,559 B, minimum 313,711 B (flat). Stack HWM minima: led_ctrl 1,088, serial_rx 1,512, i2c_sampler 1,932, supervisor 2,032 B. MQTT `reconnects` 0, `pub_fail` 0. ROS (rclpy counter on `j2_analog`, `j2_digital`, `/diagnostics`): 463,126 of 477,600 expected analog messages; the 14,474 missing all fall inside the router outages (120 s, 121 s, 1,200 s); 763 clean minutes with 599–600 messages each, max gap 145 ms, max |stamp − receive| 262 ms. Data resumed ≈ 3.5 s, 2.1 s and 1.3 s after `docker start` of the router (second-resolution log), no reboot, `reconnects` 0: zenoh-pico's internal reconnect handled all three; the board-level reconnect path was again not exercised. zenoh `pub_fail` stayed 0 through both 2 min outages but counted 25,213 (≈ 21/s from +5 s to the end) during the 20 min one while the failure streak never reached the limit of 10 (some publishes kept returning OK); the asymmetry is not explained by the counters alone and had no effect on recovery — open observation, see §5. Stimulus: leak1 toggled every 10 min → 80 `event/leak` transitions, `wet_events` 40, WET seen on ROS; 374,700 J5 frames, 0 overflow/ring/overlong drops (749,400 `dropped_empty` are the simulator's line endings); J1 0.81 V, J3 1/5 V, J4 1/2/3/4 V as commanded. SNTP synced (hourly), camera ready, 0 errors. Report: `tools/soak.py report`. | pass |
| 2026-11-02 | Release `3d94eec-bench` (build-time config, trimmed camera component, 9 HTTP routes) | hotel via OTA from `3762309-bench` | OTA 26 s, `pending_verify` → self-test pass → `valid` at +27 s on `ota_1`; `status/boot` carries `config_schema: 2` and no `config` block. Route probe: `/api/status`, `/api/ota`, `/api/snapshot`, `/snapshot.jpg` (37.7 KB JPEG), `/focus`, `/` all 200; `/api/config`, `/api/ota/inactive.bin`, `/camera_status` 404; dashboard has no Config tab; `/api/ota` JSON without `inactive_image_len`. Ring over MQTT: `state/ring` 25 ms after the command. Health: zenoh `up`, MQTT connected, camera ready, 0 overruns; internal heap free **319,979 B** (was 278,139 B: the removed overlay buffers freed ≈ 40 KB). Camera init unchanged with the trimmed Kconfig (same 6 `CONFIG_EXAMPLE_*` values in `sdkconfig`). | pass |
| 2026-11-02 | Release `3762309-bench` (zenoh fixes + schema 2) | hotel via OTA from `da54c5f-bench` | OTA 26 s, `pending_verify` → self-test pass → `valid` at +27 s on `ota_0`. The stored schema-1 overlay (`status.health_period_s: 5`, gen 3) was rejected at boot as designed: `config.source: safe_mode`, `error: stored confirmed overlay has an unsupported schema`; `POST /api/config/reset` erased it, reboot → `source: default`, self-test pass. | pass |
| 2026-11-02 | Ring command path (`3762309-bench`) | hotel, MQTT publisher on the Mac, `ros2 topic pub` in the Lyrical container | single MQTT `cmd/ring` → `state/ring` on the broker **24 ms** later (was up to 1 s through the supervisor loop); burst of 5 commands (g = 10…50) within 10 ms → `state/ring` g = 10, 40, 50: intermediate commands overwritten, last one wins, nothing rejected; ROS `ColorRGBA {a: 0.2}` → `state/ring source=ros w=51` (docker start-up dominates the 1.4 s, latency not measurable this way); `pattern: default` restores the blink. Missing `pattern` is rejected `missing` on `event/cmd_result`. | pass |
| 2026-11-02 | Router outage 90 s (`3762309-bench`) | hotel, `docker stop hh_lyrical-router-1` for 120 s | Board health throughout: `zenoh.state up`, `reconnects 0`, `pub_fail 0`, MQTT unaffected, sampler 10 Hz with 0 overruns; internal heap free rose from 278,139 to 285,475 B while the router was away (no TX buffering) and returned to 279,815 B, minimum unchanged at 270,607 B. After `docker start`: `ros2 node list` shows `/hotel_e19347` exactly once, `j2_analog` publisher count 1. zenoh-pico's own reconnect handled the outage and re-declared every entity; the board-level reconnect path (the session-close fix) was **not** exercised because a publish with no matching subscriber returns OK (write filter), so `pub_fail` never reached its limit. Health does not show router outages: known gap. | pass (fix verified by inspection only) |
| 2026-10-29 | Power cycle (`da54c5f-bench`) | hotel, mains pulled and restored by the owner, MQTT watcher on the bench broker | Power removed ≈ 08:10:30: broker published the Last Will `status/online offline` (retained) within the 22.5 s keepalive window (seen by 08:10:45). Power restored: `online` + `status/boot` `reset_reason: power_on`, `self_test: pending`, first `state/ring` / `state/nav_leds` at `t_ms` 3418 (MQTT up 3.4 s after app start), `self_test: pass` and `ota_state: valid` at +28 s, new `boot_id`. Owner observed the ring bright white for ≈ 2 s, then the default red blink; nav LEDs toggling about once per second (2 s period) with no glitch. The owner re-plugged the board three more times to watch the LEDs; all four boots reported `power_on` (none brownout or a crash) and behaved identically. | pass (ring white flash documented in §1) |
| 2026-10-29 | 8.3 h soak (`da54c5f-bench`) | hotel, both transports, bench router + mosquitto | `uptime_s` 29,980, same `boot_id`; sampler 299,781 sweeps (= 10.00 Hz), 0 overruns, 0 bus errors, 0 bus resets, 41.9 ms avg / 79 ms max; MQTT `reconnects` 0 `pub_fail` 0; zenoh `up`, `reconnects` 0, `pub_fail` 0; internal heap free 277,923 B, minimum 269,743 B (no downward trend); camera ready, 0 errors; `ota_state` `valid`. Covers the Phase 6 1 h no-drop soak. | pass |
| 2026-10-29 | SNTP sync (`da54c5f-bench`) | hotel, chrony 4.9 on the Mac (`local stratum 10`, bound to 192.168.65.108:123) | Board up 29,410 s with `health.sntp.synced:false`; chronyd started 07:23; `synced:true` with `utc_ms` 1793273236412 (= 2026-10-29 11:27:16 UTC, correct) at 07:27:16 — recovered through lwIP's own retry, no reboot; `ros2 topic echo status/j2_analog` header stamp `1793273306` vs host `date -u +%s` `1793273306`. | pass |
| 2026-10-29 | Legacy retained cleanup | bench mosquitto | `tools/clear_legacy_retained.sh --execute` (run by the owner) cleared the 7 `herc-hotel-p4/…` topics; the 40 `homeassistant/…/herc_hotel_p4_*/config` entries survived because the script's filter mixed `+` with text in one level (invalid, matched nothing). Filter fixed (`homeassistant/+/+/config` + grep); owner re-ran it; `--retained-only` subscription to both trees now returns nothing. | pass |
| 2026-10-28 | **Bootloader replaced** (`4a1d50e`→`fb9ab5f-bench`) | hotel via USB serial + OTA | Original bootloader (24 KB region read back, sha256 `c68ec3e5…`) replaced at 0x2000 by the project bootloader with `BOOTLOADER_APP_ROLLBACK_ENABLE`; board back on `ota_1` `valid` 12 s later. Proof 1 (`4a1d50e`, app-level path): forced-fail OTA to `ota_0` booted `pending_verify`, failed, `esp_ota_set_boot_partition(other)` → `ota_1` re-booted as `pending_verify` → self-test → `valid`; `ota_0` left `aborted` by the bootloader. Proof 2 (`fb9ab5f`, native path): forced-fail OTA to `ota_1` booted `pending_verify`, failed, `esp_ota_mark_app_invalid_rollback_and_reboot` → console `esp_ota_ops: Rollback to previously worked partition` → `ota_0` running `valid` with no re-verification, `ota_1` `invalid`; offline 13 s. T10 closed for the bench unit; `bsp_boot_guard` kept for units with the original bootloader. | pass |
| 2026-10-28 | **Phase 10 acceptance** (`4a1d50e-bench`) | hotel + A2D test board (outputs driven with owner approval) | 57 checks, 0 failed, 1 note — full table in `docs/ACCEPTANCE_2026-10-28.md`. J4 0.5–5.0 V on all 4 channels within −2.4…+5.5 LSB of expected counts (sd ≤ 0.5 LSB); J3 4/12/20 mA → 1/3/5 V within −25 LSB (−0.09 %, simulator side); J1 100/300/500 µA → 0.270/0.811/1.351 V (+0.2…+6.4 LSB); 5.0 V not flagged saturated/over_vdd. 24 V removal → `absent`/nulls in 0.20 s, ROS array empty; restore → valid in 0.13–0.37 s. Leaks 1–5 → only the matching channel (4 and 5 → ch3) WET in 0.25–0.32 s and DRY in 0.13–0.21 s after the test-board reply, `event/leak` per transition, `wet_events` 1/1/1/2. UART mode 1 and 2 frames byte-exact on MQTT and ROS `RawPacket` (Bender checksum `*50` verified), 80 frames, 0 overflow/ring/overlong drops. ROS `j4_analog` 9.96–9.99 Hz while MQTT carried all 6 J3/J4 channels. Hotel: same `boot_id` throughout, sweep max 80 ms, 0 overruns, 0 bus errors, 0 pub failures on either transport. Hotel power-cycle output observation done 2026-10-29 (row above). | pass |
| 2026-10-28 | Phase 7 broker stall (`4a1d50e-bench`) | hotel, bench mosquitto frozen with SIGSTOP for 45 s | MQTT `connected` false at +15 s (keepalive 15 s), `reconnects` 1→5 during the stall, `pub_fail` 0, zenoh `up` and `pub_fail` 0 throughout, sampler exactly 50 sweeps per 5 s with 0 overruns, same `boot_id`; reconnected ≤ 5 s after SIGCONT, retained `status/online` = `online`. | pass |
| 2026-10-28 | Phase 7/8/9 images (`81bfdff-bench`, `4a1d50e-bench`) | hotel | new→new OTA twice, self-test pass at +27 s each; `GET /` serves the 10,789 B dashboard (`text/html`); `health.sntp` `{enabled:true, synced:false, last_sync_age_s:null, utc_ms:null}` (no NTP server on the bench); supervisor stack margin raised from 20 % to 36 %; trial-rejection reason now stored in NVS and replayed once in `status/boot.config.error` (code path built; reject re-test not repeated). | pass |
| 2026-10-28 | Phase 6 ROS 2 end-to-end (`c82ea22-bench`) | Lyrical container (rmw_zenoh_cpp 0.10.6) via rmw_zenohd | `ros2 topic list`: 12 hotel topics + `/diagnostics`; node `/hotel_e19347`; `topic info -v /hotel_e19347/status/j4_analog` type hash `RIHS01_89aeaa9a…` = generated table, RELIABLE/VOLATILE; `echo j2_analog` → 4 channels, scale 6.144, proportional ≈ 0.789; `echo ambient/temperature` 29.7 °C; `/diagnostics` per-component statuses (adc 0x4a/0x4b "absent", leak "dry"); `topic pub cmd/ring ColorRGBA {a: 0.2}` → `cmd_result accepted source ros`, `state/ring` w=51 expires 600 s on MQTT and a=0.2 on ROS; board uptime 1104 s, `pub_fail` 0, `rx_count` 1. Header stamps are 0 until SNTP (Phase 7). | pass |
| 2026-10-28 | Phase 6 zenoh bring-up (`8c1b6dd`…`c82ea22-bench`) | hotel + rmw_zenohd in colima (192.168.65.108:7447) | all 13 topics discovered by Lyrical `ros2` with correct types; `j2_analog` at 9.98 Hz for 95 s with a subscriber. **Failures found and fixed on the bench:** (1) `picoros_interface_is_up()` before first open → load fault (boot guard switched slots after 3 boots); (2) with no subscriber the router expired the session at 60 s because the idle read future starved keep-alive/lease, then the executor spun on the closed socket until the task watchdog fired — fixed by `Z_RUNTIME_IDLE_READ_TASK_SLEEP=20` and zp-0002; (3) `i2c_master_probe` false positives on unpowered isolated ADCs flooded the console. `c82ea22`: session up at +5 s, held >135 s with no subscriber, `pub_fail` 0, no watchdog. | pass after fixes |
| 2026-10-28 | Trial configuration paths (`e2bd426`/`a6a2cde-bench`) | hotel | accept: overlay `status.health_period_s: 5` stored as gen 1 `trial` → reboot → applied (health every 5 s) → self-test pass → `confirmed`; `/api/config` returns the overlay with `X-Config-*` headers. **Reject path failed**: an MQTT-off/zenoh-on overlay was *confirmed* because `run_selftest` fed a hard-coded `zenoh_enabled=false` placeholder, so no transport criterion applied. Fixed to use the configured flag (zenoh-only configurations are rejected until Phase 6 provides a session). Board restored over HTTP (gen 3 confirmed). | accept pass / reject **fail → fixed, re-test pending** |
| 2026-10-28 | Phase 3 sampling + telemetry (`e2bd426-bench`) | hotel 192.168.65.148, test board off | new→new OTA via `cmd/ota` (progress 10 %…100 %, verifying, rebooting, up in 7 s), self-test pass → `valid` at +27 s; per-channel telemetry at 1 Hz; J1 ≈ 0 V valid (raw −1), J2 ≈ 4.85 V ×4, leak `dry` retained, J3/J4 `absent` with null values; BME688 27.7 °C / RH 0.307 / 102.9 kPa / 81 kΩ; health every 10 s; `config/leak` on connect. Sampler: 10 Hz, 35 ms avg / 98 ms max sweep, 0 overruns, 0 bus errors. | pass |
| 2026-10-28 | Phase 3 first image (`9108a39-bench`) | hotel | sampler correct, but `pub_fail` 643: esp-mqtt enqueue outbox saturated (health and self-test boot update never delivered); BME688 189 read errors with the separate status peek | **fail** → fixed in `e2bd426` (direct publish; trigger/wait/get_data) |
| 2026-10-28 | Phase 2 command authority (`e2df7fa-bench`) | hotel 192.168.65.148 | `cmd/reboot` 1 s after an unverified boot → `cmd_result rejected unverified`; same image passed 26 s later and was marked `valid` | pass |
| 2026-10-28 | Phase 2 rollback proofs (`e2df7fa-bench`) | hotel 192.168.65.148 | serial-flashed `e2df7fa-bench` passes self-test at +27 s and `ota_state` flips `new → valid`; `cmd/ota {"action":"boot_previous"}` → legacy online in 7 s on `ota_0`; legacy OTA of a `HH_TEST_FORCE_SELFTEST_FAIL` build → `success_restarting`, legacy back online 11 s later (unverified image failed its first self-test tick and switched the boot slot before MQTT connected, so the failure is console-only by construction). | pass |
| 2026-10-28 | Phase 2 recovery + bring-up (`1e5c1dd-dirty-bench`, static buffers) | hotel 192.168.65.148 via USB serial | console confirmed `Stack protection fault` in task main each boot; fixed image written to `ota_1` over serial; boots, link, IP, MQTT in 6 s; `status/boot` → `self_test: pass`; health/`/api/status`/`/api/ota` OK; planned reboot publishes `offline`, returns in 7 s with a new `boot_id`; a retained `cmd/reboot` delivered on reconnect is rejected `retained` without rebooting; legacy archived from `/api/ota/inactive.bin` (1,149,168 B, valid, sha256 23fc8d20…adaf5). Slot state stays `new` → bootloader has no rollback. | pass |
| 2026-10-28 | Phase 2 first OTA (`1e5c1dd-dirty-bench`) | hotel 192.168.65.148 | legacy OTA accepted the image (`started` → `success_restarting`); new image never reached the network; legacy never returned | **fail**. Root cause: three ~4 KB `hh_config_t` locals on the 8 KB main-task stack. Bootloader does not roll back (T10 = no). Board needs serial recovery; fixed in the next build with static buffers and `bsp_boot_guard`. |
| 2026-10-28 | Phase 1 config core | none | 4 host test suites (loader rejections with line/col, overlays, cross-field validation, emit round trip, blob CRC, names, ADS1115 register/timing math) under UBSan; IDF build of `app` + `libyaml` with `-Werror -Wconversion` | pass |
| 2026-10-28 | Phase 0 skeleton | none | `idf.py build` (IDF v5.5.1, all legacy component versions resolved identically); chip-rev window min 1 / max 199 = legacy; host harness (Unity + UBSan) | pass. Apple clang ASan runtime hangs on this host; ASan disabled by default. |
