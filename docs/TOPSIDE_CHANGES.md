# Required topside (oet_ws) changes

Nothing in `oet_ws` is modified by this repository. The new firmware publishes raw, uncalibrated data under
a configurable namespace; the topside owns calibration. Both site overlays set the namespace to `/herc/hotel`
(MQTT root `herc/hotel`, since 2026-11-02; before that the bench used the MAC-derived `/hotel_e19347`) and read the
names below with that prefix.

## 1. MQTT diagnostics bridge (`src/herc/config/mqtt_diagnostics_bridge.yaml`, `node.py:138-140`)

* `topic_prefix: "herc-"` drops every topic that does not start with `herc-`. Change it to the new root
  (`herc` with a `/` separator, or a list including the bench root) or make it configurable per vehicle.
* Replace the `hotel_*` rules (they match the legacy `herc-hotel-p4/i2c/...`, `leak/..._volts`, `bender/+`
  topics, which no longer exist) with rules on the new payloads, for example:
  * `<root>/leak/ch0/state` … `ch3`: field `state` (`true` = WET) → `error_if state == true`,
    field `label` (`wet|dry|unknown`) → `warn_if label == "unknown"`.
  * `<root>/j4_analog/ch0/state`: field `volts` with topside-calibrated thresholds, `valid` must be true.
  * `<root>/env/state`: `temperature_c`, `relative_humidity` (0..1, not percent).
  * `<root>/status/health`: `self_test_passed`, `mqtt.pub_fail`, `sampler.overruns`, `zenoh.state`.
* Blocklist `<root>/cmd/#`, `<root>/status/boot`, `<root>/state/#`, `<root>/event/#` as needed.
* Payloads are flat JSON objects (no arrays); invalid values are `null`, never 0. `valid:false` must not be
  shown as a live reading.

## 2. Engineering UI bindings (`src/herc/config/RoShip Engineering.conf`)

`MqttNumericalDisplay` entries bound to `herc-hotel-p4/...` must move to the new topics and fields:

| Legacy binding | New topic / field | Linear calibration to enter (V = `volts`) |
|---|---|---|
| `i2c/motor_temperature` → `temperature_c` | `<root>/j1_analog/ch0/state` → `volts` | °C = 370.37·V − 273.15 (AD590 1 µA/K into 2.7 kΩ; the legacy firmware added an unexplained +0.93 °C) |
| `i2c/hydralic_comp`, `elec_comp` → `percent` | `<root>/j3_analog/ch0/state`, `ch1` → `volts` | % = 25·V − 25 (4–20 mA across 250 Ω) |
| `i2c/main_hyd_press` → `psi` | `<root>/j4_analog/ch0/state` → `volts` | legacy used a 6-point table (0 psi @1.004 V … 3000 @3.281 V): either add a piece-wise mode to the UI or use a linear fit |
| `i2c/aux_press_n` → `psi` | `<root>/j4_analog/ch1..3/state` → `volts` | psi = 1500·V − 750 (0.5–4.5 V = 0–6000 psi) |
| `leak/<name>_volts` → `volts` | `<root>/j2_analog/ch0..3/state` → `volts`; state on `leak/chN/state` | none |
| `bme688` → `temperature_c`, `humidity_pct` | `<root>/env/state` → `temperature_c`, `relative_humidity` (×100 for %) | none |
| `bender/herc_bender_*` → `resistance_kohm`, `status` | `<root>/bender/ch0..3/state` → `resistance_kohm`, `status` (1 ok / 0 fault), `fault`; legacy ids 0/1/2 = `herc_bender_ac_a` / `ac_b` / `48vdc` (plant names stay topside) | none; keep the bridge rule `status ok_if 1; resistance_kohm warn<500 err<100` on the new topic |

ROS path: `AnalogInputDisplay` on the `RawAnalogArray` topics `<ns>/j1_analog` … `j4_analog`,
`channelId` 0..3; `volts = proportional_value × scale` already holds ADC-pin volts, so the same linear
calibrations apply.

## 3. ROS 2 consumers

* Domain 0 by default; `transports.zenoh.domain_id` is configurable. The board is a zenoh **client** of
  `rmw_zenohd`; set `transports.zenoh.locator` to the router (`tcp/10.1.70.10:7447` reported for Nautilus).
* Topics (relative to the namespace): `j1_analog`…`j4_analog` (`io_interfaces/RawAnalogArray`),
  `leak` (`RawDigitalArray`, J2 channels, `state` true = WET), `env/{temperature,relative_humidity,pressure}`,
  `j5_serial` (`RawPacket`), `bender/resistance` (`RawAnalogArray`: `channel_id` = Bender id, `scale` 1.0,
  `proportional_value` = kΩ — the same shape as `ixys_driver`'s `status/gfd`, so `AnalogInputDisplay` works
  unchanged) + `bender/fault` (`RawDigitalArray`, true = device status 0), `state/ring` + `cmd/ring` (`std_msgs/ColorRGBA`, a = white),
  `state/nav_leds` (`RawDigitalArray`), `/diagnostics` (absolute).
* Invalid channels are **omitted** from the arrays. `DigitalManager` keeps per-channel state, so a channel
  missing from the latest `leak` message must be treated as unknown, not as its last value.
* `header.stamp` is 0 until SNTP is synchronised; `status/health.sntp.utc_ms` pairs with `t_ms` for mapping.

## 4. Bender serial frames (decoded on board since 2026-11-03, raw still forwarded)

The firmware decodes Bender frames on the board when `serial_j5.parser: bender` (the default) and publishes
`bender/resistance` / `bender/fault` (ROS) and `bender/chN/state` (MQTT) as in §2 and §3; nothing topside needs to parse
the frames. Raw frames are still forwarded unchanged (delimiters `\r`, `\n`, `\0` stripped) on
`<root>/j5_serial` (MQTT, raw bytes) and `<ns>/j5_serial` (ROS `RawPacket`), so a frame the parser rejects
(`health.serial.bender_bad_checksum` / `bender_unparsed`) can still be inspected. Frame format, as the A2D
test board emulates the device:

```
BGF <id 0-3> <status 0|1> <period_us> <high_us> <duty_permille> <resistance_kohm> *<XX>
```

`XX` = 8-bit sum of every byte from `B` up to and including the space before `*`, as two uppercase hex
digits (`services.c:1444-1458` in the legacy repo). `status` 1 = healthy, 0 = fault. Ids 0..2 were published
by the legacy firmware as `herc_bender_ac_a`, `herc_bender_ac_b`, `herc_bender_48vdc`; the new firmware keeps
the numeric id and leaves those plant names to the topside. The owner confirmed (2026-11-03) that the test
board emulates a real Bender, so the parser is verified against that emulation.

## 5. Legacy retained topics

`herc-hotel-p4/status`, `leak/threshold`, `i2c/motor_temperature/offset`, `ring/*`, `telemetry/mode`,
`ota/state` and 40 `homeassistant/.../herc_hotel_p4_*/config` entries were retained on the bench broker and
were cleared on 2026-10-29 (`docs/MIGRATION.md`, "Legacy retained cleanup"); a field broker that ran the
legacy image needs the same one-off cleanup.
