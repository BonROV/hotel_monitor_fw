# Phase 10 acceptance with the A2D test board — 2026-10-28

Hotel `4a1d50e-bench` (192.168.65.148, `ota_1`), test board `herc-simulator-operator-1.2-leak-arm-20261018`
(192.168.65.60), five Jn→Jn cables, JP1 fitted. Driven by `tools/phase10_acceptance.py` with the owner's
approval given the same day; each group below is one invocation (the driver sends `/api/stop` on exit).
Tolerances: analog ±0.2 % + 3 LSB of the expected ADS1115 count (`V / 6.144 × 32768`), J1 ±1 % (2.7 kΩ sense
resistor tolerance dominates). The test board has no ADC of its own, so "expected" is its commanded output.

Observations that are properties of the simulator, not the hotel: a *disabled* pressure output sits at
6.7 mV (35 LSB), not 0 V; the level outputs read 0.05–0.09 % low at 12–20 mA (DAC8760 + 250 Ω); the mode 1
UART test pattern contains a NUL, so the default framing (delimiters CR/LF/NUL, empty frames dropped) splits
each 10-byte burst into `55 AA` and `FF 48 45 52 43`, and `dropped_empty` counts the LF-after-CR and
NUL-after-CRLF gaps (by design). The hotel power-cycle output observation was done on 2026-10-29 (see `docs/DESIGN.md` §6): Last Will fired
within the keepalive window, `reset_reason: power_on`, self-test pass at +28 s; the ring shows bright white for
≈ 2 s before the first frame (hardware power-on state, documented in DESIGN.md §1), nav LEDs clean.


## Group: analog

| Result | Test | Detail |
|---|---|---|
| PASS | baseline 24 V off: j3/j4 absent, j1 valid | j4=absent j3=absent j1 raw=0 |
| PASS | 24 V restore -> j3/j4 valid within 1.1 s | 0.37 s after config reply (apply took 0.12 s) |
| PASS | A j4_analog ch0 1.000 V | raw mean 5332.0 (sd 0.3, n=20) = 0.9998 V; expected 5333 ±14; err -1.3 LSB |
| PASS | A j4_analog ch1 2.000 V | raw mean 10667.5 (sd 0.5, n=20) = 2.0002 V; expected 10667 ±24; err +0.9 LSB |
| PASS | A j4_analog ch2 3.000 V | raw mean 16003.2 (sd 0.4, n=20) = 3.0006 V; expected 16000 ±35; err +3.2 LSB |
| PASS | A j4_analog ch3 4.000 V | raw mean 21334.6 (sd 0.5, n=20) = 4.0002 V; expected 21333 ±46; err +1.3 LSB |
| PASS | A j3_analog ch0 1.000 V | raw mean 5331.6 (sd 0.5, n=20) = 0.9997 V; expected 5333 ±14; err -1.7 LSB |
| PASS | A j3_analog ch1 5.000 V | raw mean 26642.5 (sd 0.5, n=20) = 4.9955 V; expected 26667 ±56; err -24.2 LSB |
| PASS | A j1_analog ch0 0.270 V | raw mean 1440.0 (sd 0.2, n=20) = 0.2700 V; expected 1440 ±17; err +0.0 LSB |
| PASS | B j4_analog ch0 4.000 V | raw mean 21331.2 (sd 0.4, n=20) = 3.9996 V; expected 21333 ±46; err -2.2 LSB |
| PASS | B j4_analog ch1 3.000 V | raw mean 16002.1 (sd 0.3, n=20) = 3.0004 V; expected 16000 ±35; err +2.1 LSB |
| PASS | B j4_analog ch2 2.000 V | raw mean 10669.0 (sd 0.3, n=20) = 2.0004 V; expected 10667 ±24; err +2.3 LSB |
| PASS | B j4_analog ch3 1.000 V | raw mean 5331.9 (sd 0.2, n=20) = 0.9997 V; expected 5333 ±14; err -1.4 LSB |
| PASS | B j3_analog ch0 3.000 V | raw mean 15990.0 (sd 0.2, n=20) = 2.9981 V; expected 16000 ±35; err -10.0 LSB |
| PASS | B j3_analog ch1 3.000 V | raw mean 15987.0 (sd 0.0, n=20) = 2.9976 V; expected 16000 ±35; err -13.0 LSB |
| PASS | B j1_analog ch0 0.810 V | raw mean 4323.2 (sd 0.4, n=20) = 0.8106 V; expected 4320 ±46; err +3.2 LSB |
| PASS | C j4_analog ch0 2.500 V | raw mean 13332.0 (sd 0.2, n=20) = 2.4997 V; expected 13333 ±30; err -1.4 LSB |
| PASS | C j4_analog ch1 0.500 V | raw mean 2666.0 (sd 0.0, n=20) = 0.4999 V; expected 2667 ±8; err -0.7 LSB |
| PASS | C j4_analog ch2 4.500 V | raw mean 24005.8 (sd 0.4, n=20) = 4.5011 V; expected 24000 ±51; err +5.8 LSB |
| PASS | C j4_analog ch3 5.000 V | raw mean 26669.2 (sd 0.4, n=20) = 5.0005 V; expected 26667 ±56; err +2.5 LSB |
| PASS | C j3_analog ch0 5.000 V | raw mean 26647.1 (sd 0.3, n=20) = 4.9963 V; expected 26667 ±56; err -19.6 LSB |
| PASS | C j3_analog ch1 1.000 V | raw mean 5330.9 (sd 0.2, n=20) = 0.9996 V; expected 5333 ±14; err -2.4 LSB |
| PASS | C j1_analog ch0 1.350 V | raw mean 7207.0 (sd 0.0, n=20) = 1.3513 V; expected 7200 ±75; err +7.0 LSB |
| PASS | C j4 ch3 5.0 V flags | saturated=False over_vdd=False volts=5.001 |
| NOTE | D disabled pressure ch0 (simulator drives 0 V) | raw mean 35.55 (sd 0.5) = 6.7 mV: the test board's output floor, hotel reports it as measured |
| PASS | D disabled level ch0 (Hi-Z) stays valid | status=ok volts=0 |
| PASS | D temp disabled -> J1 ~0 V | raw=1 |
| PASS | hotel stayed up (same boot_id), no overruns/bus errors/pub failures | uptime 1700 s, sweeps 16982, sweep max 80 ms, bus_errors 0, bus_resets 0, adc errors {'0x48': 0, '0x49': 0, '0x4a': 0, '0x4b': 0}, mqtt pub_fail 0, zenoh pub_fail 0 |

## Group: power

| Result | Test | Detail |
|---|---|---|
| PASS | 24 V removal -> j4 invalid within 1 s | 0.20 s after stop reply; status=absent raw=None |
| PASS | MQTT j4 ch0 after loss: valid:false with nulls, never 0 | 1 msgs, statuses ['absent'] |
| PASS | ROS j4_analog with 24 V off: channels omitted | channel_ids=[] (87 B echoed) |
| PASS | 24 V restore -> j4 valid within 1.1 s (2nd) | 0.32 s |
| PASS | hotel stayed up (same boot_id), no overruns/bus errors/pub failures | uptime 1316 s, sweeps 13141, sweep max 80 ms, bus_errors 0, bus_resets 0, adc errors {'0x48': 0, '0x49': 0, '0x4a': 0, '0x4b': 0}, mqtt pub_fail 0, zenoh pub_fail 0 |

## Group: ros

| Result | Test | Detail |
|---|---|---|
| PASS | ROS j4_analog RawAnalogArray values | ids=[0, 1, 2, 3] volts=[0.9998, 2.0003, 3.0006, 4.0003] scale=[6.144000053405762] |
| PASS | ROS j3_analog 4/20 mA -> 1/5 V | volts=[0.9998, 4.9954] |
| PASS | ROS j4_analog rate ~10 Hz while MQTT publishes | rates=[9.96, 9.97, 9.973, 9.978, 9.978, 9.983, 9.986, 9.987, 9.988, 9.991, 9.988] |
| PASS | MQTT j3/j4 all 6 channels valid during ROS checks | 96 msgs over 15 s on 6 topics |
| PASS | hotel stayed up (same boot_id), no overruns/bus errors/pub failures | uptime 1588 s, sweeps 15857, sweep max 80 ms, bus_errors 0, bus_resets 0, adc errors {'0x48': 0, '0x49': 0, '0x4a': 0, '0x4b': 0}, mqtt pub_fail 0, zenoh pub_fail 0 |

## Group: leaks

| Result | Test | Detail |
|---|---|---|
| PASS | leaks all open -> all dry | ch0=4.85V/dry ch1=4.85V/dry ch2=4.85V/dry ch3=4.86V/dry |
| PASS | leak input 1 closed -> only ch0 WET within 0.5 s | snapshot WET after 0.32 s (apply 0.11 s); wet=[0]; ch0 -0.000 V; event/leak 1 msg(s), first 0.31 s after reply |
| PASS | leak input 1 opened -> ch0 DRY within 0.5 s | 0.20 s |
| PASS | leak input 2 closed -> only ch1 WET within 0.5 s | snapshot WET after 0.26 s (apply 0.11 s); wet=[1]; ch1 -0.000 V; event/leak 1 msg(s), first 0.26 s after reply |
| PASS | leak input 2 opened -> ch1 DRY within 0.5 s | 0.21 s |
| PASS | leak input 3 closed -> only ch2 WET within 0.5 s | snapshot WET after 0.25 s (apply 0.11 s); wet=[2]; ch2 -0.000 V; event/leak 1 msg(s), first 0.24 s after reply |
| PASS | leak input 3 opened -> ch2 DRY within 0.5 s | 0.20 s |
| PASS | leak input 4 closed -> only ch3 WET within 0.5 s | snapshot WET after 0.28 s (apply 0.11 s); wet=[3]; ch3 -0.000 V; event/leak 1 msg(s), first 0.23 s after reply |
| PASS | leak input 4 opened -> ch3 DRY within 0.5 s | 0.14 s |
| PASS | leak input 5 closed -> only ch3 WET within 0.5 s | snapshot WET after 0.32 s (apply 0.11 s); wet=[3]; ch3 -0.000 V; event/leak 2 msg(s), first -0.11 s after reply |
| PASS | leak input 5 opened -> ch3 DRY within 0.5 s | 0.13 s |
| PASS | wet_events counters after sweep | ch0=1 ch1=1 ch2=1 ch3=2 |
| PASS | MQTT j2_digital payloads never report wet with valid:false | 66 msgs |
| PASS | hotel stayed up (same boot_id), no overruns/bus errors/pub failures | uptime 1396 s, sweeps 13945, sweep max 80 ms, bus_errors 0, bus_resets 0, adc errors {'0x48': 0, '0x49': 0, '0x4a': 0, '0x4b': 0}, mqtt pub_fail 0, zenoh pub_fail 0 |

## Group: uart

| Result | Test | Detail |
|---|---|---|
| PASS | UART mode 1 (10-byte pattern, 500 ms): frames split at NUL/CR exactly | 20 frames in 5 s, distinct=['55aa', 'ff48455243'] |
| PASS | ROS RawPacket mode 1 frame bytes | data=55aa |
| PASS | UART mode 2 (4 Bender frames / 500 ms): payload + checksum exact | 40 frames in 5 s, bad=0 sample=BGF 0 1 100000 5000 50 50000 *50 |
| PASS | ROS RawPacket Bender frame bytes | data=BGF 0 1 100000 5000 50 50000 *50 |
| PASS | serial counters: frames advanced, no overflow/ring/overlong drops | frames 158->238, overflow/ring/overlong drops [0, 0, 0], dropped_empty 235->353 (expected: LF after CR and NUL after CRLF) |
| PASS | hotel stayed up (same boot_id), no overruns/bus errors/pub failures | uptime 1603 s, sweeps 16012, sweep max 80 ms, bus_errors 0, bus_resets 0, adc errors {'0x48': 0, '0x49': 0, '0x4a': 0, '0x4b': 0}, mqtt pub_fail 0, zenoh pub_fail 0 |
