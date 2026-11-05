# Migrating the bench board from the legacy image

Bench: hotel board 192.168.65.148 (MAC 30:ed:a0:e1:93:47), broker/HTTP/DHCP on the Mac at
192.168.65.108. Legacy image `herc_hotel_p4` (`hotel-bench-20261018`) lives in `ota_0`.

## Facts learned on 2026-10-28

- **The bootloader originally on the bench board did not perform OTA rollback.** The first Phase 2 image
  crashed in `app_main` (stack overflow, see DESIGN.md test evidence) and the bootloader kept
  rebooting it instead of switching back to `ota_0`; slot states never left `new`. Consequences that
  remain in the firmware:
  - An app-level guard (`bsp_boot_guard`): after 3 consecutive boots without a self-test pass it sets
    the other slot as boot partition and restarts. Redundant on a rollback-capable bootloader, kept for
    boards that still carry the original one.
  - The first boot path stays small and simple; `-fstack-usage` is on for `main` and `bsp`.
- **Bench bootloader replaced on 2026-10-28** (owner approval, USB-C attached): the project's own
  bootloader (`CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y`, no anti-rollback, 22,672 B) was written at
  0x2000 with `idf.py -p /dev/cu.usbmodem5A7A0370011 bootloader-flash`. The original 24 KB region was
  read back first: `herc_hotel_ws/legacy/bootloader-bench-20261028.bin`, sha256
  `c68ec3e5883cd632a16d86e7a46257c170142db21140ce81f13d243e741ac0e7`. Since then a freshly updated slot
  boots as `pending_verify` and an image that fails its self-test (or crashes before marking itself
  valid) is abandoned by the bootloader itself — see DESIGN.md §6 for the forced-fail proofs. Other
  hotel units may still have the original bootloader: `ota_state: new` after an OTA is the tell.
- Legacy accepts any OTA URL shorter than 255 characters on `herc-hotel-p4/cmd/ota` (no retain).

Legacy archive (2026-10-28): `herc_hotel_ws/legacy/herc_hotel_p4-hotel-bench-20261018.bin`,
sha256 `23fc8d20230861906f3760e2e44ba78553f6ad080ee38eecdbd2184e156adaf5`, 1,149,168 bytes, valid image.

## Normal update (new firmware already running)

Project rename (2026-11-05): images are now `hotel_monitor_fw.bin` with project name `hotel_monitor_fw`.
A board running an image built before the rename (project name `herc_hotel_fw`, accepted names
`herc_hotel_fw` and `herc_hotel_p4`) rejects the new name at the OTA check. Update such a board over USB
serial once (below), or OTA it first with an image that still carries the old project name and lists
`hotel_monitor_fw` among `ota.accept_project_names`. Images from this repository accept all three names.

1. `idf.py -DHH_SITE=bench build`
2. `python3 -m http.server 8070 --bind 192.168.65.108 --directory build`
3. `mosquitto_pub -h 192.168.65.108 -q 1 -t hotel_e19347/cmd/ota -m '{"url":"http://192.168.65.108:8070/hotel_monitor_fw.bin"}'`
4. Watch `mosquitto_sub -h 192.168.65.108 -v -t 'hotel_e19347/status/#'`: `status/ota` progresses,
   then `status/boot` from the new image shows `self_test: pending` and, within ~35 s, `pass`.
5. Back-out: `mosquitto_pub -q 1 -t hotel_e19347/cmd/ota -m '{"action":"boot_previous"}'` or
   `curl -X POST -H 'Content-Type: application/json' http://192.168.65.148/api/ota/boot_previous`.

Verified 2026-10-28: `cmd/ota` from `e2df7fa-bench` to `9108a39-bench` and on to `e2bd426-bench`
(progress on `status/ota`, 7 s to `online`, self-test pass at +27 s). `ota_0` now holds a new-firmware
image; the legacy image is only available from the archive above.

## First update from the legacy image

1.–2. as above. Confirm `mosquitto_sub -C 1 -t herc-hotel-p4/health` shows `"partition":"ota_0"`.
3. `mosquitto_pub -h 192.168.65.108 -q 1 -t herc-hotel-p4/cmd/ota -m 'http://192.168.65.108:8070/hotel_monitor_fw.bin'`
4. Expect `herc-hotel-p4/ota/state` `started` then `success_restarting`, then
   `hotel_e19347/status/online online` and `status/boot` with `partition: ota_1`.
5. **Archive legacy before any further OTA** (the next OTA overwrites `ota_0`). Done on the bench on
   2026-10-28 (`legacy/herc_hotel_p4-hotel-bench-20261018.bin`); on another unit read the slot over USB:
   `esptool.py --chip esp32p4 -p PORT read_flash 0x20000 0x700000 legacy.bin` and record its sha256.

## Recovery over USB serial (board unreachable)

Connect the ESP32-P4-Nano's USB-C to the Mac. `ls /dev/cu.*` shows `cu.usbmodem*` (USB-Serial-JTAG)
or `cu.wchusbserial*`/`cu.usbserial*` (UART bridge). Then, from `hotel_monitor_fw/`:

```sh
source tools/env.sh
idf.py -p /dev/cu.XXXX monitor                 # read the panic / boot log, Ctrl-] to exit
# Option A: boot the legacy image in ota_0 again (otadata erased -> first OTA slot boots)
idf.py -p /dev/cu.XXXX erase-otadata
# Option B: write the fixed firmware into ota_1 only (0x720000) and keep otadata as is
esptool.py --chip esp32p4 -p /dev/cu.XXXX write_flash 0x720000 build/hotel_monitor_fw.bin
```

Never use plain `idf.py flash` for recovery: it writes the app to `ota_0` and destroys the legacy
image. Flashing a rollback-capable bootloader (`idf.py -p PORT bootloader-flash`, 0x2000) is a deliberate
provisioning step, not part of recovery; back the installed one up first
(`esptool.py --chip esp32p4 -p PORT read_flash 0x2000 0x6000 bootloader-backup.bin`).

## Legacy retained cleanup

Done on the bench broker on 2026-10-29: the 7 `herc-hotel-p4/...` retained topics and the 40
`homeassistant/.../herc_hotel_p4_*/config` discovery entries were cleared with `mosquitto_pub -r -n`. On
another broker, list them with `mosquitto_sub --retained-only -W 4 -t 'herc-hotel-p4/#' -t 'homeassistant/#' -F '%t'`
and clear each with `mosquitto_pub -h HOST -r -n -t <topic>`.

## Configuration (2026-11-02)

Configuration is build-time only: `config/default.yaml` plus `config/<site>.yaml`, chosen with
`idf.py -DHH_SITE=<site> build`. To change a broker address, namespace or leak threshold on a board, edit the
site YAML, rebuild and update over OTA. Images before `3762309` stored a runtime overlay in NVS
(`hh_cfg` namespace); current images ignore it, and `status/boot.config_schema` reports the schema in use.

## Bench NTP server

The board's `time.sntp.server` on the bench is the Mac (`config/bench.yaml`). chrony from Homebrew serves it:
`/opt/homebrew/etc/chrony.conf` = `local stratum 10`, `allow 192.168.65.0/24`, `bindaddress 192.168.65.108`,
`driftfile /opt/homebrew/var/lib/chrony/drift`, `pidfile /opt/homebrew/var/run/chrony/chronyd.pid`; start with
`sudo /opt/homebrew/sbin/chronyd -f /opt/homebrew/etc/chrony.conf` (the binary defaults to `/etc/chrony.conf`
and `/var/run/chrony`, neither of which exists on macOS). A board that boots without the server keeps retrying
with lwIP's back-off (≤ 15 min) and needs no reboot once the server appears.
