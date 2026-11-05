# ROS 2 transport: Pico-ROS on zenoh-pico (Phase 5)

Status 2026-11-05: Pico-ROS, zenoh-pico and Micro-CDR come from one git submodule, the picoros-espidf-component
(section 1); the transport (`bsp/bsp_zenoh.c`, `app/ros_encode.c`, `app/cdr_cmd.c`) has run on the bench since
2026-10-28 and through the 13.3 h soak of 2026-11-03 (DESIGN.md §6).

## 1. Where the stack comes from

The ROS stack is one git submodule, `third_party/picoros` = github.com/BonROV/picoros-espidf-component (our
fork of github.com/Pico-ROS/picoros-espidf-component). Its repository root is the ESP-IDF component `picoros`;
it nests Pico-ROS (`picoros/`, = Pico-ROS-software) which nests zenoh-pico, Micro-CDR and rosidl. The component
builds all three from the tree and generates zenoh-pico's `config.h` from the feature flags we pass. Nothing
ROS-related is copied into this repository and nothing is edited here; the firmware only sets CMake variables
for the component (type header, zenoh-pico feature flags, log level) in the top-level `CMakeLists.txt`. The
host tests build picoserdes and Micro-CDR from `third_party/picoros/picoros` (`tests/picoros_host.cmake`);
zenoh-pico is never built on the host. Pins: `third_party/VENDOR.md`, exact SHAs from
`git submodule status --recursive`.

Why BonROV branches rather than upstream directly (all content is submitted upstream; the branches only exist
until it merges):

* picoros-espidf-component `integration/esp-idf` = the upstream PR Pico-ROS/picoros-espidf-component#4
  (component built from the submodule, generated zenoh-pico config, `PICOROS_*` variables; it replaced our
  Pico-ROS-software PR #28 at the maintainer's request) plus one commit pointing `picoros` at the branch below.
* Pico-ROS-software `integration/zenoh-fixes` = upstream master 36c9879 (which already contains our merged
  PRs #25, #26, #27 and #29 `executor_task_attributes`, see §3) plus one commit pointing `thirdparty/zenoh-pico`
  at github.com/BonROV/zenoh-pico `bonrov/1.10.2-espidf`.
* zenoh-pico: upstream Pico-ROS pins a `g4sp3r/zenoh-pico` 1.9.0-based tree whose ESP-IDF TCP port ignores the
  socket timeout, so the executor blocks in `recv()` and the router expires the session every lease period
  (Pico-ROS issue #23); it also lacks `Z_RUNTIME_IDLE_READ_TASK_SLEEP`. `bonrov/1.10.2-espidf` = tag 1.10.2 plus
  three fixes, all open upstream: eclipse-zenoh/zenoh-pico #1361 (TCP socket timeouts, bounded connect), #1362
  (bounded reopen retry, no zero-tick sleeps), #1363 (64-bit executor wake-up arithmetic).

Rule: changes to Pico-ROS, the component or zenoh-pico are made on the forks as upstream-quality PR branches;
the `integration/*` branches only re-point submodules. Never rebase or delete a fork branch that a firmware
commit pins.

## 2. zenoh-pico fixes on the fork (upstream PRs #1361, #1362, #1363)

#1361, `src/link/transport/tcp/tcp_esp32.c`, mirrors what `tcp_lwip.c` and the other ports already do:

* `SO_RCVTIMEO = tout` (the `Z_CONFIG_SOCKET_TIMEOUT` the link layer passes in, 100 ms). A short read
  returns `SIZE_MAX`, which `_z_unicast_client_read` treats as "nothing to read": the ordinary non-fatal path.
* `SO_SNDTIMEO = 1000` ms so a dead router cannot wedge a publisher forever.
* `connect()` is non-blocking: `fcntl(O_NONBLOCK)`, `connect`, `select()` bounded by `tout`, `SO_ERROR`
  check, then back to blocking. **Note:** this bounds the TCP handshake by the same 100 ms. Fine on the bench
  and tether LAN (sub-millisecond RTT); raise `Z_CONFIG_SOCKET_TIMEOUT` in `PICOROS_ZENOH_CMAKE_ARGS` if
  the router is ever reached over a slow link.
* `accept()` applies the same two timeouts (unused in client mode, kept for parity with `tcp_lwip.c`).

#1362 bounds the reopen retry loop and removes zero-tick sleeps on ESP-IDF (the executor spun on a closed
socket until the task watchdog fired, DESIGN.md §6 2026-10-28). #1363 fixes 32-bit overflow in the executor's
wake-up arithmetic. Until they land upstream the fork branch carries them; bumping zenoh-pico means rebasing
that branch on the new tag on the fork, not here.

## 3. Pico-ROS is used unmodified; firmware-side policy

The in-tree `// HH:` edits that earlier firmware versions carried are gone. What they did is either handled
in `bsp/bsp_zenoh.c`, already guaranteed by the configuration schema, or not needed by this board:

| Concern | Where it lives now |
|---|---|
| Executor task name/priority/stack (`zenoh_exec`, 6, 6144 B) | `picoros_interface_t.executor_task_attributes` (fork, upstream PR) set from a static `z_task_attr_t` in `bsp_zenoh.c`. Without it zenoh-pico's defaults apply: unnamed, `configMAX_PRIORITIES/2` = 12 (same as `i2c_sampler`), 5120 B. |
| Lease 60000 ms / factor 2 | `_Static_assert` in `bsp_zenoh.c` against the generated `config.h`; values set in `PICOROS_ZENOH_CMAKE_ARGS`. |
| Publisher options | upstream passes `pub->opts` straight to `z_declare_publisher()`; a zeroed struct means priority 0 (zenoh's control priority). `declare_pub()` calls `z_publisher_options_default(&p->opts)` first. |
| Leading `/` in names | `topic()` in `bsp_zenoh.c` strips it before Pico-ROS sees the name (rmw_zenoh keys are `<domain>/<name without slash>/...`). |
| Key expression / token length | upstream truncates silently into `KEYEXPR_SIZE` 400 / `TOPIC_MAX_NAME` 124. `app/config_schema.c` rejects any full topic name over `HH_ROS_NAME_MAX` (120, so ≤ 119 after the slash) and any liveliness token over `HH_KEYEXPR_MAX` (400) at config validation, so no name reaches those limits. |
| Entity ids in liveliness tokens | upstream uses the constant `11` for every publisher/subscriber. rmw_zenoh hashes the whole token into the GID, so only two entities of the same kind on the same topic and type would collide; the board declares one publisher per topic and one subscriber. |
| Subscriber receive buffer | upstream copies each sample into a `z_malloc()` buffer on the executor task and frees it after the callback (ColorRGBA = 20 bytes). `on_ring_cmd()` only decodes and enqueues. |
| Receive-side string decoding (`ucdr_deserialize_rstring` bounds) | not needed: the board decodes ColorRGBA with its own bounded decoder (`app/cdr_cmd.c`); picoserdes `ps_des_*` is used only in host tests on well-formed data. Upstream PR #25 (rosterloh) covers it. |
| NULL `rstring` encoding | `app/ros_encode.c` never passes NULL (`frame_id = ""`). |
| `picoros_interface_is_up()` before the first `z_open` | not called (it dereferences NULL); `s_opened` tracks the session. |
| `picoparams` | not compiled (the component leaves it out). |

Upstream `picoros.c` still uses zenoh-pico's internal `_z_bytes_len()` / `_z_bytes_to_buf()` in the subscriber
path and pokes `callback._val.context`; both exist in 1.10.2 and the fork example runs on it. A zenoh-pico
bump through the fork must re-check this (the public-API rewrite is a pending upstream PR branch).

## 4. Key expressions and liveliness tokens as built

Domain `D` (0), node name `N` (`hotel_e19347`), zenoh session id `Z` (32 lowercase hex), type `T`
(`io_interfaces::msg::dds_::RawAnalogArray`), hash `H` (64 hex), topic name `t` after stripping the leading
`/` (`hotel_e19347/status/j4_analog`), `t%` = `t` with `/` replaced by `%`.

```
data key (pub/sub)   D/t/T_/RIHS01_H
                     0/hotel_e19347/status/j4_analog/io_interfaces::msg::dds_::RawAnalogArray_/RIHS01_89aeaa9a...
service key          D/N/t/T_/RIHS01_H          (D/t/T_/RIHS01_H when node name is NULL)
node token           @ros2_lv/D/Z/0/0/NN/%/%/N
entity token         @ros2_lv/D/Z/0/<n>/<kind>/%/%/N/%t%/T_/RIHS01_H/::,:,:,:,,
                     kind = MP publisher, MS subscriber, SS service (SS mangles "N/t");  n = 1, 2, ... per session
                     example: @ros2_lv/0/<Z>/0/1/MP/%/%/hotel_e19347/%hotel_e19347%status%j4_analog/io_interfaces::msg::dds_::RawAnalogArray_/RIHS01_89aeaa9a.../::,:,:,:,,
```

Enclave and namespace are hard-coded to `%` (= `/`) by Pico-ROS: the node lives in the root namespace and the
vehicle/board prefix is carried in the topic name, exactly as the design table expects
(`/hotel_e19347/status/j4_analog`). The QoS field `::,:,:,:,,` is rmw_zenoh's own encoding of an all-default
profile (reliable, volatile, keep-last 10). Lyrical's optional trailing `/<backends>` segment is not emitted
(only required for `rosidl::Buffer` types; parsing treats it as optional). The attachment is the packed
`{int64 seq, int64 time_ns, uint8 16, uint8 gid[16]}` struct with a per-publisher random GID and a
`CLOCK_MONOTONIC` timestamp.

Humble is **not** supported: it expects `TypeHashNotSupported` where we emit `RIHS01_<hash>`.

## 5. Types and hashes (`third_party/hh_ros_types/include/hh_ros_types.h`)

Generated inside the Lyrical container from per-file staged, msg-only package subsets (no `srv/`, so
`service_msgs`/`geometry_msgs` are never needed), and every hash compared by `tools/docker/check_hashes.py`
with `type_hashes[].hash_string` in `/opt/ros/lyrical/share/<pkg>/msg/<Type>.json` or, for io_interfaces, in
the colcon build of `oet_ws/src/roship_interfaces/io_interfaces` inside the image. Result on 2026-10-28:
**16 types checked, 0 problems.**

| C type | ROS type | RIHS01 hash |
|---|---|---|
| `ros_Time` | builtin_interfaces/Time | `b106235e25a4c5ed35098aa0a61a3ee9c9b18d197f398b0e4206cea9acf9c197` |
| `ros_Header` | std_msgs/Header | `f49fb3ae2cf070f793645ff749683ac6b06203e41c891e17701b1cb597ce6a01` |
| `ros_ColorRGBA` | std_msgs/ColorRGBA | `77a7a5b9ae477306097665106e0413ba74440245b1f3d0c6d6405fe5c7813fe8` |
| `ros_Temperature` | sensor_msgs/Temperature | `72514a14126ab9f8a9abec974c78e5610a367b59db5da355ff1fb982d5bad4b8` |
| `ros_RelativeHumidity` | sensor_msgs/RelativeHumidity | `8687c99b4fb393cb2e545e407b5ea7fd0b5d8960bcd849a0f86c544740138839` |
| `ros_FluidPressure` | sensor_msgs/FluidPressure | `22dfb2b145a0bd5a31a1ac3882a1b32148b51d9b2f3bab250290d66f3595bc32` |
| `ros_KeyValue` | diagnostic_msgs/KeyValue | `d68081eaa540288c5440753baecef0c4e16e81a5f78ad68902ded5100413bb42` |
| `ros_DiagnosticStatus` | diagnostic_msgs/DiagnosticStatus | `b0e3e692ea2d54a8af2f4ef1930e81556a2db55216b771f8a7d2724ed47bf0e4` |
| `ros_DiagnosticArray` | diagnostic_msgs/DiagnosticArray | `5a8a36efb05fb25070fa0fb3810290c0e6cd4862b54a8fb975a1ee8dc55a333e` |
| `ros_RawAnalog` | io_interfaces/RawAnalog | `c6cddc20d712852ef3eb138af19c427c1e3f03987a517c02c68e6d846c159ede` |
| `ros_RawAnalogArray` | io_interfaces/RawAnalogArray | `89aeaa9ab4c2ae4fb9d9e8ff0a72e668d7fe310b98875c7e07c7b4a1a2b40b49` |
| `ros_RawAnalogStamped` | io_interfaces/RawAnalogStamped | `7f36223dac07c4e7bc13202e5de936622f545119b1f73bcb7c3070cfac1f67ac` |
| `ros_RawDigital` | io_interfaces/RawDigital | `9fc87db3e4ee1986b55b4f1613158e329c01f44e28df695fabb5b8189a3a9f3c` |
| `ros_RawDigitalArray` | io_interfaces/RawDigitalArray | `17edc415b7cced3da3fa5ea58912e082ced34cfbb09727d69d0689b097848a3e` |
| `ros_RawDigitalStamped` | io_interfaces/RawDigitalStamped | `e39d8af8206cb62cea99839666373fed0093fa597b6899af18e71dcb49b6fa4d` |
| `ros_RawPacket` | io_interfaces/RawPacket | `214c5a8c569ffa7ff2655759c7dc71f289dbabb05483fcdec18c94a0dd2e3aa9` |

`SRV_LIST` is defined empty in the header (no services on the board). Use `ROSTYPE_NAME(ros_X)` /
`ROSTYPE_HASH(ros_X)` for `rmw_topic_t.type` / `.rihs_hash`. Any change to a `.msg` in oet_ws changes the
hash: rerun `tools/gen_ros_types.sh` (it rebuilds the image, which recompiles io_interfaces) and commit.

### Serialization rules for `app/ros_encode.c` (Phase 6)

* Write the 4-byte encapsulation `00 01 00 00` yourself, `ucdr_init_buffer(&w, buf + 4, cap - 4)`, call
  `ps_ser_<T>(&w, &msg)` directly and check both the return value and `w.error`. `ps_serialize()` discards
  the ucdr error and returns a truncated length on overflow (`tests/test_golden_cdr.c`
  `test_serializer_reports_buffer_overflow`).
* Never pass a NULL `rstring`: it serializes as a 0-length string, not an empty one (CDR strings always carry
  the NUL, so empty = length 1). Use `""`.
* Micro-CDR does not write alignment padding; memset the buffer first so the wire bytes are deterministic.
* Alignment is relative to the byte after the 4-byte header (Micro-CDR and Fast-CDR agree).

## 6. Regenerating and bumping

```sh
git submodule update --init --recursive            # after clone, or after a submodule bump by someone else
tools/gen_ros_types.sh                             # docker: stage msg subsets, run the submodule's type-gen, check hashes, write hh_ros_types.h
tools/gen_ros_types.sh --check
docker compose -f tools/docker/compose.yaml run --rm --no-deps ros python3 tools/docker/golden_cdr.py   # tests/golden/*.bin
```

Changing the zenoh-pico feature set: edit `PICOROS_ZENOH_CMAKE_ARGS` in the top-level `CMakeLists.txt` and
rebuild; the generated header is `build/zenoh_pico_config/include/zenoh-pico/config.h`. Bumping the stack: land the
change upstream (or on the fork's `integration/*` branch while the upstream PR is open), then
`git -C third_party/picoros fetch origin && git -C third_party/picoros checkout <sha>`,
`git submodule update --init --recursive`, `tools/check.sh`, `tools/gen_ros_types.sh` (the header banner
records the Pico-ROS pin), and commit the gitlink with the firmware change. A Pico-ROS or zenoh-pico bump
happens one or two levels down (the component's `picoros` pointer, Pico-ROS's `thirdparty/zenoh-pico`
pointer), never here. Once PR #4 and the zenoh-pico fixes are merged upstream, point the submodule at
upstream Pico-ROS/picoros-espidf-component and retire the two `integration/*` branches.

## 7. Docker harness (Lyrical + rmw_zenoh)

Prerequisites: colima running (`colima start --cpu 4 --memory 6 --disk 40`), Homebrew `docker`,
`docker-compose`, `docker-buildx`. The Homebrew plugins are only found by `docker compose` / BuildKit when
`~/.docker/config.json` contains `"cliPluginsExtraDirs": ["/opt/homebrew/lib/docker/cli-plugins"]`;
otherwise call `docker-compose` directly. `colima start --network-address` did not yield a VM address on this
Mac (needs socket_vmnet/sudo), and a host-IP port binding (`192.168.65.108:7447:7447`) fails because dockerd
runs inside the VM; the compose file therefore publishes `7447:7447` on all host interfaces, which colima
forwards to the Mac's `0.0.0.0`. Verified 2026-10-28: `nc -z 192.168.65.108 7447` succeeds, i.e. the router
is reachable from the bench LAN at **`tcp/192.168.65.108:7447`** (macOS may prompt to allow incoming
connections the first time). socat is not needed.

```sh
C="docker compose -f tools/docker/compose.yaml"
$C build                       # image hh-lyrical:local: ros-base + rmw_zenoh_cpp + io_interfaces (colcon, from the oet_ws
                               # checkout passed as a read-only named build context); type-gen runs from the submodule
$C up -d router                # ros2 run rmw_zenoh_cpp rmw_zenohd, tcp/[::]:7447 -> host 7447
$C logs router                 # "Started Zenoh router with id ..."
$C run --rm ros ros2 node list
$C run --rm ros ros2 topic list -t
$C run --rm ros ros2 topic info -v /hotel_e19347/status/j4_analog      # expect Topic type hash: RIHS01_89aeaa9a...
$C run --rm ros ros2 topic echo /hotel_e19347/status/j2_analog
$C run --rm ros ros2 topic hz /hotel_e19347/status/j4_analog
$C run --rm ros ros2 topic echo /diagnostics
$C run --rm ros ros2 topic pub --once /hotel_e19347/cmd/ring std_msgs/msg/ColorRGBA '{a: 0.2}'
$C down                        # stop the router
```

The `ros` service runs with `RMW_IMPLEMENTATION=rmw_zenoh_cpp` and
`ZENOH_CONFIG_OVERRIDE='mode="client";connect/endpoints=["tcp/router:7447"]'`, i.e. the same client-mode
path the board uses. Round trip verified 2026-10-28: `ros2 topic pub -r 5 /hotel_e19347/cmd/ring
std_msgs/msg/ColorRGBA '{a: 0.2}'` in one `ros` container; `ros2 topic list -t`, `ros2 topic info -v`
(`Topic type hash: RIHS01_77a7a5b9...`, equal to `ros_ColorRGBA`'s table entry) and `ros2 topic echo --once`
(`a: 0.2`) in another.

## 8. Open risks

* **Single-maintainer Pico-ROS.** One main author, sparse commits, open issues #22/#23/#25 and our PRs
  pending. Nothing is edited here any more: fixes go to the fork as upstream PRs and the submodule is bumped.
  The firmware pins a SHA, so the fork branches it pins must never be rebased or deleted.
* **zenoh-pico fixes on the fork.** eclipse-zenoh/zenoh-pico #1361/#1362/#1363 are open; until they land a
  zenoh-pico bump means rebasing `bonrov/1.10.2-espidf` on the fork and re-pointing `integration/zenoh-fixes`. The connect bound equals
  `Z_CONFIG_SOCKET_TIMEOUT` (100 ms).
* **Submodules.** Three levels of nesting (component → Pico-ROS → zenoh-pico, Micro-CDR, rosidl); a checkout without
  `--recurse-submodules` fails at configure time with an explicit message. `tools/gen_ros_types.sh` needs the
  rosidl submodule too.
* **Lease.** 60000 ms / factor 2 is compile-time and asserted in `bsp_zenoh.c`; a router with a shorter lease
  negotiates down (zenoh takes the minimum), a longer one is not a problem. Keep-alive and read run on one
  executor task: any blocking callback delays keep-alives (callbacks must only copy into a queue).
* **Receive-side limits.** `FRAG_MAX_SIZE=2048` drops incoming messages > 2 KB; each received sample is a
  `z_malloc()` of its size on the executor task (ColorRGBA = 20 bytes). Services are compiled but unused.
* **Graph identity.** Every entity token carries entity id `11` (upstream Pico-ROS; distinct topics keep the GIDs distinct), the
  session zid changes on every app-level reconnect (`bsp_zenoh.c` closes the old session first; until 2026-11-02 the
  close was skipped because the open flag was never set, leaking a session per reconnect), and the attachment GID is random: fine for rmw_zenoh's graph cache,
  but `publisher_gid` in `MessageInfo` never equals the graph GID (same as upstream Pico-ROS).
* **Timestamps.** The attachment `time` is `CLOCK_MONOTONIC`; `header.stamp` must come from SNTP-synced
  wall time in `app/time_map` (Phase 7, T3).
* **Harness.** Port 7447 is published on every interface of the Mac. The `--check` mode of
  `tools/gen_ros_types.sh` needs docker; CI without docker can only diff the committed header.
* **Unverified on hardware.** Nothing in Phase 5 ran on the board; session open, liveliness visibility in
  `ros2 node list`, reconnect after router restart and the 1 h soak are Phase 6.
