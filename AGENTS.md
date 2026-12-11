# Coding-agent instructions

Entry point for firmware work in this repository. Follow KISS: make the smallest clear change that meets the task,
timing and safety requirements. Keep inline comments brief.

## Orient

1. Read [README.md](README.md) (layout, build, update, configuration) and [docs/DESIGN.md](docs/DESIGN.md), the
   single design document: hardware, configuration, interfaces, timing, validity, fault responses and test
   evidence. DESIGN.md is this project's profile; there is no separate PROJECT_PROFILE.md. Facts there are
   labelled **confirmed**, **reported**, **proposed** or **TBD**. Keep that convention.
2. Read the applicable parts of [docs/EMBEDDED_FIRMWARE_GUIDELINES.md](docs/EMBEDDED_FIRMWARE_GUIDELINES.md).
   Read [docs/MQTT_CONTRACTS.md](docs/MQTT_CONTRACTS.md) only when changing MQTT behaviour, and
   [docs/ROS_TRANSPORT.md](docs/ROS_TRANSPORT.md) when touching the Pico-ROS / zenoh-pico stack.
3. This board is a **monitor**. It publishes raw, uncalibrated port data; calibration and alarm decisions are
   topside. The only outputs are the SK6812 ring and two nav-LED sinks (no command path). The guideline sections
   on actuation, interlocks, arming and control laws are not applicable and are not a to-do list. Do not add an
   actuation or arming path.

## Implement

- Follow https://bonrov.github.io/development-conventions/ for using git, branches, commits, PRs and reviews. Never commit directly to `main`.
- Keep `app/` free of SDK, RTOS and transport headers; it builds and is tested on the host. Adapters in `bsp/`
  translate `esp_err_t` and SDK types at the boundary.
- Preserve topic names, payloads, units, rates, validity flags and fault responses unless the task changes them.
  Call out any such change and update DESIGN.md and, where it affects the topside, `docs/TOPSIDE_CHANGES.md`.
- Do not patch `third_party/libyaml/upstream` or anything inside the `third_party/picoros` submodule. Changes to
  the ROS stack go to the BonROV forks as upstream-quality PRs, then the submodule pin moves (`third_party/VENDOR.md`,
  `docs/ROS_TRANSPORT.md` §6).
- Configuration is build-time YAML under `config/`; edit those sources, not generated outputs. `sdkconfig.defaults`
  is the IDF configuration source.
- Do not invent pins, registers, package versions or thresholds. Record unknowns as **TBD**; ask only when the
  missing decision blocks the affected work.
- The test board's outputs are not driven without explicit approval. No live-load or irreversible provisioning
  (bootloader, partition table) without authorization.

## Verify and hand off

Run `tools/check.sh` (clang-format, host unit tests, firmware build, partition-table check) for code changes.
Documentation-only changes need a consistency check, not firmware tests.

Report briefly:

1. What changed and why.
2. Safety, timing, memory or compatibility implications, if any.
3. Commands actually run and their results.
4. Unverified behaviour, hardware checks still needed and blocking decisions.

Do not claim unrun checks passed. A successful host build is not hardware evidence; hardware acceptance remains
outstanding until performed on the board.
