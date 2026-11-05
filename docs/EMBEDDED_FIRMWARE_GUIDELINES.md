# Embedded firmware guidelines

For underwater vehicle sensors, monitoring, actuators, and control systems. These are engineering requirements and defaults, not a safety certification.

**KISS:** use the simplest clear, deterministic design that meets the requirements. A bare-metal loop is appropriate when sufficient. Avoid speculative features and unnecessary frameworks.

**MUST / MUST NOT** mark requirements. **SHOULD** marks a default that may change for a documented reason. A profile selects applicable capabilities; it does not waive requirements. Record material conflicts or deviations in existing design notes.

## Scope and project facts

Use the project profile for hardware, pinned software versions, transports, outputs, timing limits, and security/update choices. Label facts **confirmed**, **reported**, **proposed**, or **TBD** with their evidence where useful.

- Monitoring requires validity, freshness, and alarm behavior.
- Actuation additionally requires output limits, interlocks, and fault/recovery behavior.
- RTOS, DMA, MQTT, micro-ROS, control laws, and field updates apply only when used.
- Unknown output capability must be investigated before declaring actuator rules inapplicable.
- Missing requirements block only the work that depends on them.

Keep interface definitions, timing, validity, fault responses, and exceptions in one design document for a small project. Split it only when useful.

## Architecture and implementation

Suggested boundaries: `app/` for portable logic, `drivers/` for device access, `bsp/` for board/SDK/transport adapters, and `tests/`. Add separate interfaces or vendor directories only when needed; retain equivalent existing layouts.

- Application logic MUST build on a host without target SDK, RTOS, or transport headers. Use application-owned types; translate SDK errors at the boundary.
- Drivers report failures; application policy determines the response. Immediate hardware interlocks may override normal control.
- Each output MUST have one normal owner and a defined emergency override that prevents later writes from re-enabling it. Transport callbacks MUST NOT bypass validation and output arbitration.
- Prefer suitable maintained drivers after checking their license, version, allocation, blocking, and recovery behavior. A small replacement is acceptable when it better meets the requirements.
- Preserve generated-code boundaries. Pin dependencies and document necessary vendor patches.

## Code and comments

- Follow BARR-C:2018 for project-owned C, with narrow documented deviations. Use the repository formatter. For C++, define the supported subset; exceptions and RTTI SHOULD be disabled in critical paths.
- Use braces, initialized values, clear names, explicit ownership, and bounded storage. Avoid recursion and variable-length arrays in firmware.
- Validate lengths before copies or indexing. Check overflow, narrowing, signedness, shifts, alignment, and division assumptions. Decode wire data explicitly or use a verified serializer.
- Check errors and retain useful distinctions such as timeout, invalid input, bus failure, and stale data.
- Include a `default` in every `switch` and a final `else` in an `if / else if` chain. A documented no-op is valid. Standalone `if` statements need no artificial `else`.
- Make state and transitions explicit using the simplest suitable representation. Invalid states MUST take the defined fault path.
- Runtime safety checks MUST remain enabled in release builds. Assertions alone are insufficient.
- Inline comments SHOULD be one brief sentence explaining non-obvious intent. Put detailed rationale in documentation. Document public API units, ranges, ownership, error behavior, blocking bounds, and ISR/thread restrictions where relevant.

## Sensors, alarms, and outputs

For each channel, document units, frame/sign conventions, calibration, validity criteria, sampling rate, maximum age, invalid behavior, and any alarm threshold, hysteresis, and latch/reset policy. Include the measurement chain and accuracy assumptions where they affect decisions.

- Invalid or stale measurements MUST NOT appear as current valid values. Preserve measurement time separately from receive time; identify clock domains and synchronization status.
- Define responses to sensor loss, implausible/stuck readings, bus failure, and invalid calibration. Never substitute zero for missing data without an explicitly valid domain meaning.
- Important alarms MUST have a defined detection time, delivery/failure indication, and recovery policy. An acknowledged network packet is not proof that an operator acted.
- For outputs, document fault triggers, exact output/brake/enable response, timing, escalation, and recovery. Budget detection, scheduling, output update, and physical response together.
- Outputs MUST remain in their documented safe startup condition through partial initialization, reset, and update; inhibit actuation until required checks pass. Verify real pin states and behavior when control signals disappear.
- Neutral, zero torque, power removal, active hold, and parking are different responses. Do not invent a universal safe output or autonomous recovery movement.
- Disarming faults and resets MUST NOT silently resume old motion commands. Define deliberate re-arm conditions and fresh authority.
- Where the hazard cannot tolerate a hung CPU, independent hardware protection MUST provide the required response.
- Control laws, when present, MUST handle valid `dt`, saturation, windup, feedback loss, and mode transitions. Enforce final physical bounds at the actuator boundary. Emergency response may require different slew or sequencing rules from normal motion.

## Execution, memory, and concurrency

- Critical sampling, validity/alarm logic, control, and output paths MUST NOT allocate or free general-purpose heap after a defined initialization point.
- Background SDK/network services may allocate when their capacities, failure behavior, and effect on critical paths are documented and tested. Keep allocating calls outside critical execution paths.
- Instrument critical paths in test builds to check allocation behavior, including error and reconnect paths.
- Every buffer, queue, pool, and retry sequence MUST have a bound and an exhaustion policy. Check allocation failures. Measure stack margins, available heap, and fragmentation indicators where supported; a heap plateau alone is not proof of robustness.
- Active I/O, critical locks, and recovery MUST have finite time bounds, including nested calls. A timeout MUST leave buffer ownership and driver state defined; handle late DMA completion or callbacks before reuse.
- Use monotonic deadlines with wrap-safe arithmetic. Define periods, permitted jitter, and deadline-miss behavior. Main/task loops may run indefinitely; each work cycle is bounded. Passive noncritical waits may be indefinite if they cannot delay required work.
- ISRs MUST be short, bounded, and use supported ISR-safe operations. No allocation, blocking, ordinary formatted logging, or flash writes.
- `volatile` is not synchronization. Verify atomics, critical sections, lock ordering, multiword access, and coherent snapshots on the actual MCU. ISR atomics must not hide blocking locks.
- Select DMA memory, alignment, cache maintenance, and ISR code/data placement from the exact peripheral and target requirements.
- Task priorities and core affinity are project decisions. Pin tasks only when justified. Bound logging and keep it out of critical timing paths.

## Communication and authority

- Link status, application progress, command freshness, and sensor freshness MUST be treated separately.
- Define expiry/renewal for continuous setpoints, discrete actions, and persistent settings. A generic heartbeat MUST NOT renew motion authority.
- Only validated, authorized, fresh commands may change controlled state. Validate the protocol's lengths, types, integrity, ranges, and semantics. Reject nonfinite numeric commands.
- Reject corrupt, duplicate, expired, or unauthorized commands as specified; rejection MUST NOT refresh command validity. Trigger loss-of-command behavior when qualifying input expires.
- Recent receipt is not proof of source freshness. Account for buffering, sequence wrap, restarts, and clock uncertainty. State the limitation if the legacy protocol cannot establish age.
- Retried discrete operations MUST not unintentionally repeat side effects. Define ownership, handover, and acknowledgement where required.
- Reconnection MUST NOT replay expired motion or silently re-arm.
- Bound queues and time spent in transport calls. Telemetry may be dropped/coalesced; historical events need explicit age and loss policies.

Preserve existing topic names and payloads unless the task includes a migration. Document exact names/IDs, schemas, units, owners, rates, age limits, delivery settings, and invalid behavior. A UI echo is not measured feedback. Keep widget-specific adaptation outside firmware logic.

For ROS 2, use configurable namespaces in reusable code and document global exceptions. Specify compatible QoS and finite history; local freshness checks remain necessary. If micro-ROS is used, verify the pinned client/agent/topside combination, preallocate critical resources, bound executor/transport work, and keep safety supervision independent of connectivity. Neither MQTT nor micro-ROS is a universal default.

For MQTT, use [MQTT_CONTRACTS.md](MQTT_CONTRACTS.md).

## Watchdogs and fault records

- Enable the appropriate watchdogs for the target. Verify timeout, reset/panic action, and debugger behavior.
- Feeding MUST depend on fresh progress or a supervised legitimate idle/fault state from every required component. An unconditional feeder can conceal a stalled controller.
- Correctly handling a sensor failure counts as software progress. Do not create reset loops for ordinary recoverable peripheral faults.
- On fatal faults, request the defined output response first where execution remains possible. Logging MUST NOT delay the required safety response.
- Avoid custom flash/EEPROM writes in crash handlers. A validated SDK core dump is permitted when its timing and failure behavior fit the design. Otherwise use a small validated retained record and persist later.
- Capture firmware identity, reset cause, fault, and available context. Verify retained-memory behavior for relevant resets and power loss; define repeated-reset behavior without assuming retention.

## Build, configuration, updates, and security

- Use pinned tooling and reproducible builds, formatting checks, strict project-code warnings, and configured static analysis. Do not broadly suppress diagnostics to pass a change.
- Edit the repository's actual configuration sources. Evaluate deprecations against the pinned SDK; avoid unrelated driver migrations.
- Persistent configuration MUST be validated, versioned, integrity-checked, and updated safely through power loss. Avoid unnecessary writes for unchanged values.
- Keep flash operations outside active timing paths unless their stalls are included in the verified budget.
- Where field updates exist, document authorized delivery, image validation, interruption recovery, post-update checks, and output behavior. Choose dual slots/rollback or another verified recovery design appropriate to the target.
- Record authentication, TLS, signing, secure boot, encryption, and debug-port decisions in the profile. A closed network is a trust assumption to evaluate, not automatic authorization for every sender.
- Irreversible provisioning requires explicit authorization.

ESP-IDF projects: keep `esp_err_t` and SDK headers in adapters, inspect the actual `sdkconfig`/defaults workflow, and verify MQTT outbox, watchdog, memory, and core-dump options against the pinned components. PlatformIO projects: pin platform/framework dependencies and use a host test target where suitable. Avoid general rules based on whichever release is currently newest.

## Verification and documentation

- Changed safety-relevant behavior MUST have tests tied to its requirements. Use the existing framework and meaningful normal, boundary, and failure cases.
- Exercise stale/invalid data, alarm transitions, command expiry, parser bounds, timer wrap, timeout cleanup, and exhaustion as applicable. Use sanitizers/fuzzing when supported and useful.
- Target acceptance addresses affected risks: boot/reset/brownout outputs, watchdog behavior, sensor failures, reconnect/restart, measured latency/jitter, stacks, and memory under representative load.
- Record board revision, firmware/build identity, configuration, and actual results. A successful host build is not hardware evidence. Use controlled fixtures before live loads.
- Scale test scope to the change. Reserve long soak tests for relevant release or transport/memory changes; documentation edits need consistency review.
- Keep README build/flash/test instructions and affected interface/design notes current. Record sources of safety limits and unresolved assumptions. Use the concise handoff in `AGENTS.md`.

## Reference anchors

Use documentation for the project's pinned versions:

- [BARR-C:2018](https://barrgroup.com/embedded-c-coding-standard)
- [ESP-IDF](https://docs.espressif.com/projects/esp-idf/en/stable/)
- [ROS 2 names](https://design.ros2.org/articles/topic_and_service_names.html) and [QoS](https://design.ros2.org/articles/qos)
