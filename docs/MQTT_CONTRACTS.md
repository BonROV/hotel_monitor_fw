# MQTT contracts

Apply when a task changes MQTT behavior. This is a default design for new interfaces, not evidence of the deployed broker schema. Preserve existing names and payloads unless the task includes a reviewed migration. Resolve exact contracts in the project's interface table.

Use the repository's naming conventions when available. A missing naming file does not block independent code or tests. The interface table resolves any naming ambiguity; do not change ROS domains merely to match MQTT.

## Topics and payloads

`{base}` is the unique, configured prefix for a device or component. `herc/hotel` is a candidate example only; multiple boards/components need distinct prefixes.

| Class | Default suffix | QoS | Retain | Publish |
|---|---|---|---|---|
| Measurement | `sensor/{signal}/state` | 0 | No | At its documented rate |
| Alarm state | `sensor/{signal}/state` | 1 | Yes when late subscribers need it | On change, reconnect, and bounded refresh |
| Event history | `event/{name}` | 1 | No | On occurrence; bounded delayed delivery allowed |
| Connection status | `status/online` | 1 | Yes | `online` on connect; `offline` on disconnect/will |
| Boot identity | `status/boot` | 1 | Yes | On every connect, describing the current boot |
| Application health | `status/health` | Project choice | No | Bounded periodic interval |
| Applied setting | `config/{setting}` | 1 | Yes | On accepted change and reconnect |
| Command request | `cmd/{name}` | 1 | **No** | On request |

Specify schema, limits, units/frame, producer, consumers, rate/age, QoS, retention, and invalid behavior in one interface table. Existing scalar formats may remain; fixed decimal formatting is required only where the consumer contract requires it. Types come from the schema, not guesses about textual formatting.

### New measurement/alarm interfaces

Where consumers support it, prefer one bounded JSON snapshot carrying value, validity, and sample identity together:

```json
{"boot_id":"b17c","seq":42,"t_ms":12034,"valid":true,"value":23.4}
```

- The example is illustrative; identifier lengths, message size, and numeric ranges are project decisions.
- `boot_id` identifies the device's current boot. Use a target-supported method that avoids identity reuse across relevant restarts.
- `seq` identifies the sample within that channel/boot; specify its range, wrap handling, and bounded duplicate window.
- `t_ms` is the sample time on the device's monotonic clock. It is not UTC and cannot be subtracted directly from a topside clock.
- Invalid samples use `valid:false` and `value:null`. Do not encode missing measurements as zero.
- Include UTC and synchronization/uncertainty information only when synchronized source time is required and available.
- Define how a consumer establishes sample age, using verified clock mapping/synchronization or bounded delivery with live-sample tracking. Receiving a retained message does not make its measurement current.
- Retained alarm snapshots are last-known information until freshness is established. Refreshing a cached message MUST NOT advance its original measurement time.
- Document alarm latching across resets; unknown history MUST NOT be presented as a confirmed clear state.

For existing scalar state plus separate `valid` topics, initialize consumers as unknown, republish validity on reconnect, and require both validity and fresh live data. A retained `true` alone is insufficient. Separate scalar topics cannot prove sample/validity association; document that limitation and use a correlated snapshot when decisions require it. Do not silently change an existing topic's type.

### Events, health, and settings

- Events carry device/boot identity, sequence, occurrence time, and bounded event fields. Deduplicate using device, boot, stream, and sequence with the documented wrap/window rules. Delayed events remain historical.
- Boot reports carry firmware/build identity, reset reason, configuration version, and self-check result. Republishing on reconnect does not imply another reboot.
- Health describes application progress and relevant faults, plus memory/drop counters where useful. Its cadence must support the required detection time.
- Setting readback means applied state. Define whether success also requires durable storage and how storage failures are reported. Avoid rewriting unchanged values.

## Commands and sender authority

- Requests MUST be non-retained. Reject retained command deliveries and remove obsolete retained requests during an authorized migration. Clean sessions do not erase retained broker data.
- Specify the actual authority mechanism: broker authentication/ACLs, application authentication, or an explicit trusted-network assumption. Topic names, client IDs, and a bare value do not authenticate a sender.
- Define allowed requests, types, bounds, lengths, and required fields. Reject malformed, oversize, nonfinite, unauthorized, or expired requests without renewing authority.
- Make setting updates idempotent. For side-effecting actions, use request identity and bounded duplicate handling. Define expiry per command class.
- Publish a correlated result when callers need to distinguish accepted, rejected, or persistence-failed requests; use an existing result interface where available.
- After reconnect, controllers reconcile readback before retrying. No automatic replay of old motion or uncertain side effects.

## Delivery, memory, and reconnects

- Record the MQTT protocol version and session policy. Prefer clean sessions for simple devices; configure the equivalent clean-start/session-expiry behavior explicitly for MQTT 5.
- Client IDs MUST be stable and unique, using a full hardware identity or assigned asset ID. Topic prefixes also need uniqueness; a unique client ID alone does not prevent topic collisions.
- Critical sampling/control MUST NOT call potentially blocking MQTT APIs. Hand off through bounded snapshots or buffers to background transport work; coalesce latest telemetry where appropriate.
- ESP-MQTT's direct publish can block in the caller even at QoS 0. Queuing APIs also need verified allocation/locking behavior. Choose the API and task boundary against the pinned component, not its name.
- Bound application buffers and the client's outbox, including expiry and overflow behavior. Drop stale telemetry; bound event history and count loss. Rebuild current retained state from application state on reconnect.
- On every connect, restore required subscriptions and republish boot identity, validity where separate, applied settings, and current alarm snapshots. Pending older retained-state messages must be discarded, replaced, or prevented from superseding newer state by the chosen client/consumer design.
- Clean sessions do not by themselves clear a client's pending outbox. Verify retransmission behavior and handle expected QoS 1 duplicates.
- Bound each connection attempt and retry delay without blocking sampling. Do not promise reconnection while the broker/network remains unavailable.
- Do not add QoS 2 without a concrete requirement; it does not replace application-level acknowledgement of an action.
- Clear retired retained topics only as an explicit decommissioning/migration action.

## Availability and freshness

Configure a retained `offline` will before connection and publish retained `online` after connection. These represent broker connection state.

Consumers MUST also track their own broker connection, application progress, and channel freshness. On disconnect or startup, old retained values are last-known/unknown, not proof of current health.

Choose keepalive, any will delay, health period, and stale limits from the required response time. Broker-side timeout is not an end-to-end guarantee that an offline notification reaches a consumer.

For planned shutdown, attempt an `offline` publish and acknowledgement within a finite budget before disconnecting. Do not delay a necessary reset indefinitely for messaging.

## Verification

Use host tests for encoding/validation, bounds, invalid/stale handling, alarm transitions, sequence/restart logic, duplicate requests, and overflow policy.

Use the actual client and broker for integration/target checks:

- Unplug, stall, reconnect, restart the broker, and restart the device. Consumers must distinguish connection, application health, and sample validity.
- Restore retained snapshots after broker state loss. Check ordering against older pending messages and correct boot identity.
- Verify telemetry is not replayed as fresh. Permitted historical events may be delayed or duplicated and must retain identity/age.
- Inject retained, duplicate, malformed, and unauthorized commands; verify the defined rejection or idempotent behavior.
- Measure sampling jitter and memory while transport stalls. Exercise allocation failure and outbox saturation where supported.
- Select soak duration and fault cycles for the release risk. A 24-hour test is a possible acceptance test, not a requirement for every edit.

Document MQTT-to-ROS mapping only when a bridge/consumer is implemented. Conversion belongs in the adapter; neither firmware names nor ROS domains need to be identical.

References: [OASIS MQTT 3.1.1](https://docs.oasis-open.org/mqtt/mqtt/v3.1.1/os/mqtt-v3.1.1-os.html), [MQTT 5.0](https://docs.oasis-open.org/mqtt/mqtt/v5.0/os/mqtt-v5.0-os.html), [ESP-MQTT](https://docs.espressif.com/projects/esp-mqtt/en/latest/esp32/). Check the project's pinned versions.
