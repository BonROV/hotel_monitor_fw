/* MQTT telemetry payloads: flat JSON objects, no arrays; invalid values are null, never zero. */
#ifndef HH_TELEMETRY_JSON_H
#define HH_TELEMETRY_JSON_H

#include <stddef.h>

#include "hh/bender.h"
#include "hh/snapshot.h"
#include "hh/types.h"

int hh_json_analog(const hh_analog_sample_t *s, hh_ch_status_t status, hh_port_t port,
                   uint8_t channel_id, const char *boot_id, char *out, size_t cap);

int hh_json_leak(const hh_leak_sample_t *l, const hh_analog_sample_t *src,
                 hh_ch_status_t src_status, uint8_t channel_id, float wet_below_v,
                 float dry_above_v, const char *boot_id, char *out, size_t cap);

int hh_json_leak_event(const hh_leak_sample_t *l, uint8_t channel_id, hh_leak_state_t from,
                       const char *boot_id, char *out, size_t cap);

int hh_json_ambient(const hh_ambient_sample_t *a, const char *boot_id, char *out, size_t cap);

/* One Bender channel: status/fault, resistance and timing; nulls when `valid` is false (stale or
 * never received). */
int hh_json_bender(const hh_bender_ch_t *c, uint8_t channel_id, bool valid, const char *boot_id,
                   char *out, size_t cap);

#endif
