/* MQTT state payloads for the ring and nav LEDs. */
#ifndef HH_LED_JSON_H
#define HH_LED_JSON_H

#include <stddef.h>
#include <stdint.h>

#include "hh/led_logic.h"

int hh_json_ring_state(const hh_ring_setting_t *s, hh_led_source_t source, uint32_t expires_in_s,
                       uint8_t count, const char *boot_id, uint32_t seq, uint64_t t_ms, char *out,
                       size_t cap);
int hh_json_nav_state(hh_led_pattern_t pattern, uint16_t period_ms, bool port, bool stbd,
                      const char *boot_id, uint32_t seq, uint64_t t_ms, char *out, size_t cap);

#endif
