/* Byte-stream framing for the J5 serial port: delimiter, idle-gap or fixed-length modes into
 * bounded frames. Pure logic; the UART adapter feeds bytes and time. */
#ifndef HH_SERIAL_FRAMER_H
#define HH_SERIAL_FRAMER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "hh/config.h"

#define HH_SERIAL_FRAME_MAX 1024

typedef struct
{
    hh_frame_mode_t mode;
    uint8_t delimiters[HH_SERIAL_MAX_DELIM];
    uint8_t n_delimiters;
    bool strip_delimiter;
    bool drop_empty;
    uint32_t idle_gap_ms;
    uint16_t fixed_length;
    uint16_t max_frame_bytes;
} hh_framer_cfg_t;

typedef struct
{
    hh_framer_cfg_t cfg;
    uint8_t buf[HH_SERIAL_FRAME_MAX];
    uint16_t len;
    bool overlong; /* current frame exceeded max: discard until the next boundary */
    uint64_t last_byte_ms;
    uint32_t frames;
    uint32_t dropped_overlong;
    uint32_t dropped_empty;
} hh_framer_t;

/* Receives a completed frame; `data` is only valid during the call. */
typedef void (*hh_frame_cb_t)(void *ctx, const uint8_t *data, size_t len, uint64_t t_ms);

void hh_framer_init(hh_framer_t *f, const hh_config_t *cfg);
void hh_framer_push(hh_framer_t *f, const uint8_t *bytes, size_t n, uint64_t now_ms,
                    hh_frame_cb_t cb, void *ctx);
/* Call periodically: completes idle-gap frames and drops stale partial frames in delimiter mode. */
void hh_framer_tick(hh_framer_t *f, uint64_t now_ms, hh_frame_cb_t cb, void *ctx);

#endif
