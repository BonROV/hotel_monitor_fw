/* Bender insulation-monitor frames on J5: parser and per-channel state. Pure logic; the serial
 * receiver feeds completed frames (delimiters already stripped) and the transports read the state.
 *
 *   BGF <id 0-3> <status 0|1> <period_us> <high_us> <duty_permille> <resistance_kohm> *<XX>
 *
 * XX = 8-bit sum of every byte from 'B' up to and including the space before '*', as two hex
 * digits. status 1 = the device reports the channel healthy, 0 = fault (the topside bridge rule
 * for the legacy topic was `status ok_if 1`). Verified against the A2D test board's Bender
 * emulation; the raw frame is still published on j5_serial for anything this parser rejects. */
#ifndef HH_BENDER_H
#define HH_BENDER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define HH_BENDER_CH       4
#define HH_BENDER_STALE_MS 5000 /* a channel without a frame for this long is reported stale */

typedef struct
{
    uint8_t id; /* 0..3 */
    bool ok;    /* status field: true = 1 */
    uint32_t period_us;
    uint32_t high_us;
    uint16_t duty_permille; /* 0..1000 */
    uint32_t resistance_kohm;
} hh_bender_frame_t;

typedef struct
{
    hh_bender_frame_t last;
    uint32_t seq;  /* accepted frames for this id since boot; 0 = never */
    uint64_t t_ms; /* receive time of `last` */
} hh_bender_ch_t;

typedef struct
{
    hh_bender_ch_t ch[HH_BENDER_CH];
    uint32_t seq;          /* accepted frames, all ids */
    uint32_t bad_checksum; /* BGF frames whose checksum did not match */
    uint32_t unparsed;     /* frames that are not well-formed BGF frames */
} hh_bender_state_t;

typedef enum
{
    HH_BENDER_OK = 0,
    HH_BENDER_NOT_BGF,      /* does not start with "BGF " */
    HH_BENDER_MALFORMED,    /* wrong field count, non-numeric or out-of-range field, bad tail */
    HH_BENDER_BAD_CHECKSUM, /* well-formed but the checksum does not match */
} hh_bender_result_t;

/* Parse one frame (no delimiters). `out` is written only on HH_BENDER_OK. */
hh_bender_result_t hh_bender_parse(const uint8_t *frame, size_t len, hh_bender_frame_t *out);

/* Fold a parse result into the state (counters, per-id latest frame). */
void hh_bender_apply(hh_bender_state_t *st, hh_bender_result_t r, const hh_bender_frame_t *f,
                     uint64_t t_ms);

/* hh_bender_parse + hh_bender_apply. */
hh_bender_result_t hh_bender_update(hh_bender_state_t *st, const uint8_t *frame, size_t len,
                                    uint64_t t_ms);

/* True when the channel has received a frame and it is younger than HH_BENDER_STALE_MS. */
bool hh_bender_ch_valid(const hh_bender_ch_t *c, uint64_t now_ms);

#endif
