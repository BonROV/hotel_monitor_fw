#include <string.h>

#include "hh/serial_framer.h"

void hh_framer_init(hh_framer_t *f, const hh_config_t *cfg)
{
    memset(f, 0, sizeof(*f));
    f->cfg.mode = cfg->serial.frame_mode;
    f->cfg.n_delimiters = cfg->serial.n_delimiters;
    memcpy(f->cfg.delimiters, cfg->serial.delimiters, sizeof(f->cfg.delimiters));
    f->cfg.strip_delimiter = cfg->serial.strip_delimiter;
    f->cfg.drop_empty = cfg->serial.drop_empty;
    f->cfg.idle_gap_ms = cfg->serial.idle_gap_ms;
    f->cfg.fixed_length = cfg->serial.fixed_length;
    f->cfg.max_frame_bytes = cfg->serial.max_frame_bytes;
    if (f->cfg.max_frame_bytes > HH_SERIAL_FRAME_MAX)
    {
        f->cfg.max_frame_bytes = HH_SERIAL_FRAME_MAX;
    }
}

static void emit(hh_framer_t *f, uint64_t t_ms, hh_frame_cb_t cb, void *ctx)
{
    if (f->overlong)
    {
        f->dropped_overlong++;
    }
    else if (f->len == 0 && f->cfg.drop_empty)
    {
        f->dropped_empty++;
    }
    else
    {
        f->frames++;
        if (cb != NULL)
        {
            cb(ctx, f->buf, f->len, t_ms);
        }
    }
    f->len = 0;
    f->overlong = false;
}

static bool is_delim(const hh_framer_t *f, uint8_t b)
{
    for (uint8_t i = 0; i < f->cfg.n_delimiters; i++)
    {
        if (f->cfg.delimiters[i] == b)
        {
            return true;
        }
    }
    return false;
}

static void append(hh_framer_t *f, uint8_t b)
{
    if (f->len >= f->cfg.max_frame_bytes)
    {
        f->overlong = true; /* keep consuming until the frame boundary, then drop it */
        return;
    }
    f->buf[f->len++] = b;
}

void hh_framer_push(hh_framer_t *f, const uint8_t *bytes, size_t n, uint64_t now_ms,
                    hh_frame_cb_t cb, void *ctx)
{
    for (size_t i = 0; i < n; i++)
    {
        uint8_t b = bytes[i];
        switch (f->cfg.mode)
        {
            case HH_FRAME_DELIMITER:
                if (is_delim(f, b))
                {
                    if (!f->cfg.strip_delimiter)
                    {
                        append(f, b);
                    }
                    emit(f, now_ms, cb, ctx);
                }
                else
                {
                    append(f, b);
                }
                break;

            case HH_FRAME_FIXED_LENGTH:
                append(f, b);
                if (f->len >= f->cfg.fixed_length)
                {
                    emit(f, now_ms, cb, ctx);
                }
                break;

            case HH_FRAME_IDLE_GAP:
            default:
                append(f, b);
                break;
        }
    }
    if (n > 0)
    {
        f->last_byte_ms = now_ms;
    }
}

void hh_framer_tick(hh_framer_t *f, uint64_t now_ms, hh_frame_cb_t cb, void *ctx)
{
    if ((f->len == 0 && !f->overlong) || now_ms - f->last_byte_ms < f->cfg.idle_gap_ms)
    {
        return;
    }
    if (f->cfg.mode == HH_FRAME_IDLE_GAP)
    {
        emit(f, f->last_byte_ms, cb, ctx);
    }
    else
    {
        /* a partial delimiter/fixed frame that went quiet is incomplete: drop it */
        f->dropped_overlong += f->overlong ? 1u : 0u;
        f->dropped_empty += f->overlong ? 0u : 1u;
        f->len = 0;
        f->overlong = false;
    }
}
