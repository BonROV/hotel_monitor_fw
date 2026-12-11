#include <math.h>
#include <stdio.h>
#include <string.h>

#include "hh/json.h"

static void put(hh_jw_t *w, const char *s)
{
    size_t n = strlen(s);
    if (w->overflow || n >= w->cap - w->len)
    {
        w->overflow = true;
        return;
    }
    memcpy(w->buf + w->len, s, n + 1);
    w->len += n;
}

static void key(hh_jw_t *w, const char *k)
{
    if (w->need_comma)
    {
        put(w, ",");
    }
    if (k != NULL)
    {
        hh_jw_str(w, NULL, k); /* writes the quoted key without comma handling */
        put(w, ":");
    }
    w->need_comma = true;
}

void hh_jw_init(hh_jw_t *w, char *buf, size_t cap)
{
    w->buf = buf;
    w->cap = cap;
    w->len = 0;
    w->overflow = cap == 0;
    w->need_comma = false;
    if (cap > 0)
    {
        buf[0] = '\0';
    }
}

int hh_jw_finish(hh_jw_t *w)
{
    return w->overflow ? -1 : (int)w->len;
}

void hh_jw_obj_begin(hh_jw_t *w, const char *k)
{
    key(w, k);
    put(w, "{");
    w->need_comma = false;
}

void hh_jw_obj_end(hh_jw_t *w)
{
    put(w, "}");
    w->need_comma = true;
}

void hh_jw_str(hh_jw_t *w, const char *k, const char *val)
{
    if (k != NULL)
    {
        key(w, k);
    }
    if (val == NULL)
    {
        put(w, "null");
        return;
    }
    put(w, "\"");
    for (; *val != '\0' && !w->overflow; val++)
    {
        unsigned char c = (unsigned char)*val;
        char esc[8];
        if (c == '"' || c == '\\')
        {
            snprintf(esc, sizeof(esc), "\\%c", c);
        }
        else if (c < 0x20)
        {
            snprintf(esc, sizeof(esc), "\\u%04x", c);
        }
        else
        {
            esc[0] = (char)c;
            esc[1] = '\0';
        }
        put(w, esc);
    }
    put(w, "\"");
}

void hh_jw_u32(hh_jw_t *w, const char *k, uint32_t val)
{
    char tmp[16];
    key(w, k);
    snprintf(tmp, sizeof(tmp), "%u", (unsigned)val);
    put(w, tmp);
}

void hh_jw_i32(hh_jw_t *w, const char *k, int32_t val)
{
    char tmp[16];
    key(w, k);
    snprintf(tmp, sizeof(tmp), "%d", (int)val);
    put(w, tmp);
}

void hh_jw_u64(hh_jw_t *w, const char *k, uint64_t val)
{
    char tmp[24];
    key(w, k);
    snprintf(tmp, sizeof(tmp), "%llu", (unsigned long long)val);
    put(w, tmp);
}

void hh_jw_bool(hh_jw_t *w, const char *k, bool val)
{
    key(w, k);
    put(w, val ? "true" : "false");
}

void hh_jw_null(hh_jw_t *w, const char *k)
{
    key(w, k);
    put(w, "null");
}

void hh_jw_f32(hh_jw_t *w, const char *k, float val)
{
    char tmp[24];
    key(w, k);
    if (!isfinite(val))
    {
        put(w, "null");
        return;
    }
    snprintf(tmp, sizeof(tmp), "%.9g", (double)val);
    put(w, tmp);
}

void hh_jw_raw(hh_jw_t *w, const char *k, const char *raw)
{
    key(w, k);
    put(w, raw);
}

bool hh_json_depth_ok(const char *text, size_t len, unsigned max_depth)
{
    unsigned depth = 0;
    bool in_str = false;
    for (size_t i = 0; i < len; i++)
    {
        char c = text[i];
        if (in_str)
        {
            if (c == '\\')
            {
                i++;
            }
            else if (c == '"')
            {
                in_str = false;
            }
        }
        else if (c == '"')
        {
            in_str = true;
        }
        else if (c == '{' || c == '[')
        {
            if (++depth > max_depth)
            {
                return false;
            }
        }
        else if ((c == '}' || c == ']') && depth > 0)
        {
            depth--;
        }
    }
    return true;
}
