/* Bounded JSON writer: fixed-shape objects without heap. Overflow is sticky and reported at the
 * end. */
#ifndef HH_JSON_H
#define HH_JSON_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct
{
    char *buf;
    size_t cap;
    size_t len;
    bool overflow;
    bool need_comma; /* a value was written at the current nesting level */
} hh_jw_t;

void hh_jw_init(hh_jw_t *w, char *buf, size_t cap);
/* Returns the length (NUL-terminated) or -1 on overflow. */
int hh_jw_finish(hh_jw_t *w);

void hh_jw_obj_begin(hh_jw_t *w, const char *key); /* key NULL for the root or array items */
void hh_jw_obj_end(hh_jw_t *w);
void hh_jw_str(hh_jw_t *w, const char *key,
               const char *val); /* NULL -> null, escapes " \ and control chars */
void hh_jw_u32(hh_jw_t *w, const char *key, uint32_t val);
void hh_jw_i32(hh_jw_t *w, const char *key, int32_t val);
void hh_jw_u64(hh_jw_t *w, const char *key, uint64_t val);
void hh_jw_bool(hh_jw_t *w, const char *key, bool val);
void hh_jw_null(hh_jw_t *w, const char *key);
void hh_jw_f32(hh_jw_t *w, const char *key, float val);       /* %.9g; non-finite -> null */
void hh_jw_raw(hh_jw_t *w, const char *key, const char *raw); /* pre-encoded JSON text */

/* True if objects/arrays in `text` nest at most `max_depth` deep (strings skipped). Checked before
 * cJSON, whose recursion would otherwise be bounded only by the payload length. */
bool hh_json_depth_ok(const char *text, size_t len, unsigned max_depth);

#endif
