// Bounded CDR decoder for the std_msgs/ColorRGBA ring-LED command (the only ROS subscriber on the
// board).
//
// Written to be lifted verbatim into app/cdr_cmd.c: no dependency on Micro-CDR, zenoh-pico or
// ESP-IDF, no heap, no reads past `len`. Accepts only little-endian plain CDR (encapsulation 00 01
// xx xx) as produced by rmw_zenoh / Fast-CDR on x86-64 and arm64 topside hosts.
#ifndef HH_CDR_CMD_H
#define HH_CDR_CMD_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

    typedef enum
    {
        HH_CDR_OK = 0,
        HH_CDR_ERR_SHORT,         // fewer bytes than the fixed message size
        HH_CDR_ERR_ENCAPSULATION, // not little-endian plain CDR (e.g. big-endian 00 00, PL_CDR 00
                                  // 03)
        HH_CDR_ERR_NONFINITE,     // NaN or infinity in a float field
        HH_CDR_ERR_RANGE,         // a channel outside 0.0 .. 1.0
    } hh_cdr_status_t;

// std_msgs/ColorRGBA: 4-byte encapsulation header + 4 x float32, 20 bytes.
#define HH_CDR_COLOR_RGBA_SIZE 20u

    typedef struct
    {
        float r;
        float g;
        float b;
        float a;
    } hh_color_rgba_t;

    // Decodes a serialized std_msgs/ColorRGBA. `len` may exceed HH_CDR_COLOR_RGBA_SIZE (trailing
    // bytes are ignored). On any error `out` is left untouched and the status says why.
    hh_cdr_status_t hh_cdr_decode_color_rgba(const uint8_t *buf, size_t len, hh_color_rgba_t *out);

    const char *hh_cdr_status_str(hh_cdr_status_t st);

#ifdef __cplusplus
}
#endif

#endif
