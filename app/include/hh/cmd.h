/* Command parsing and validation. Transport adapters hand in the raw payload; only validated
 * commands reach a queue. Rejection reasons are stable strings used in event/cmd_result. */
#ifndef HH_CMD_H
#define HH_CMD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "hh/status.h"

#define HH_CMD_PAYLOAD_MAX     256
#define HH_CMD_OTA_PAYLOAD_MAX 384
#define HH_CMD_URL_MAX         256
#define HH_CMD_REASON_MAX      24

typedef enum
{
    HH_CMD_NONE = 0,
    HH_CMD_REBOOT,
    HH_CMD_OTA_URL,
    HH_CMD_OTA_BOOT_PREVIOUS,
    HH_CMD_RING,
} hh_cmd_type_t;

typedef enum
{
    HH_CMD_SRC_MQTT = 0,
    HH_CMD_SRC_ROS,
    HH_CMD_SRC_HTTP,
} hh_cmd_source_t;

typedef struct
{
    hh_cmd_type_t type;
    hh_cmd_source_t source;
    char id[HH_CMD_ID_MAX]; /* optional caller id, echoed in the result */
    char url[HH_CMD_URL_MAX];
    char sha256[65]; /* lowercase hex, empty when absent */
    struct
    {
        uint8_t pattern; /* hh_led_pattern_t, or 3 = default */
        uint8_t r, g, b, w, brightness;
        uint16_t period_ms;
        uint32_t timeout_s; /* 0 = configured default */
    } ring;
} hh_cmd_t;

/* Parse `payload` for the command named by `leaf` ("reboot", "ota", "ring").
 * Returns true when accepted and fills `out`; otherwise writes a reason such as
 * "oversize", "parse", "unknown_cmd", "unknown_key", "range", "nonfinite", "missing". */
bool hh_cmd_parse(const char *leaf, const char *payload, size_t len, hh_cmd_source_t source,
                  hh_cmd_t *out, char reason[HH_CMD_REASON_MAX]);

const char *hh_cmd_type_name(hh_cmd_type_t t);
const char *hh_cmd_source_name(hh_cmd_source_t s);

#endif
