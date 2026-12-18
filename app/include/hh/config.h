/* Configuration model: the keys in config/default.yaml plus the fixed values set by
 * hh_config_apply_fixed(); loaded once at boot from the embedded YAML (no runtime overlay). */
#ifndef HH_CONFIG_H
#define HH_CONFIG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "hh/err.h"
#include "hh/types.h"

#define HH_CFG_SCHEMA_VERSION 2 /* 1 = the 149-key schema of 2026-10 */
#define HH_CFG_PARSE_MAX                                                                           \
    16384 /* hard limit of the parser; embedded defaults may be larger than an overlay */

#define HH_NAME_MAX         32 /* device/node/channel names, including NUL */
#define HH_TOPIC_MAX        64 /* relative topic names */
#define HH_NS_MAX           64 /* namespace with leading '/' */
#define HH_URI_MAX          96
#define HH_HOST_MAX         64
#define HH_IPV4_MAX         16
#define HH_FRAME_MAX        48
#define HH_PREFIX_MAX       128
#define HH_OTA_MAX_PREFIXES 4
#define HH_OTA_MAX_NAMES    4
#define HH_SERIAL_MAX_DELIM 4

typedef enum
{
    HH_NET_DHCP = 0,
    HH_NET_STATIC
} hh_net_mode_t;
typedef enum
{
    HH_PARITY_NONE = 0,
    HH_PARITY_EVEN,
    HH_PARITY_ODD
} hh_parity_t;
typedef enum
{
    HH_FRAME_DELIMITER = 0,
    HH_FRAME_IDLE_GAP,
    HH_FRAME_FIXED_LENGTH
} hh_frame_mode_t;
typedef enum
{
    HH_SERIAL_PARSER_NONE = 0,
    HH_SERIAL_PARSER_BENDER /* decode Bender BGF frames on the board (hh/bender.h) */
} hh_serial_parser_t;
typedef enum
{
    HH_LED_SOLID = 0,
    HH_LED_BLINK,
    HH_LED_OFF
} hh_led_pattern_t;

typedef struct
{
    bool enabled;
    uint8_t channel_id;
    float pga_fs_v;         /* ADS1115 PGA full scale: 6.144 .. 0.256 */
    uint16_t data_rate_sps; /* 8 .. 860 */
    char mqtt_name[HH_NAME_MAX];
} hh_cfg_analog_ch_t;

typedef struct
{
    bool enabled;
    char ros_topic[HH_TOPIC_MAX];
    uint8_t ros_rate_hz;
    char mqtt_topic[HH_TOPIC_MAX];
    uint8_t mqtt_rate_hz;
    hh_cfg_analog_ch_t ch[HH_MAX_CH_PER_PORT];
} hh_cfg_analog_port_t;

typedef struct
{
    bool enabled;
    uint8_t channel_id;
    char mqtt_name[HH_NAME_MAX];
} hh_cfg_leak_ch_t;

typedef struct
{
    uint8_t schema_version;

    struct
    {
        char name[HH_NAME_MAX];     /* "auto" or a segment */
        char namespace_[HH_NS_MAX]; /* "auto" or "/seg/seg" */
    } device;

    struct
    {
        hh_net_mode_t mode;
        char hostname[HH_NAME_MAX + 1];
        char ip[HH_IPV4_MAX];
        char netmask[HH_IPV4_MAX];
        char gateway[HH_IPV4_MAX];
        char dns[HH_IPV4_MAX];
    } network;

    struct
    {
        bool sntp_enabled;
        char sntp_server[HH_HOST_MAX];
        uint32_t sync_interval_s;
        uint32_t max_age_s;
    } time;

    struct
    {
        bool enabled;
        char uri[HH_URI_MAX];
        char client_id[HH_NAME_MAX * 2];
        char username[33];
        char password[65];
        uint8_t keepalive_s;
        uint16_t network_timeout_ms;
        uint32_t reconnect_ms;
    } mqtt;

    struct
    {
        bool enabled;
        char mode[8]; /* "client" */
        char locator[HH_FRAME_MAX];
        uint8_t domain_id;
        char node_name[HH_NAME_MAX];
        uint32_t reconnect_ms;
    } zenoh;

    struct
    {
        uint32_t speed_hz;
        uint8_t timeout_ms;
        uint16_t scan_period_s;
    } i2c;

    struct
    {
        uint16_t period_ms;
    } sampling;

    hh_cfg_analog_port_t port[HH_NUM_PORTS];

    struct
    {
        bool enabled;
        char ros_topic[HH_TOPIC_MAX];
        uint8_t ros_rate_hz;
        char mqtt_topic[HH_TOPIC_MAX];
        uint8_t mqtt_refresh_s;
        float wet_below_v;
        float dry_above_v;
        uint8_t debounce_samples;
        hh_cfg_leak_ch_t ch[HH_NUM_LEAK_CH];
    } leak;

    struct
    {
        bool enabled;
        uint16_t period_ms;
        char ros_topic_temperature[HH_TOPIC_MAX];
        char ros_topic_humidity[HH_TOPIC_MAX];
        char ros_topic_pressure[HH_TOPIC_MAX];
        uint8_t ros_rate_hz;
        char mqtt_topic[HH_TOPIC_MAX];
        uint8_t mqtt_rate_hz;
        bool heater_enabled;
        uint16_t heater_temp_c;
        uint16_t heater_duration_ms;
    } ambient;

    struct
    {
        bool enabled;
        uint32_t baud;
        uint8_t data_bits;
        hh_parity_t parity;
        uint8_t stop_bits;
        hh_frame_mode_t frame_mode;
        uint8_t delimiters[HH_SERIAL_MAX_DELIM];
        uint8_t n_delimiters;
        bool strip_delimiter;
        bool drop_empty;
        uint16_t idle_gap_ms;
        uint16_t fixed_length;
        uint16_t max_frame_bytes;
        char ros_topic[HH_TOPIC_MAX];
        char mqtt_topic[HH_TOPIC_MAX];
        hh_serial_parser_t parser;
        char bender_ros_topic[HH_TOPIC_MAX]; /* bender/resistance: RawAnalogArray, kOhm (scale 1.0)
                                              */
        char bender_fault_ros_topic[HH_TOPIC_MAX]; /* RawDigitalArray, true = status 0 */
        char bender_mqtt_topic[HH_TOPIC_MAX];      /* <topic>/ch<N>/state */
        uint8_t bender_ros_rate_hz;
    } serial;

    struct
    {
        bool enabled;
        uint8_t count;
        uint8_t max_level;
        uint32_t command_timeout_s;
        bool commands_enabled;
        hh_led_pattern_t def_pattern;
        uint8_t def_r, def_g, def_b, def_w, def_brightness;
        uint16_t def_period_ms;
        char cmd_topic[HH_TOPIC_MAX];
        char state_topic[HH_TOPIC_MAX];
        uint8_t state_refresh_s;
    } ring;

    struct
    {
        bool enabled;
        hh_led_pattern_t def_pattern;
        uint16_t def_period_ms;
        bool def_port;
        bool def_stbd;
        char state_topic[HH_TOPIC_MAX];
        uint8_t state_refresh_s;
    } nav;

    struct
    {
        bool enabled;
        uint8_t jpeg_quality;
        uint8_t ae_target; /* sensor auto-exposure target, 2..235 */
    } camera;

    struct
    {
        bool enabled;
        uint16_t port;
    } web;

    struct
    {
        char allowed_url_prefixes[HH_OTA_MAX_PREFIXES][HH_PREFIX_MAX];
        uint8_t n_allowed_url_prefixes;
        char accept_project_names[HH_OTA_MAX_NAMES][HH_NAME_MAX];
        uint8_t n_accept_project_names;
        uint16_t self_test_timeout_s;
        uint8_t stable_window_s;
    } ota;

    struct
    {
        char mqtt_health_topic[HH_TOPIC_MAX];
        uint8_t health_period_s;
        char diagnostics_ros_topic[HH_TOPIC_MAX];
        uint8_t diagnostics_rate_hz;
    } status;
} hh_config_t;

/* Where a load or validation problem was found. line/col are 1-based, 0 when not applicable. */
typedef struct
{
    int line;
    int col;
    char path[96];
    char msg[128];
} hh_cfg_error_t;

/* Set every value that is not a YAML key. Call on a zeroed structure before loading the defaults.
 */
void hh_config_apply_fixed(hh_config_t *cfg);
/* Parse `text` and apply it onto `cfg` (overlay: only keys present are changed). Sequences replace.
 * Rejects unknown keys, wrong types, out-of-range values, duplicate keys within the document,
 * anchors/aliases/tags, more than one document and nesting deeper than 8.
 * `set_mask` (optional, one bit per schema field, 32 bytes is plenty) is OR'd with the fields this
 * document set. Allocates heap while parsing (libyaml); call at boot or from a request handler
 * only. */
hh_err_t hh_config_load_yaml(hh_config_t *cfg, const char *text, size_t len, uint8_t *set_mask,
                             hh_cfg_error_t *err);

/* Cross-field validation. Range checks already happen at load time. */
hh_err_t hh_config_validate(const hh_config_t *cfg, hh_cfg_error_t *err);

/* True when every schema field is marked in `set_mask`; `first_missing` gets the path of the first
 * unset field otherwise. */
bool hh_config_mask_complete(const uint8_t *set_mask, const char **first_missing);

/* Name helpers shared by validation and transports. */
bool hh_name_is_segment(const char *s);                    /* [a-z][a-z0-9_]* and no "__" */
bool hh_name_is_topic(const char *s, bool allow_absolute); /* seg(/seg)*, optional leading '/' */

#endif
