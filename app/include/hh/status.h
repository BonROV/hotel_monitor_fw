/* Boot identity, health and command-result models plus their MQTT JSON encoders. */
#ifndef HH_STATUS_H
#define HH_STATUS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "hh/types.h"

#define HH_BOOT_ID_LEN 16
#define HH_MAX_TASKS   10
#define HH_CMD_ID_MAX  33

typedef struct
{
    char boot_id[HH_BOOT_ID_LEN];
    char fw_version[32];
    char project[32];
    char idf[32];
    char build[32];
    char site[16];
    char partition[17];
    char ota_state[16]; /* pending_verify | valid | undefined | invalid | aborted */
    char self_test[48]; /* pending | pass | fail:<reason> */
    char reset_reason[16];
    char mac[18];
    char ip[16];
    char ns[64];
    char mqtt_root[64];
    uint8_t config_schema;
} hh_boot_info_t;

typedef struct
{
    char name[12];
    uint32_t stack_hwm;       /* bytes never used */
    uint32_t progress_age_ms; /* since the task last reported progress */
} hh_task_stat_t;

typedef struct
{
    char boot_id[HH_BOOT_ID_LEN];
    uint32_t seq;
    uint64_t t_ms;
    uint32_t uptime_s;
    uint32_t internal_free, internal_min, internal_largest, psram_free;
    hh_task_stat_t tasks[HH_MAX_TASKS];
    uint8_t n_tasks;
    struct
    {
        bool connected;
        uint32_t reconnects, pub_fail, cmd_rejects;
    } mqtt;
    struct
    {
        char state[12]; /* idle | downloading | verifying | rebooting | failed | rejected */
        uint8_t progress_pct;
    } ota;
    bool self_test_passed;
    struct
    {
        uint32_t sweeps, overruns, bus_errors, bus_resets, sweep_ms_avg_x10, sweep_ms_max;
    } sampler;
    struct
    {
        bool present;
        uint32_t errors;
    } adc[HH_NUM_PORTS];
    struct
    {
        char found[64]; /* "0x48 0x49 0x77" */
        bool scan_valid;
        uint32_t scan_age_s;
    } i2c;
    struct
    {
        bool present;
        uint32_t errors;
    } ambient;
    struct
    {
        uint32_t frames, overflow_drops, ring_drops, dropped_overlong, dropped_empty;
        uint32_t bender_frames, bender_bad_checksum, bender_unparsed; /* parser == bender */
    } serial;
    struct
    {
        bool ready;
        uint32_t capture_ok, capture_errors;
    } camera;
    struct
    {
        char state[12]; /* disabled | down | up */
        uint32_t reconnects, pub_fail, rx_count, rx_drops;
    } zenoh;
    struct
    {
        bool enabled, synced;
        uint32_t last_sync_age_s; /* UINT32_MAX = never */
        uint64_t utc_ms;          /* valid when synced; lets consumers map t_ms to UTC */
    } sntp;
} hh_health_t;

typedef struct
{
    char boot_id[HH_BOOT_ID_LEN];
    uint32_t seq;
    uint64_t t_ms;
    const char *cmd;    /* "reboot", "ota", ... */
    const char *id;     /* caller's request id, may be empty */
    const char *source; /* mqtt | ros | http */
    bool accepted;
    const char *reason; /* NULL when accepted */
} hh_cmd_result_t;

typedef struct
{
    char boot_id[HH_BOOT_ID_LEN];
    const char *state;
    uint8_t progress_pct;
    const char *url_host; /* may be empty */
    const char *error;    /* NULL when none */
} hh_ota_status_t;

/* Each returns bytes written or -1 when the buffer is too small. */
int hh_json_boot(const hh_boot_info_t *b, char *out, size_t cap);
int hh_json_health(const hh_health_t *h, char *out, size_t cap);
int hh_json_cmd_result(const hh_cmd_result_t *r, char *out, size_t cap);
int hh_json_ota_status(const hh_ota_status_t *s, char *out, size_t cap);

#endif
