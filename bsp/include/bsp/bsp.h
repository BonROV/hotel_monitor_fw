/* Board support: every ESP-IDF, FreeRTOS and transport dependency lives behind this header. */
#ifndef BSP_H
#define BSP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "hh/bender.h"
#include "hh/cmd.h"
#include "hh/config.h"
#include "hh/err.h"
#include "hh/names.h"
#include "hh/led_logic.h"
#include "hh/snapshot.h"
#include "hh/status.h"
#include "hh/i2c_bus.h"

/* ---- outputs: documented safe state as early as possible in boot ---- */
void bsp_gpio_safe_init(void);

/* ---- time ---- */
uint64_t bsp_time_ms(void);                      /* monotonic since boot */
void bsp_time_sntp_start(void);                  /* once an IP exists; idempotent */
bool bsp_time_utc(int32_t *sec, uint32_t *nsec); /* false (and 0/0) until the first sync */
void bsp_time_fill_health(hh_health_t *h);

/* ---- NVS ---- */
hh_err_t bsp_nvs_init(void);
hh_err_t bsp_nvs_get_blob(const char *ns, const char *key, void *buf, size_t cap, size_t *len);
hh_err_t bsp_nvs_set_blob(const char *ns, const char *key, const void *buf, size_t len);
hh_err_t bsp_nvs_erase_key(const char *ns, const char *key);
hh_err_t bsp_nvs_get_u32(const char *ns, const char *key, uint32_t *val);
hh_err_t bsp_nvs_set_u32(const char *ns, const char *key, uint32_t val);
hh_err_t bsp_nvs_get_u8(const char *ns, const char *key, uint8_t *val);
hh_err_t bsp_nvs_set_u8(const char *ns, const char *key, uint8_t val);

/* ---- system identity ---- */
void bsp_sysinfo_init(void); /* boot counter + boot_id */
/* Crash-loop guard for a bootloader without rollback: counts boots since the last self-test pass
 * and boots the other slot after max_tries consecutive unverified boots. First call in app_main. */
void bsp_boot_guard(uint8_t max_tries);
void bsp_boot_guard_clear(void); /* self-test passed */
const char *bsp_boot_id(void);
void bsp_sysinfo_fill_boot(hh_boot_info_t *b); /* firmware, partition, reset reason, mac */
void bsp_sysinfo_fill_heap(hh_health_t *h);
/* True once this image has passed a self-test (otadata state VALID). "new" and "pending_verify" are
 * both unverified; this bootloader never sets pending_verify. */
bool bsp_ota_image_verified(void);
const char *bsp_ota_running_state_str(void);

/* ---- analog channel labels: web-page annotations in NVS namespace "labels", nothing else reads
 * them ---- */
#define BSP_LABEL_MAX 32
void bsp_labels_start(void);                /* load from NVS; blank when absent */
int bsp_labels_json(char *out, size_t cap); /* {"analog":{"<port>":{"<ch>":"..."}}} */
bool bsp_labels_apply_json(const char *body, size_t len, char *reason, size_t reason_cap);

/* ---- configuration (defaults -> site -> NVS overlay) ---- */
typedef struct
{
    hh_config_t cfg;
    hh_names_t names;
    bool loaded;
} bsp_config_t;

const bsp_config_t *bsp_config(void);
void bsp_config_boot_load(const char *defaults, size_t defaults_len, const char *site,
                          size_t site_len);
/* The embedded default and site overlay texts. */

/* ---- I2C (one bus, one owner task: the sampler) ---- */
hh_err_t bsp_i2c_init(uint32_t speed_hz, uint8_t timeout_ms);
const hh_i2c_bus_t *bsp_i2c_bus(void);
bool bsp_i2c_probe(uint8_t addr); /* quiet address probe */
hh_err_t bsp_i2c_reset(void);

/* ---- sampler and snapshot store ---- */
void sampler_start(void);
void bsp_snapshot_read(hh_snapshot_t *out); /* copies under a mutex */
uint32_t bsp_snapshot_generation(void);

/* ---- MQTT telemetry publisher ---- */
void mqtt_pub_start(void);

/* ---- J5 serial receiver: frames land in a ring with one read cursor per consumer ---- */
#define BSP_SERIAL_CONSUMER_MQTT 0
#define BSP_SERIAL_CONSUMER_ROS  1
void serial_rx_start(void);
/* Pop the next frame for a consumer. Returns false when none. */
bool serial_frame_pop(int consumer, uint8_t *buf, size_t cap, size_t *len, uint64_t *t_ms);
void serial_fill_health(hh_health_t *h);
/* Latest decoded Bender state (zeros when serial_j5.parser is not bender); copies under a mutex. */
void bsp_bender_read(hh_bender_state_t *out);

/* ---- LED controller: sole owner of the ring data line and nav GPIOs ---- */
void led_ctrl_start(void);
bool led_ctrl_submit(const hh_cmd_t *cmd); /* validated ring command */
void led_ctrl_off_now(void);               /* before a planned restart */
/* Store the ring's default brightness in NVS and apply it; false when disabled or NVS failed. */
bool led_ctrl_set_default_brightness(uint8_t brightness);
uint32_t led_ctrl_change_count(void);
typedef struct
{
    hh_ring_setting_t ring;
    hh_led_source_t source;
    uint32_t expires_in_s; /* 0 = default active */
    uint8_t def_brightness;
    bool nav_port, nav_stbd;
    hh_led_pattern_t nav_pattern;
    uint16_t nav_period_ms;
} bsp_led_state_t;
void led_ctrl_state(bsp_led_state_t *out);

/* ---- ROS 2 over zenoh (Pico-ROS client) ---- */
void zenoh_pub_start(void);
bool bsp_zenoh_up(void);
void bsp_zenoh_fill_health(hh_health_t *h);
/* Current health model (used by the diagnostics publisher). */
void supervisor_fill_health(hh_health_t *h);

/* ---- camera (esp_video + hardware JPEG), HTTP only ---- */
void bsp_camera_pre_net_init(void); /* before networking, as the legacy image did */
void bsp_camera_start(void);        /* after the HTTP server exists */
void bsp_camera_fill_health(hh_health_t *h);
void bsp_camera_suspend(void); /* stop the stream while an update writes flash */
void bsp_camera_resume(void);  /* after a failed update */

/* ---- Ethernet ---- */
void bsp_eth_start(void);
bool bsp_eth_link_up(void);
bool bsp_eth_ip_ok(void);
const char *bsp_eth_ip_str(void);
void bsp_eth_mac(uint8_t mac[6]);

/* ---- MQTT ---- */
void bsp_mqtt_start(void);
bool bsp_mqtt_started(void);
bool bsp_mqtt_connected(void);
bool bsp_mqtt_boot_acked(void);
hh_err_t bsp_mqtt_publish(const char *rel_topic, const char *payload, size_t len, int qos,
                          bool retain); /* non-blocking enqueue; HH_ERR_STATE when disconnected */
void bsp_mqtt_fill_health(hh_health_t *h);
/* Retained "offline" with a bounded wait for the PUBACK, then disconnect. For planned reboots. */
void bsp_mqtt_publish_offline_and_wait(uint32_t timeout_ms);

/* ---- command queue (transports -> supervisor) ---- */
bool bsp_cmd_submit(const hh_cmd_t *cmd);
bool bsp_cmd_receive(hh_cmd_t *cmd, uint32_t wait_ms);

/* ---- OTA ---- */
void bsp_ota_init(void);
hh_err_t bsp_ota_start(const char *url,
                       const char *sha256); /* HH_ERR_STATE busy, HH_ERR_INVALID not allowed */
hh_err_t bsp_ota_boot_previous(void);
void bsp_ota_fill_health(hh_health_t *h);
/* Decision on the last OTA URL command, shown by GET /api/ota; `reason` NULL if accepted. */
void bsp_ota_note_cmd(const char *id, bool accepted, const char *reason);
int bsp_ota_status_json(char *out, size_t cap);
hh_err_t bsp_ota_mark_valid(void);
/* Rollback that works without bootloader support: make the other slot the boot partition, restart.
 */
void bsp_ota_boot_other_and_reboot(const char *why);

/* ---- HTTP ---- */
hh_err_t bsp_http_start(uint16_t port);
void bsp_http_set_index(const char *html, size_t len); /* embedded web UI, served at GET / */
bool bsp_http_running(void);

/* ---- task watchdog and progress registry ---- */
void bsp_wdt_subscribe(const char *name); /* current task */
void bsp_wdt_feed(void);
void bsp_tasks_fill(hh_health_t *h);
uint32_t bsp_tasks_max_progress_age_ms(void);

/* ---- supervisor ---- */
void supervisor_start(const char *site_name);
int supervisor_boot_json(char *out, size_t cap);
int supervisor_status_json(char *out, size_t cap);
void bsp_request_reboot(const char *why); /* planned: offline + bounded wait, then restart */

/* bsp_camera registers its routes on the shared server (bsp_http.c). */
struct httpd_uri;
hh_err_t bsp_http_register_uri(const struct httpd_uri *uri);

#endif
