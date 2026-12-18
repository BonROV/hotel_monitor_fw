/* OTA: HTTP download with project-name allowlist, progress on status/ota, boot_previous, and the
 * The image is never marked valid here;
 * the supervisor does that after the self-test. */
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>

#include "esp_app_desc.h"
#include "esp_http_client.h"
#include "esp_https_ota.h"
#include "esp_image_format.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mbedtls/sha256.h"

#include "bsp/bsp.h"
#include "hh/json.h"

static const char *TAG = "bsp_ota";

typedef enum
{
    OTA_IDLE,
    OTA_DOWNLOADING,
    OTA_VERIFYING,
    OTA_REBOOTING,
    OTA_FAILED,
    OTA_REJECTED
} ota_state_t;

static atomic_int s_state;
static atomic_uint s_progress;
static char s_url[HH_CMD_URL_MAX];
static char s_sha256[65];
static char s_url_host[64];
static char s_error[64];
static char s_image_project[32]; /* from the downloaded image's header */
static char s_image_version[32];
static atomic_bool s_running;

/* Last OTA URL command decision, for GET /api/ota. */
typedef struct
{
    bool set;
    bool accepted;
    char id[HH_CMD_ID_MAX];
    char reason[HH_CMD_REASON_MAX];
} ota_cmd_note_t;

static portMUX_TYPE s_cmd_lock = portMUX_INITIALIZER_UNLOCKED;
static ota_cmd_note_t s_last_cmd;

static const char *state_str(ota_state_t s)
{
    switch (s)
    {
        case OTA_DOWNLOADING:
            return "downloading";
        case OTA_VERIFYING:
            return "verifying";
        case OTA_REBOOTING:
            return "rebooting";
        case OTA_FAILED:
            return "failed";
        case OTA_REJECTED:
            return "rejected";
        default:
            return "idle";
    }
}

static void publish_status(void)
{
    char buf[256];
    hh_ota_status_t s = {
        .state = state_str((ota_state_t)atomic_load(&s_state)),
        .progress_pct = (uint8_t)atomic_load(&s_progress),
        .url_host = s_url_host,
        .error = s_error[0] != '\0' ? s_error : NULL,
    };
    snprintf(s.boot_id, sizeof(s.boot_id), "%s", bsp_boot_id());
    int n = hh_json_ota_status(&s, buf, sizeof(buf));
    if (n > 0)
    {
        (void)bsp_mqtt_publish("status/ota", buf, (size_t)n, 1, true);
    }
}

static void set_state(ota_state_t st, const char *error)
{
    snprintf(s_error, sizeof(s_error), "%s", error != NULL ? error : "");
    atomic_store(&s_state, (int)st); /* after the error text */
    publish_status();
}

static bool project_allowed(const char *name)
{
    const hh_config_t *cfg = &bsp_config()->cfg;
    for (int i = 0; i < cfg->ota.n_accept_project_names; i++)
    {
        if (strcmp(cfg->ota.accept_project_names[i], name) == 0)
        {
            return true;
        }
    }
    return false;
}

static bool digest_is(const uint8_t digest[32], const char *hex)
{
    char got[65];
    for (int i = 0; i < 32; i++)
    {
        snprintf(got + 2 * i, 3, "%02x", digest[i]);
    }
    return strcmp(got, hex) == 0;
}

/* `hex` is the SHA-256 of the downloaded file (`sha256sum x.bin`); the digest appended to the image
 * is also accepted. Read back from flash, so it covers what was written. */
static bool sha_matches(const esp_partition_t *part, size_t file_len, const char *hex)
{
    static uint8_t buf[1024];
    uint8_t digest[32];
    mbedtls_sha256_context ctx;
    bool ok = file_len <= part->size;

    mbedtls_sha256_init(&ctx);
    ok = ok && mbedtls_sha256_starts(&ctx, 0) == 0;
    for (size_t off = 0; ok && off < file_len;)
    {
        size_t n = file_len - off < sizeof(buf) ? file_len - off : sizeof(buf);
        ok = esp_partition_read(part, off, buf, n) == ESP_OK &&
             mbedtls_sha256_update(&ctx, buf, n) == 0;
        off += n;
    }
    ok = ok && mbedtls_sha256_finish(&ctx, digest) == 0;
    mbedtls_sha256_free(&ctx);
    if (ok && digest_is(digest, hex))
    {
        return true;
    }
    return esp_partition_get_sha256(part, digest) == ESP_OK && digest_is(digest, hex);
}

static void ota_task(void *arg)
{
    (void)arg;
    esp_https_ota_handle_t handle = NULL;
    esp_app_desc_t desc;
    esp_err_t e;
    bool rebooting = false;

    bsp_camera_suspend();
    esp_http_client_config_t http = {
        .url = s_url,
        .timeout_ms = 15000,
        .keep_alive_enable = true,
    };
    esp_https_ota_config_t cfg = {.http_config = &http};

    e = esp_https_ota_begin(&cfg, &handle);
    if (e != ESP_OK)
    {
        set_state(OTA_FAILED, esp_err_to_name(e));
        goto done;
    }
    e = esp_https_ota_get_img_desc(handle, &desc);
    if (e != ESP_OK)
    {
        (void)esp_https_ota_abort(handle);
        set_state(OTA_FAILED, "image_desc");
        goto done;
    }
    snprintf(s_image_project, sizeof(s_image_project), "%.31s", desc.project_name);
    snprintf(s_image_version, sizeof(s_image_version), "%.31s", desc.version);
    if (!project_allowed(desc.project_name))
    {
        (void)esp_https_ota_abort(handle);
        set_state(OTA_REJECTED, "project_name");
        goto done;
    }
    ESP_LOGI(TAG, "downloading %s %s", desc.project_name, desc.version);

    unsigned last_pct = 0;
    for (;;)
    {
        e = esp_https_ota_perform(handle);
        if (e != ESP_ERR_HTTPS_OTA_IN_PROGRESS)
        {
            break;
        }
        int total = esp_https_ota_get_image_size(handle);
        int read = esp_https_ota_get_image_len_read(handle);
        if (total > 0 && read >= 0)
        {
            unsigned pct = (unsigned)((100LL * read) / total);
            atomic_store(&s_progress, pct);
            if (pct >= last_pct + 10) /* status/ota stays at 10 % steps */
            {
                last_pct = pct;
                publish_status();
            }
        }
    }
    if (e != ESP_OK || !esp_https_ota_is_complete_data_received(handle))
    {
        (void)esp_https_ota_abort(handle);
        set_state(OTA_FAILED, e != ESP_OK ? esp_err_to_name(e) : "incomplete");
        goto done;
    }
    atomic_store(&s_progress, 100);
    set_state(OTA_VERIFYING, NULL);

    /* Checked before finish: finish switches the boot slot, and switching back would put the
     * running image on trial again. A rejected image is made unbootable. */
    const esp_partition_t *target = esp_ota_get_next_update_partition(NULL);
    int file_len = esp_https_ota_get_image_len_read(handle);
    if (s_sha256[0] != '\0' &&
        (target == NULL || file_len <= 0 || !sha_matches(target, (size_t)file_len, s_sha256)))
    {
        (void)esp_https_ota_abort(handle);
        if (target != NULL)
        {
            (void)esp_partition_erase_range(target, 0, target->erase_size);
        }
        set_state(OTA_REJECTED, "sha256");
        goto done;
    }
    e = esp_https_ota_finish(handle); /* verifies and sets boot partition */
    if (e != ESP_OK)
    {
        set_state(OTA_FAILED, esp_err_to_name(e));
        goto done;
    }
    set_state(OTA_REBOOTING, NULL);
    bsp_request_reboot("ota");
    rebooting = true;

done:
    if (!rebooting)
    {
        bsp_camera_resume();
    }
    atomic_store(&s_running, false);
    vTaskDelete(NULL);
}

void bsp_ota_init(void)
{
    const esp_partition_t *running = esp_ota_get_running_partition();
    ESP_LOGI(TAG, "running %s state %s", running != NULL ? running->label : "?",
             bsp_ota_running_state_str());
}

static bool url_allowed(const char *url)
{
    const hh_config_t *cfg = &bsp_config()->cfg;
    if (cfg->ota.n_allowed_url_prefixes == 0)
    {
        return true;
    }
    for (int i = 0; i < cfg->ota.n_allowed_url_prefixes; i++)
    {
        if (strncmp(url, cfg->ota.allowed_url_prefixes[i],
                    strlen(cfg->ota.allowed_url_prefixes[i])) == 0)
        {
            return true;
        }
    }
    return false;
}

hh_err_t bsp_ota_start(const char *url, const char *sha256)
{
    bool expected = false;
    if (!url_allowed(url))
    {
        return HH_ERR_INVALID;
    }
    if (!atomic_compare_exchange_strong(&s_running, &expected, true))
    {
        return HH_ERR_STATE;
    }
    snprintf(s_url, sizeof(s_url), "%s", url);
    snprintf(s_sha256, sizeof(s_sha256), "%s", sha256 != NULL ? sha256 : "");
    /* host portion for status: between "://" and the next '/' */
    const char *h = strstr(url, "://");
    h = h != NULL ? h + 3 : url;
    size_t n = strcspn(h, "/");
    snprintf(s_url_host, sizeof(s_url_host), "%.*s", (int)(n < 63 ? n : 63), h);
    s_image_project[0] = '\0';
    s_image_version[0] = '\0';
    atomic_store(&s_progress, 0);
    /* Reset before the task runs so readers never see the previous result. */
    set_state(OTA_DOWNLOADING, NULL);
    if (xTaskCreate(ota_task, "ota", 10240, NULL, 4, NULL) != pdPASS)
    {
        atomic_store(&s_running, false);
        set_state(OTA_FAILED, "task_create");
        return HH_ERR_BUS;
    }
    return HH_OK;
}

hh_err_t bsp_ota_boot_previous(void)
{
    const esp_partition_t *other = esp_ota_get_next_update_partition(NULL);
    esp_app_desc_t desc;
    esp_ota_img_states_t st = ESP_OTA_IMG_UNDEFINED;
    if (other == NULL || esp_ota_get_partition_description(other, &desc) != ESP_OK)
    {
        return HH_ERR_NOT_FOUND;
    }
    (void)esp_ota_get_state_partition(other, &st);
    if (st == ESP_OTA_IMG_INVALID || st == ESP_OTA_IMG_ABORTED)
    {
        return HH_ERR_STATE;
    }
    if (esp_ota_set_boot_partition(other) != ESP_OK)
    {
        return HH_ERR_BUS;
    }
    ESP_LOGW(TAG, "boot_previous -> %s (%s %s)", other->label, desc.project_name, desc.version);
    bsp_request_reboot("boot_previous");
    return HH_OK;
}

void bsp_ota_fill_health(hh_health_t *h)
{
    snprintf(h->ota.state, sizeof(h->ota.state), "%s",
             state_str((ota_state_t)atomic_load(&s_state)));
    h->ota.progress_pct = (uint8_t)atomic_load(&s_progress);
}

static void partition_json(hh_jw_t *w, const char *key, const esp_partition_t *p)
{
    esp_app_desc_t desc;
    esp_ota_img_states_t st = ESP_OTA_IMG_UNDEFINED;
    hh_jw_obj_begin(w, key);
    if (p == NULL)
    {
        hh_jw_null(w, "label");
    }
    else
    {
        hh_jw_str(w, "label", p->label);
        (void)esp_ota_get_state_partition(p, &st);
        if (esp_ota_get_partition_description(p, &desc) == ESP_OK)
        {
            hh_jw_str(w, "project", desc.project_name);
            hh_jw_str(w, "version", desc.version);
            hh_jw_str(w, "idf", desc.idf_ver);
        }
        else
        {
            hh_jw_null(w, "project");
        }
        const char *s = st == ESP_OTA_IMG_NEW              ? "new"
                        : st == ESP_OTA_IMG_PENDING_VERIFY ? "pending_verify"
                        : st == ESP_OTA_IMG_VALID          ? "valid"
                        : st == ESP_OTA_IMG_INVALID        ? "invalid"
                        : st == ESP_OTA_IMG_ABORTED        ? "aborted"
                                                           : "undefined";
        hh_jw_str(w, "ota_state", s);
    }
    hh_jw_obj_end(w);
}

void bsp_ota_note_cmd(const char *id, bool accepted, const char *reason)
{
    ota_cmd_note_t c = {.set = true, .accepted = accepted};
    snprintf(c.id, sizeof(c.id), "%s", id != NULL ? id : "");
    snprintf(c.reason, sizeof(c.reason), "%s", reason != NULL ? reason : "");
    taskENTER_CRITICAL(&s_cmd_lock);
    s_last_cmd = c;
    taskEXIT_CRITICAL(&s_cmd_lock);
}

int bsp_ota_status_json(char *out, size_t cap)
{
    hh_jw_t w;
    ota_cmd_note_t c;
    taskENTER_CRITICAL(&s_cmd_lock);
    c = s_last_cmd;
    taskEXIT_CRITICAL(&s_cmd_lock);
    /* State is read after the note so an accepted id never pairs with an older run. */
    ota_state_t st = (ota_state_t)atomic_load(&s_state);

    hh_jw_init(&w, out, cap);
    hh_jw_obj_begin(&w, NULL);
    hh_jw_str(&w, "boot_id", bsp_boot_id());
    hh_jw_str(&w, "state", state_str(st));
    hh_jw_u32(&w, "progress_pct", atomic_load(&s_progress));
    hh_jw_str(&w, "url_host", s_url_host);
    hh_jw_str(&w, "error", s_error[0] ? s_error : NULL);
    if (c.set)
    {
        hh_jw_obj_begin(&w, "last_cmd");
        hh_jw_str(&w, "id", c.id);
        hh_jw_str(&w, "result", c.accepted ? "accepted" : "rejected");
        hh_jw_str(&w, "reason", c.reason[0] ? c.reason : NULL);
        hh_jw_obj_end(&w);
    }
    else
    {
        hh_jw_null(&w, "last_cmd");
    }
    if (s_image_version[0] != '\0')
    {
        hh_jw_obj_begin(&w, "image");
        hh_jw_str(&w, "project", s_image_project);
        hh_jw_str(&w, "version", s_image_version);
        hh_jw_obj_end(&w);
    }
    else
    {
        hh_jw_null(&w, "image");
    }
    partition_json(&w, "running", esp_ota_get_running_partition());
    partition_json(&w, "inactive", esp_ota_get_next_update_partition(NULL));
    hh_jw_bool(&w, "rollback_possible", esp_ota_check_rollback_is_possible());
    hh_jw_obj_end(&w);
    return hh_jw_finish(&w);
}

hh_err_t bsp_ota_mark_valid(void)
{
    esp_err_t e = esp_ota_mark_app_valid_cancel_rollback();
    return e == ESP_OK ? HH_OK : HH_ERR_STATE;
}

void bsp_ota_boot_other_and_reboot(const char *why)
{
    const esp_partition_t *other = esp_ota_get_next_update_partition(NULL);
    esp_app_desc_t desc;
    ESP_LOGE(TAG, "unverified image failed (%s): booting the other slot", why);
    bsp_mqtt_publish_offline_and_wait(500);
    /* With a rollback-capable bootloader the running slot is PENDING_VERIFY: mark it invalid and
     * let the bootloader return to the other slot, which keeps its VALID state. On a bootloader
     * without rollback the slot stays NEW and that call fails, so fall back to re-pointing otadata
     * (the other slot then boots as NEW and re-runs its self-test). */
    if (esp_ota_mark_app_invalid_rollback_and_reboot() != ESP_OK)
    {
        ESP_LOGW(TAG, "native rollback unavailable: re-pointing the boot partition");
    }
    if (other != NULL && esp_ota_get_partition_description(other, &desc) == ESP_OK)
    {
        (void)esp_ota_set_boot_partition(other);
    }
    else
    {
        ESP_LOGE(TAG, "no other image to boot; restarting this one");
    }
    esp_restart();
}
