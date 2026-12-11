/* Monotonic time plus SNTP-synchronised UTC. Stamps are UTC from the first sync on. */
#include <stdatomic.h>
#include <sys/time.h>

#include "esp_log.h"
#include "esp_netif_sntp.h"
#include "esp_sntp.h"
#include "esp_timer.h"

#include "bsp/bsp.h"

static const char *TAG = "bsp_time";

static atomic_bool s_started;
static atomic_uint_fast64_t s_last_sync_ms; /* monotonic ms of the last completed sync, 0 = never */

uint64_t bsp_time_ms(void)
{
    return (uint64_t)esp_timer_get_time() / 1000ULL;
}

static void on_sync(struct timeval *tv)
{
    (void)tv;
    atomic_store(&s_last_sync_ms, bsp_time_ms());
    ESP_LOGI(TAG, "SNTP synchronised");
}

void bsp_time_sntp_start(void)
{
    const hh_config_t *cfg = &bsp_config()->cfg;
    if (atomic_load(&s_started) || !cfg->time.sntp_enabled)
    {
        return;
    }
    esp_sntp_config_t sc = ESP_NETIF_SNTP_DEFAULT_CONFIG(cfg->time.sntp_server);
    sc.start = true;
    sc.sync_cb = on_sync;
    if (esp_netif_sntp_init(&sc) != ESP_OK)
    {
        ESP_LOGW(TAG, "SNTP init failed");
        return;
    }
    sntp_set_sync_interval(cfg->time.sync_interval_s * 1000u);
    atomic_store(&s_started, true);
    ESP_LOGI(TAG, "SNTP started: %s every %u s", cfg->time.sntp_server,
             (unsigned)cfg->time.sync_interval_s);
}

static bool bsp_time_synced(void)
{
    uint64_t last = atomic_load(&s_last_sync_ms);
    if (last == 0)
    {
        return false;
    }
    return bsp_time_ms() - last <= (uint64_t)bsp_config()->cfg.time.max_age_s * 1000ULL;
}

static uint32_t bsp_time_last_sync_age_s(void)
{
    uint64_t last = atomic_load(&s_last_sync_ms);
    return last == 0 ? UINT32_MAX : (uint32_t)((bsp_time_ms() - last) / 1000ULL);
}

bool bsp_time_utc(int32_t *sec, uint32_t *nsec)
{
    /* Once set, the clock keeps running; a stale sync is reported in health.sntp only. */
    if (atomic_load(&s_last_sync_ms) == 0)
    {
        *sec = 0;
        *nsec = 0;
        return false;
    }
    struct timeval tv;
    gettimeofday(&tv, NULL);
    *sec = (int32_t)tv.tv_sec;
    *nsec = (uint32_t)tv.tv_usec * 1000u;
    return true;
}

void bsp_time_fill_health(hh_health_t *h)
{
    h->sntp.enabled = bsp_config()->cfg.time.sntp_enabled;
    h->sntp.synced = bsp_time_synced();
    h->sntp.last_sync_age_s = bsp_time_last_sync_age_s();
    if (h->sntp.synced)
    {
        struct timeval tv;
        gettimeofday(&tv, NULL);
        h->sntp.utc_ms = (uint64_t)tv.tv_sec * 1000ULL + (uint64_t)tv.tv_usec / 1000ULL;
    }
}
