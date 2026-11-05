/* NVS access with the documented init policy: erase only when the partition is full or was written
 * by a newer NVS format. Legacy keys (namespace "ring") are never touched. */
#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"

#include "bsp/bsp.h"

static const char *TAG = "bsp_nvs";

static hh_err_t map(esp_err_t e)
{
    switch (e)
    {
        case ESP_OK:
            return HH_OK;
        case ESP_ERR_NVS_NOT_FOUND:
            return HH_ERR_NOT_FOUND;
        case ESP_ERR_NVS_INVALID_LENGTH:
            return HH_ERR_BOUNDS;
        default:
            return HH_ERR_BUS;
    }
}

hh_err_t bsp_nvs_init(void)
{
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_LOGW(TAG, "nvs init %s; erasing partition", esp_err_to_name(e));
        if (nvs_flash_erase() == ESP_OK)
        {
            e = nvs_flash_init();
        }
    }
    if (e != ESP_OK)
    {
        ESP_LOGE(TAG, "nvs unavailable: %s", esp_err_to_name(e));
    }
    return map(e);
}

static hh_err_t open_ns(const char *ns, nvs_open_mode_t mode, nvs_handle_t *h)
{
    return map(nvs_open(ns, mode, h));
}

hh_err_t bsp_nvs_get_blob(const char *ns, const char *key, void *buf, size_t cap, size_t *len)
{
    nvs_handle_t h;
    hh_err_t rc = open_ns(ns, NVS_READONLY, &h);
    if (rc != HH_OK)
    {
        return rc;
    }
    size_t n = cap;
    esp_err_t e = nvs_get_blob(h, key, buf, &n);
    nvs_close(h);
    if (e == ESP_OK)
    {
        *len = n;
    }
    return map(e);
}

hh_err_t bsp_nvs_set_blob(const char *ns, const char *key, const void *buf, size_t len)
{
    nvs_handle_t h;
    hh_err_t rc = open_ns(ns, NVS_READWRITE, &h);
    if (rc != HH_OK)
    {
        return rc;
    }
    esp_err_t e = nvs_set_blob(h, key, buf, len);
    if (e == ESP_OK)
    {
        e = nvs_commit(h);
    }
    nvs_close(h);
    return map(e);
}

hh_err_t bsp_nvs_erase_key(const char *ns, const char *key)
{
    nvs_handle_t h;
    hh_err_t rc = open_ns(ns, NVS_READWRITE, &h);
    if (rc != HH_OK)
    {
        return rc;
    }
    esp_err_t e = nvs_erase_key(h, key);
    if (e == ESP_OK)
    {
        e = nvs_commit(h);
    }
    nvs_close(h);
    return e == ESP_ERR_NVS_NOT_FOUND ? HH_OK : map(e);
}

hh_err_t bsp_nvs_get_u32(const char *ns, const char *key, uint32_t *val)
{
    nvs_handle_t h;
    hh_err_t rc = open_ns(ns, NVS_READONLY, &h);
    if (rc != HH_OK)
    {
        return rc;
    }
    esp_err_t e = nvs_get_u32(h, key, val);
    nvs_close(h);
    return map(e);
}

hh_err_t bsp_nvs_set_u32(const char *ns, const char *key, uint32_t val)
{
    nvs_handle_t h;
    hh_err_t rc = open_ns(ns, NVS_READWRITE, &h);
    if (rc != HH_OK)
    {
        return rc;
    }
    esp_err_t e = nvs_set_u32(h, key, val);
    if (e == ESP_OK)
    {
        e = nvs_commit(h);
    }
    nvs_close(h);
    return map(e);
}

hh_err_t bsp_nvs_get_u8(const char *ns, const char *key, uint8_t *val)
{
    nvs_handle_t h;
    hh_err_t rc = open_ns(ns, NVS_READONLY, &h);
    if (rc != HH_OK)
    {
        return rc;
    }
    esp_err_t e = nvs_get_u8(h, key, val);
    nvs_close(h);
    return map(e);
}

hh_err_t bsp_nvs_set_u8(const char *ns, const char *key, uint8_t val)
{
    nvs_handle_t h;
    hh_err_t rc = open_ns(ns, NVS_READWRITE, &h);
    if (rc != HH_OK)
    {
        return rc;
    }
    esp_err_t e = nvs_set_u8(h, key, val);
    if (e == ESP_OK)
    {
        e = nvs_commit(h);
    }
    nvs_close(h);
    return map(e);
}
