/* esp-mqtt adapter: LWT, boot/online on connect, cmd/+ intake with retained and fragment rejection,
 * non-blocking publishes only while connected. Commands go to the supervisor through a bounded
 * queue. */
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "mqtt_client.h"

#include "bsp/bsp.h"

static const char *TAG = "bsp_mqtt";

#define CMD_QUEUE_LEN 8

static esp_mqtt_client_handle_t s_client;
static atomic_bool s_started;
static atomic_bool s_connected;
static atomic_bool s_boot_acked;
static atomic_int s_boot_msg_id;
static atomic_uint s_reconnects;
static atomic_uint s_pub_fail;
static atomic_uint s_cmd_rejects;
static QueueHandle_t s_cmd_queue;
static char s_lwt_topic[HH_NS_MAX + 24];
static char s_cmd_filter[HH_NS_MAX + 8];
static char s_cmd_prefix[HH_NS_MAX + 8];

static void publish_result(const hh_cmd_t *cmd, const char *leaf, bool accepted, const char *reason)
{
    static uint32_t seq;
    char buf[320];
    hh_cmd_result_t r = {
        .seq = ++seq,
        .t_ms = bsp_time_ms(),
        .cmd = leaf,
        .id = cmd != NULL ? cmd->id : "",
        .source = "mqtt",
        .accepted = accepted,
        .reason = reason,
    };
    snprintf(r.boot_id, sizeof(r.boot_id), "%s", bsp_boot_id());
    int n = hh_json_cmd_result(&r, buf, sizeof(buf));
    if (n > 0)
    {
        (void)bsp_mqtt_publish("event/cmd_result", buf, (size_t)n, 1, false);
    }
}

static void on_data(const esp_mqtt_event_t *ev)
{
    char leaf[32];
    hh_cmd_t cmd;
    char reason[HH_CMD_REASON_MAX];
    size_t plen = strlen(s_cmd_prefix);

    if (ev->topic_len <= (int)plen || (size_t)ev->topic_len - plen >= sizeof(leaf) ||
        strncmp(ev->topic, s_cmd_prefix, plen) != 0)
    {
        return;
    }
    memcpy(leaf, ev->topic + plen, (size_t)ev->topic_len - plen);
    leaf[(size_t)ev->topic_len - plen] = '\0';

    if (ev->retain)
    {
        atomic_fetch_add(&s_cmd_rejects, 1);
        publish_result(NULL, leaf, false, "retained");
        return;
    }
    if (ev->data_len != ev->total_data_len || ev->current_data_offset != 0)
    {
        atomic_fetch_add(&s_cmd_rejects, 1);
        publish_result(NULL, leaf, false, "fragmented");
        return;
    }
    if (!hh_cmd_parse(leaf, ev->data, (size_t)ev->data_len, HH_CMD_SRC_MQTT, &cmd, reason))
    {
        atomic_fetch_add(&s_cmd_rejects, 1);
        publish_result(&cmd, leaf, false, reason);
        return;
    }
    if (!bsp_cmd_submit(&cmd))
    {
        publish_result(&cmd, leaf, false, cmd.type == HH_CMD_RING ? "disabled" : "queue_full");
    }
    /* accepted results are published by the supervisor once the command has been acted on */
}

static void mqtt_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    (void)base;
    esp_mqtt_event_handle_t ev = (esp_mqtt_event_handle_t)data;
    switch ((esp_mqtt_event_id_t)id)
    {
        case MQTT_EVENT_CONNECTED:
        {
            static char boot[1024];
            atomic_store(&s_connected, true);
            (void)esp_mqtt_client_subscribe_single(s_client, s_cmd_filter, 1);
            (void)esp_mqtt_client_publish(s_client, s_lwt_topic, "online", 6, 1, 1);
            int n = supervisor_boot_json(boot, sizeof(boot));
            if (n > 0)
            {
                char topic[HH_NS_MAX + 24];
                snprintf(topic, sizeof(topic), "%s/status/boot", bsp_config()->names.mqtt_root);
                atomic_store(&s_boot_msg_id,
                             esp_mqtt_client_publish(s_client, topic, boot, n, 1, 1));
            }
            ESP_LOGI(TAG, "connected");
            break;
        }
        case MQTT_EVENT_PUBLISHED:
            if (ev->msg_id == atomic_load(&s_boot_msg_id) && ev->msg_id > 0)
            {
                atomic_store(&s_boot_acked, true);
            }
            break;
        case MQTT_EVENT_DATA:
            on_data(ev);
            break;
        case MQTT_EVENT_DISCONNECTED:
            atomic_store(&s_connected, false);
            atomic_fetch_add(&s_reconnects, 1);
            ESP_LOGW(TAG, "disconnected");
            break;
        case MQTT_EVENT_ERROR:
            ESP_LOGW(TAG, "error type=%d",
                     ev->error_handle != NULL ? (int)ev->error_handle->error_type : -1);
            break;
        default:
            break;
    }
}

void bsp_mqtt_start(void)
{
    const bsp_config_t *bc = bsp_config();
    if (atomic_load(&s_started) || !bc->cfg.mqtt.enabled)
    {
        return;
    }
    if (s_cmd_queue == NULL)
    {
        s_cmd_queue = xQueueCreate(CMD_QUEUE_LEN, sizeof(hh_cmd_t));
    }
    snprintf(s_lwt_topic, sizeof(s_lwt_topic), "%s/status/online", bc->names.mqtt_root);
    snprintf(s_cmd_filter, sizeof(s_cmd_filter), "%s/cmd/+", bc->names.mqtt_root);
    snprintf(s_cmd_prefix, sizeof(s_cmd_prefix), "%s/cmd/", bc->names.mqtt_root);

    esp_mqtt_client_config_t cfg = {
        .broker.address.uri = bc->cfg.mqtt.uri,
        .credentials.client_id = bc->names.client_id,
        .credentials.username = bc->cfg.mqtt.username[0] ? bc->cfg.mqtt.username : NULL,
        .credentials.authentication.password =
            bc->cfg.mqtt.password[0] ? bc->cfg.mqtt.password : NULL,
        .session.last_will.topic = s_lwt_topic,
        .session.last_will.msg = "offline",
        .session.last_will.msg_len = 7,
        .session.last_will.qos = 1,
        .session.last_will.retain = 1,
        .session.keepalive = bc->cfg.mqtt.keepalive_s,
        .network.timeout_ms = bc->cfg.mqtt.network_timeout_ms,
        .network.reconnect_timeout_ms = (int)bc->cfg.mqtt.reconnect_ms,
        .buffer.size = 2048,
        .buffer.out_size = 2048,
        .outbox.limit = 32768,
    };
    s_client = esp_mqtt_client_init(&cfg);
    if (s_client == NULL)
    {
        ESP_LOGE(TAG, "client init failed");
        return;
    }
    (void)esp_mqtt_client_register_event(s_client, ESP_EVENT_ANY_ID, mqtt_event, NULL);
    if (esp_mqtt_client_start(s_client) == ESP_OK)
    {
        atomic_store(&s_started, true);
        ESP_LOGI(TAG, "started: %s as %s", bc->cfg.mqtt.uri, bc->names.client_id);
    }
}

bool bsp_mqtt_started(void)
{
    return atomic_load(&s_started);
}

bool bsp_mqtt_connected(void)
{
    return atomic_load(&s_connected);
}

bool bsp_mqtt_boot_acked(void)
{
    return atomic_load(&s_boot_acked);
}

/* Direct publish: esp-mqtt sends from the caller, bounded by network.timeout_ms. The enqueue API
 * is not used because the client task drains its outbox one message per loop iteration (about once
 * a second when idle), which saturates the outbox at telemetry rates. */
hh_err_t bsp_mqtt_publish(const char *rel_topic, const char *payload, size_t len, int qos,
                          bool retain)
{
    char topic[HH_NS_MAX + HH_TOPIC_MAX + 2];
    if (!atomic_load(&s_connected))
    {
        return HH_ERR_STATE;
    }
    if (hh_names_mqtt_topic(&bsp_config()->names, rel_topic, topic, sizeof(topic)) < 0)
    {
        return HH_ERR_BOUNDS;
    }
    if (esp_mqtt_client_publish(s_client, topic, payload, (int)len, qos, retain ? 1 : 0) < 0)
    {
        atomic_fetch_add(&s_pub_fail, 1);
        return HH_ERR_BUS;
    }
    return HH_OK;
}

void bsp_mqtt_fill_health(hh_health_t *h)
{
    h->mqtt.connected = atomic_load(&s_connected);
    h->mqtt.reconnects = atomic_load(&s_reconnects);
    h->mqtt.pub_fail = atomic_load(&s_pub_fail);
    h->mqtt.cmd_rejects = atomic_load(&s_cmd_rejects);
}

void bsp_mqtt_publish_offline_and_wait(uint32_t timeout_ms)
{
    if (!atomic_load(&s_connected))
    {
        return;
    }
    /* blocking publish is bounded by the client's network timeout; wait briefly for delivery */
    (void)esp_mqtt_client_publish(s_client, s_lwt_topic, "offline", 7, 1, 1);
    vTaskDelay(pdMS_TO_TICKS(timeout_ms));
    (void)esp_mqtt_client_disconnect(s_client);
}

bool bsp_cmd_submit(const hh_cmd_t *cmd)
{
    if (cmd->type == HH_CMD_RING)
    {
        return led_ctrl_submit(cmd); /* applied within 10 ms; state/ring is the acknowledgement */
    }
    if (s_cmd_queue == NULL)
    {
        s_cmd_queue = xQueueCreate(CMD_QUEUE_LEN, sizeof(hh_cmd_t));
    }
    if (xQueueSend(s_cmd_queue, cmd, 0) != pdTRUE)
    {
        return false;
    }
    return true;
}

bool bsp_cmd_receive(hh_cmd_t *cmd, uint32_t wait_ms)
{
    if (s_cmd_queue == NULL)
    {
        s_cmd_queue = xQueueCreate(CMD_QUEUE_LEN, sizeof(hh_cmd_t));
    }
    return xQueueReceive(s_cmd_queue, cmd, pdMS_TO_TICKS(wait_ms)) == pdTRUE;
}
