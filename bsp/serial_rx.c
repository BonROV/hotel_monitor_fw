/* J5 serial receiver: RX-only UART1 on GPIO22, framing from configuration, frames into a static
 * ring read by the transports. FIFO overflow and ring overrun are counted, never fatal. */
#include <string.h>

#include "driver/uart.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "bsp/board_hotel_revc.h"
#include "bsp/bsp.h"
#include "hh/bender.h"
#include "hh/serial_framer.h"

static const char *TAG = "serial_rx";

#define RING_SLOTS   16
#define N_CONSUMERS  2
#define RX_BUF_BYTES 2048
#define READ_CHUNK   256

typedef struct
{
    uint16_t len;
    uint64_t t_ms;
    uint8_t data[HH_SERIAL_FRAME_MAX];
} slot_t;

static slot_t s_ring[RING_SLOTS];
static uint32_t s_write_idx;             /* total frames written */
static uint32_t s_read_idx[N_CONSUMERS]; /* total frames consumed per consumer */
static SemaphoreHandle_t s_lock;
static hh_framer_t s_framer;
static QueueHandle_t s_uart_queue;
static uint32_t s_overflow_drops;
static uint32_t s_ring_drops;
static bool s_parse_bender;
static hh_bender_state_t s_bender; /* written under s_lock */

static void on_frame(void *ctx, const uint8_t *data, size_t len, uint64_t t_ms)
{
    (void)ctx;
    hh_bender_frame_t bf;
    hh_bender_result_t br = HH_BENDER_NOT_BGF;
    if (s_parse_bender)
    {
        br = hh_bender_parse(data, len, &bf); /* outside the lock; a few dozen byte compares */
    }
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(5)) != pdTRUE)
    {
        s_ring_drops++;
        return;
    }
    if (s_parse_bender)
    {
        hh_bender_apply(&s_bender, br, &bf, t_ms);
    }
    /* a consumer more than RING_SLOTS behind loses its oldest frame */
    for (int c = 0; c < N_CONSUMERS; c++)
    {
        if (s_write_idx - s_read_idx[c] >= RING_SLOTS)
        {
            s_read_idx[c] = s_write_idx - RING_SLOTS + 1;
            s_ring_drops++;
        }
    }
    slot_t *slot = &s_ring[s_write_idx % RING_SLOTS];
    slot->len = (uint16_t)len;
    slot->t_ms = t_ms;
    memcpy(slot->data, data, len);
    s_write_idx++;
    xSemaphoreGive(s_lock);
}

bool serial_frame_pop(int consumer, uint8_t *buf, size_t cap, size_t *len, uint64_t *t_ms)
{
    bool got = false;
    if (s_lock == NULL || consumer < 0 || consumer >= N_CONSUMERS)
    {
        return false;
    }
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(5)) != pdTRUE)
    {
        return false;
    }
    if (s_read_idx[consumer] != s_write_idx)
    {
        const slot_t *slot = &s_ring[s_read_idx[consumer] % RING_SLOTS];
        size_t n = slot->len < cap ? slot->len : cap;
        memcpy(buf, slot->data, n);
        *len = n;
        *t_ms = slot->t_ms;
        s_read_idx[consumer]++;
        got = true;
    }
    xSemaphoreGive(s_lock);
    return got;
}

void serial_fill_health(hh_health_t *h)
{
    h->serial.frames = s_framer.frames;
    h->serial.overflow_drops = s_overflow_drops;
    h->serial.ring_drops = s_ring_drops;
    h->serial.dropped_overlong = s_framer.dropped_overlong;
    h->serial.dropped_empty = s_framer.dropped_empty;
    h->serial.bender_frames = s_bender.seq; /* counters: a torn read is harmless */
    h->serial.bender_bad_checksum = s_bender.bad_checksum;
    h->serial.bender_unparsed = s_bender.unparsed;
}

void bsp_bender_read(hh_bender_state_t *out)
{
    if (s_lock == NULL || xSemaphoreTake(s_lock, pdMS_TO_TICKS(5)) != pdTRUE)
    {
        memset(out, 0, sizeof(*out));
        return;
    }
    *out = s_bender;
    xSemaphoreGive(s_lock);
}

static void serial_task(void *arg)
{
    (void)arg;
    static uint8_t chunk[READ_CHUNK];
    uart_event_t ev;

    bsp_wdt_subscribe("serial_rx");
    for (;;)
    {
        bool got = xQueueReceive(s_uart_queue, &ev, pdMS_TO_TICKS(100)) == pdTRUE;
        uint64_t now = bsp_time_ms();
        if (got)
        {
            switch (ev.type)
            {
                case UART_DATA:
                {
                    size_t avail = 0;
                    (void)uart_get_buffered_data_len(BOARD_UART_J5_PORT, &avail);
                    while (avail > 0)
                    {
                        int n = uart_read_bytes(BOARD_UART_J5_PORT, chunk, sizeof(chunk), 0);
                        if (n <= 0)
                        {
                            break;
                        }
                        hh_framer_push(&s_framer, chunk, (size_t)n, now, on_frame, NULL);
                        avail -= (size_t)n;
                    }
                    break;
                }
                case UART_FIFO_OVF:
                case UART_BUFFER_FULL:
                    s_overflow_drops++;
                    (void)uart_flush_input(BOARD_UART_J5_PORT);
                    xQueueReset(s_uart_queue);
                    s_framer.len = 0; /* bytes were lost: the partial frame is meaningless */
                    s_framer.overlong = false;
                    break;
                default:
                    break; /* parity/frame errors are reported by the framer's drop counts */
            }
        }
        hh_framer_tick(&s_framer, now, on_frame, NULL);
        bsp_wdt_feed();
    }
}

void serial_rx_start(void)
{
    const hh_config_t *cfg = &bsp_config()->cfg;
    if (!cfg->serial.enabled)
    {
        return;
    }
    s_lock = xSemaphoreCreateMutex();
    hh_framer_init(&s_framer, cfg);
    s_parse_bender = cfg->serial.parser == HH_SERIAL_PARSER_BENDER;

    uart_config_t uc = {
        .baud_rate = (int)cfg->serial.baud,
        .data_bits = (uart_word_length_t)(cfg->serial.data_bits - 5),
        .parity = cfg->serial.parity == HH_PARITY_NONE   ? UART_PARITY_DISABLE
                  : cfg->serial.parity == HH_PARITY_EVEN ? UART_PARITY_EVEN
                                                         : UART_PARITY_ODD,
        .stop_bits = cfg->serial.stop_bits == 2 ? UART_STOP_BITS_2 : UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    if (uart_driver_install(BOARD_UART_J5_PORT, RX_BUF_BYTES, 0, 16, &s_uart_queue, 0) != ESP_OK ||
        uart_param_config(BOARD_UART_J5_PORT, &uc) != ESP_OK ||
        uart_set_pin(BOARD_UART_J5_PORT, UART_PIN_NO_CHANGE, BOARD_UART_J5_RX_GPIO,
                     UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK)
    {
        ESP_LOGE(TAG, "UART init failed; serial disabled");
        return;
    }
    xTaskCreate(serial_task, "serial_rx", 3072, NULL, 11, NULL);
    ESP_LOGI(TAG, "J5 RX on GPIO%d %u baud", BOARD_UART_J5_RX_GPIO, (unsigned)cfg->serial.baud);
}
