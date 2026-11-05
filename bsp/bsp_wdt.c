/* Task watchdog subscription plus a progress registry used by health and the self-test. A task
 * feeds only after real progress; the supervisor reads the ages. */
#include <string.h>

#include "esp_task_wdt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "bsp/bsp.h"

typedef struct
{
    char name[12];
    TaskHandle_t handle;
    uint64_t last_feed_ms;
} entry_t;

static entry_t s_tasks[HH_MAX_TASKS];
static uint8_t s_count;
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;

void bsp_wdt_subscribe(const char *name)
{
    TaskHandle_t self = xTaskGetCurrentTaskHandle();
    portENTER_CRITICAL(&s_lock);
    if (s_count < HH_MAX_TASKS)
    {
        entry_t *e = &s_tasks[s_count++];
        snprintf(e->name, sizeof(e->name), "%s", name);
        e->handle = self;
        e->last_feed_ms = bsp_time_ms();
    }
    portEXIT_CRITICAL(&s_lock);
    (void)esp_task_wdt_add(self);
}

void bsp_wdt_feed(void)
{
    TaskHandle_t self = xTaskGetCurrentTaskHandle();
    uint64_t now = bsp_time_ms();
    portENTER_CRITICAL(&s_lock);
    for (uint8_t i = 0; i < s_count; i++)
    {
        if (s_tasks[i].handle == self)
        {
            s_tasks[i].last_feed_ms = now;
            break;
        }
    }
    portEXIT_CRITICAL(&s_lock);
    (void)esp_task_wdt_reset();
}

void bsp_tasks_fill(hh_health_t *h)
{
    uint64_t now = bsp_time_ms();
    portENTER_CRITICAL(&s_lock);
    h->n_tasks = s_count;
    for (uint8_t i = 0; i < s_count; i++)
    {
        snprintf(h->tasks[i].name, sizeof(h->tasks[i].name), "%s", s_tasks[i].name);
        h->tasks[i].progress_age_ms = (uint32_t)(now - s_tasks[i].last_feed_ms);
        h->tasks[i].stack_hwm =
            (uint32_t)uxTaskGetStackHighWaterMark(s_tasks[i].handle) * sizeof(StackType_t);
    }
    portEXIT_CRITICAL(&s_lock);
}

uint32_t bsp_tasks_max_progress_age_ms(void)
{
    uint64_t now = bsp_time_ms();
    uint32_t max = 0;
    portENTER_CRITICAL(&s_lock);
    for (uint8_t i = 0; i < s_count; i++)
    {
        uint32_t age = (uint32_t)(now - s_tasks[i].last_feed_ms);
        if (age > max)
        {
            max = age;
        }
    }
    portEXIT_CRITICAL(&s_lock);
    return max;
}
