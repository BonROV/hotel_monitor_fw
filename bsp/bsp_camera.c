/* Camera: esp_video V4L2 capture (OV5647 over MIPI-CSI on the Nano) and hardware JPEG, served as
 * single snapshots over HTTP. Ported from the legacy camera_video_service.c; the ring-LED side
 * effect of a snapshot is gone. Video never goes over MQTT or zenoh. */
#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include "esp_cache.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_private/esp_cache_private.h"
#include "esp_video_device.h"
#include "esp_video_isp_ioctl.h"
#include "example_video_common.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "linux/videodev2.h"

#include "esp_http_server.h"
#include "bsp/bsp.h"
#include "hh/json.h"

static const char *TAG = "bsp_camera";

#define BUFFER_COUNT         CONFIG_EXAMPLE_CAMERA_VIDEO_BUFFER_NUMBER
#define CAPTURE_LOCK_TIMEOUT 250
#define DQBUF_TIMEOUT_MS     1200
#define DQBUF_RETRY_MS       20
#define AE_SETTLE_MS         4000

typedef struct
{
    int fd;
    example_encoder_handle_t encoder;
    uint8_t *jpeg_out;
    uint32_t jpeg_out_size;
    uint8_t *buffer[BUFFER_COUNT];
    uint32_t buffer_size;
    uint32_t buffer_memory;
    size_t buffer_alignment;
    uint32_t width, height, pixel_format, frame_rate;
    SemaphoreHandle_t enc_lock;
    SemaphoreHandle_t capture_lock;
} camera_t;

static camera_t s_cam = {.fd = -1};
static bool s_video_init_done;
static bool s_ready;
static bool s_suspended;
static char s_last_error[64] = "not_started";
static uint32_t s_ok, s_errors;

static void set_error(const char *msg, esp_err_t err)
{
    if (err == ESP_OK)
    {
        snprintf(s_last_error, sizeof(s_last_error), "%s", msg);
    }
    else
    {
        snprintf(s_last_error, sizeof(s_last_error), "%s:%s", msg, esp_err_to_name(err));
    }
}

/* Warning and error log lines from camera start-up, returned with the /snapshot.jpg 503 reply: the
 * serial log cannot be read once the board is in the bottle. */
static char s_init_log[1024];
static size_t s_init_log_len;
static vprintf_like_t s_prev_vprintf;
static portMUX_TYPE s_init_log_mux = portMUX_INITIALIZER_UNLOCKED;

static int init_log_vprintf(const char *fmt, va_list args)
{
    const char *p = fmt;
    if (*p == '\033') /* colour prefix */
    {
        p = strchr(p, 'm');
        p = p ? p + 1 : fmt;
    }
    if ((p[0] == 'E' || p[0] == 'W') && p[1] == ' ' && p[2] == '(')
    {
        char line[160];
        va_list copy;
        va_copy(copy, args);
        int n = vsnprintf(line, sizeof(line), p, copy);
        va_end(copy);
        if (n > 0)
        {
            size_t len = (size_t)n < sizeof(line) ? (size_t)n : sizeof(line) - 1;
            portENTER_CRITICAL(&s_init_log_mux);
            if (len > sizeof(s_init_log) - 1 - s_init_log_len)
            {
                len = sizeof(s_init_log) - 1 - s_init_log_len;
            }
            memcpy(s_init_log + s_init_log_len, line, len);
            s_init_log_len += len;
            portEXIT_CRITICAL(&s_init_log_mux);
        }
    }
    return s_prev_vprintf(fmt, args);
}

static esp_err_t sync_buffer(uint32_t index, uint32_t flags)
{
    if (s_cam.buffer_memory != V4L2_MEMORY_USERPTR)
    {
        return ESP_OK;
    }
    uintptr_t start = (uintptr_t)s_cam.buffer[index];
    size_t align = s_cam.buffer_alignment ? s_cam.buffer_alignment : 64;
    uintptr_t astart = start & ~((uintptr_t)align - 1);
    size_t asize = (size_t)(start + s_cam.buffer_size - astart);
    asize = (asize + align - 1) & ~(align - 1);
    return esp_cache_msync((void *)astart, asize, flags);
}

static void requeue(struct v4l2_buffer *buf)
{
    if (buf->index >= BUFFER_COUNT)
    {
        return;
    }
    if (s_cam.buffer_memory == V4L2_MEMORY_USERPTR)
    {
        (void)sync_buffer(buf->index, ESP_CACHE_MSYNC_FLAG_DIR_C2M);
        buf->m.userptr = (unsigned long)s_cam.buffer[buf->index];
        buf->length = s_cam.buffer_size;
    }
    (void)ioctl(s_cam.fd, VIDIOC_QBUF, buf);
}

static esp_err_t capture_jpeg(httpd_req_t *req)
{
    esp_err_t ret = ESP_OK;
    struct v4l2_buffer buf = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = s_cam.buffer_memory};
    uint32_t jpeg_size = 0;
    bool locked = false;
    bool have_frame = false;

    ESP_GOTO_ON_FALSE(s_ready && s_cam.fd >= 0, ESP_ERR_INVALID_STATE, fail, TAG,
                      "camera not ready");
    ESP_GOTO_ON_FALSE(xSemaphoreTake(s_cam.capture_lock, pdMS_TO_TICKS(CAPTURE_LOCK_TIMEOUT)) ==
                          pdPASS,
                      ESP_ERR_TIMEOUT, fail, TAG, "capture busy");
    locked = true;

    /* The driver stops filling buffers nobody collects, so the ones waiting date from the previous
     * request. Hand them back and take the next frame instead. */
    for (int i = 0; i < BUFFER_COUNT && ioctl(s_cam.fd, VIDIOC_DQBUF, &buf) == 0; i++)
    {
        requeue(&buf);
    }

    TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(DQBUF_TIMEOUT_MS);
    do
    {
        if (ioctl(s_cam.fd, VIDIOC_DQBUF, &buf) == 0)
        {
            have_frame = true;
            break;
        }
        if (errno != EAGAIN && errno != EWOULDBLOCK)
        {
            ESP_GOTO_ON_FALSE(false, ESP_FAIL, fail, TAG, "dqbuf errno=%d", errno);
        }
        vTaskDelay(pdMS_TO_TICKS(DQBUF_RETRY_MS));
    } while (xTaskGetTickCount() < deadline);
    ESP_GOTO_ON_FALSE(have_frame, ESP_ERR_TIMEOUT, fail, TAG, "no frame");
    ESP_GOTO_ON_FALSE(buf.flags & V4L2_BUF_FLAG_DONE, ESP_ERR_INVALID_RESPONSE, requeue, TAG,
                      "frame not done");
    ESP_GOTO_ON_ERROR(sync_buffer(buf.index, ESP_CACHE_MSYNC_FLAG_DIR_M2C), requeue, TAG,
                      "sync m2c");

    httpd_resp_set_type(req, "image/jpeg");
    if (s_cam.pixel_format == V4L2_PIX_FMT_JPEG)
    {
        ESP_GOTO_ON_ERROR(
            httpd_resp_send(req, (char *)s_cam.buffer[buf.index], (ssize_t)buf.bytesused), requeue,
            TAG, "send");
    }
    else
    {
        ESP_GOTO_ON_FALSE(xSemaphoreTake(s_cam.enc_lock, pdMS_TO_TICKS(2000)) == pdPASS,
                          ESP_ERR_TIMEOUT, requeue, TAG, "encoder busy");
        ret = example_encoder_process(s_cam.encoder, s_cam.buffer[buf.index], s_cam.buffer_size,
                                      s_cam.jpeg_out, s_cam.jpeg_out_size, &jpeg_size);
        xSemaphoreGive(s_cam.enc_lock);
        ESP_GOTO_ON_ERROR(ret, requeue, TAG, "encode");
        ESP_GOTO_ON_ERROR(httpd_resp_send(req, (char *)s_cam.jpeg_out, (ssize_t)jpeg_size), requeue,
                          TAG, "send jpeg");
    }

requeue:
    requeue(&buf);
fail:
    if (ret != ESP_OK)
    {
        set_error("capture_failed", ret);
        s_errors++;
    }
    else
    {
        s_ok++;
        set_error("ok", ESP_OK);
    }
    if (locked)
    {
        xSemaphoreGive(s_cam.capture_lock);
    }
    return ret;
}

static esp_err_t h_snapshot(httpd_req_t *req)
{
    if (capture_jpeg(req) != ESP_OK)
    {
        httpd_resp_set_status(req, "503 Service Unavailable");
        httpd_resp_set_type(req, "text/plain");
        if (s_ready)
        {
            httpd_resp_sendstr(req, s_last_error);
        }
        else
        {
            httpd_resp_sendstr_chunk(req, s_last_error);
            httpd_resp_sendstr_chunk(req, "\n");
            httpd_resp_sendstr_chunk(req, s_init_log);
            httpd_resp_sendstr_chunk(req, NULL);
        }
    }
    return ESP_OK;
}

static esp_err_t h_focus(httpd_req_t *req)
{
    static const char html[] =
        "<!doctype html><html><head><meta name=\"viewport\" "
        "content=\"width=device-width,initial-scale=1\">"
        "<title>Hotel Camera "
        "Focus</title><style>body{margin:0;background:#111;color:#eee;font-family:sans-serif}"
        "main{max-width:1100px;margin:auto;padding:14px}img{width:100%;background:#000}.score{font-"
        "size:28px;font-weight:700}"
        "</style></head><body><main><div class=\"score\">Sharpness: <span id=\"s\">--</span></div>"
        "<img id=\"v\"><canvas id=\"c\" width=\"320\" height=\"320\" "
        "style=\"display:none\"></canvas>"
        "<script>const "
        "img=document.getElementById('v'),c=document.getElementById('c'),x=c.getContext('2d'),s="
        "document.getElementById('s');"
        "let busy=false;function "
        "load(){if(busy)return;busy=true;img.src='/snapshot.jpg?t='+Date.now();}"
        "img.onload=()=>{busy=false;tick();setTimeout(load,400)};img.onerror=()=>{busy=false;"
        "setTimeout(load,1000)};"
        "function tick(){try{x.drawImage(img,0,0,c.width,c.height);const "
        "d=x.getImageData(0,0,c.width,c.height).data;"
        "let sum=0,n=0,w=c.width;for(let y=1;y<c.height-1;y+=2){for(let q=4;q<(w-1)*4;q+=8){let "
        "i=y*w*4+q;"
        "let a=(d[i]+d[i+1]+d[i+2]),b=(d[i+4]+d[i+5]+d[i+6]),e=(d[i+w*4]+d[i+w*4+1]+d[i+w*4+2]);"
        "sum+=Math.abs(a-b)+Math.abs(a-e);n++;}}s.textContent=Math.round(sum/"
        "Math.max(1,n));}catch(e){}}"
        "load();</script></main></body></html>";
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, html, HTTPD_RESP_USE_STRLEN);
}

/* Live tuning, not stored: /camtune?r=<gain*1000>&b=<gain*1000>&ae=<2..235>
 */
static esp_err_t h_camtune(httpd_req_t *req)
{
    static int isp_fd = -1;
    char q[96] = "", v[16], out[160];
    int n = 0;
    (void)httpd_req_get_url_query_str(req, q, sizeof(q));
    if (isp_fd < 0)
    {
        isp_fd = open(ESP_VIDEO_ISP1_DEVICE_NAME, O_RDWR);
    }
    static const struct
    {
        const char *key;
        uint32_t cid;
        bool isp;
    } k[] = {{"r", V4L2_CID_RED_BALANCE, true},
             {"b", V4L2_CID_BLUE_BALANCE, true},
             {"ae", V4L2_CID_EXPOSURE, false}};
    for (size_t i = 0; i < 3; i++)
    {
        if (httpd_query_key_value(q, k[i].key, v, sizeof(v)) != ESP_OK)
        {
            continue;
        }
        struct v4l2_ext_control c = {.id = k[i].cid, .value = atoi(v)};
        struct v4l2_ext_controls cs = {
            .ctrl_class = V4L2_CTRL_CLASS_USER, .count = 1, .controls = &c};
        int rc = ioctl(k[i].isp ? isp_fd : s_cam.fd, VIDIOC_S_EXT_CTRLS, &cs);
        n += snprintf(out + n, sizeof(out) - (size_t)n, "%s=%d rc=%d errno=%d\n", k[i].key,
                      (int)c.value, rc, rc ? errno : 0);
    }
    out[n] = '\0';
    httpd_resp_set_type(req, "text/plain");
    return httpd_resp_sendstr(req, n ? out : "nothing set\n");
}

/* The stock OV5647 tuning has no white balance. The ring is the only light in the bottle, so fixed
 * gains are enough: steel read neutral under the ring's white LEDs with these (bench, 2026-12-17).
 */
#define WB_RED_GAIN_X1000  840
#define WB_BLUE_GAIN_X1000 1300

static void set_white_balance(void)
{
    int fd = open(ESP_VIDEO_ISP1_DEVICE_NAME, O_RDWR);
    struct v4l2_ext_control c[2] = {{.id = V4L2_CID_RED_BALANCE, .value = WB_RED_GAIN_X1000},
                                    {.id = V4L2_CID_BLUE_BALANCE, .value = WB_BLUE_GAIN_X1000}};
    for (int i = 0; i < 2; i++)
    {
        struct v4l2_ext_controls cs = {
            .ctrl_class = V4L2_CTRL_CLASS_USER, .count = 1, .controls = &c[i]};
        if (fd < 0 || ioctl(fd, VIDIOC_S_EXT_CTRLS, &cs) != 0)
        {
            ESP_LOGW(TAG, "white balance not set (errno %d)", errno);
        }
    }
    if (fd >= 0)
    {
        close(fd);
    }
}

/* The sensor's default target (80) drives its gain up under the dim ring: clipped, noisy frames. */
static void set_exposure_target(void)
{
    struct v4l2_ext_control c = {.id = V4L2_CID_EXPOSURE,
                                 .value = bsp_config()->cfg.camera.ae_target};
    struct v4l2_ext_controls cs = {.ctrl_class = V4L2_CTRL_CLASS_USER, .count = 1, .controls = &c};
    if (ioctl(s_cam.fd, VIDIOC_S_EXT_CTRLS, &cs) != 0)
    {
        ESP_LOGW(TAG, "exposure target not set (errno %d)", errno);
    }
}

static esp_err_t init_device(void)
{
    esp_err_t ret;
    struct v4l2_format format = {0};
    struct v4l2_requestbuffers req = {0};
    struct v4l2_streamparm parm = {0};
    struct v4l2_buffer buf = {0};
    const int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;

    s_cam.fd = open(EXAMPLE_CAM_DEV_PATH, O_RDWR | O_NONBLOCK);
    ESP_GOTO_ON_FALSE(s_cam.fd >= 0, ESP_FAIL, fail, TAG, "open %s", EXAMPLE_CAM_DEV_PATH);

    format.type = (uint32_t)type;
    ESP_GOTO_ON_ERROR(ioctl(s_cam.fd, VIDIOC_G_FMT, &format), fail, TAG, "g_fmt");
    if (format.fmt.pix.pixelformat != V4L2_PIX_FMT_RGB565 &&
        format.fmt.pix.pixelformat != V4L2_PIX_FMT_JPEG)
    {
        format.fmt.pix.pixelformat = V4L2_PIX_FMT_RGB565;
        ESP_GOTO_ON_ERROR(ioctl(s_cam.fd, VIDIOC_S_FMT, &format), fail, TAG, "s_fmt rgb565");
        ESP_GOTO_ON_ERROR(ioctl(s_cam.fd, VIDIOC_G_FMT, &format), fail, TAG, "g_fmt 2");
    }
    s_cam.width = format.fmt.pix.width;
    s_cam.height = format.fmt.pix.height;
    s_cam.pixel_format = format.fmt.pix.pixelformat;

    parm.type = (uint32_t)type;
    if (ioctl(s_cam.fd, VIDIOC_G_PARM, &parm) == 0 && parm.parm.capture.timeperframe.numerator != 0)
    {
        s_cam.frame_rate =
            parm.parm.capture.timeperframe.denominator / parm.parm.capture.timeperframe.numerator;
    }

    req.count = BUFFER_COUNT;
    req.type = (uint32_t)type;
    req.memory = V4L2_MEMORY_USERPTR;
    ESP_GOTO_ON_ERROR(ioctl(s_cam.fd, VIDIOC_REQBUFS, &req), fail, TAG, "reqbufs");
    ESP_GOTO_ON_FALSE(req.count == BUFFER_COUNT, ESP_ERR_NO_MEM, fail, TAG, "got %u buffers",
                      req.count);
    s_cam.buffer_memory = req.memory;

    for (uint32_t i = 0; i < BUFFER_COUNT; i++)
    {
        memset(&buf, 0, sizeof(buf));
        buf.type = (uint32_t)type;
        buf.memory = s_cam.buffer_memory;
        buf.index = i;
        ESP_GOTO_ON_ERROR(ioctl(s_cam.fd, VIDIOC_QUERYBUF, &buf), fail, TAG, "querybuf");
        if (i == 0)
        {
            s_cam.buffer_size = buf.length;
            ESP_GOTO_ON_ERROR(esp_cache_get_alignment(MALLOC_CAP_SPIRAM, &s_cam.buffer_alignment),
                              fail, TAG, "alignment");
        }
        s_cam.buffer[i] =
            heap_caps_aligned_calloc(s_cam.buffer_alignment, 1, buf.length, MALLOC_CAP_SPIRAM);
        ESP_GOTO_ON_FALSE(s_cam.buffer[i], ESP_ERR_NO_MEM, fail, TAG, "buffer alloc");
        ESP_GOTO_ON_ERROR(sync_buffer(i, ESP_CACHE_MSYNC_FLAG_DIR_C2M), fail, TAG, "sync c2m");
        buf.m.userptr = (unsigned long)s_cam.buffer[i];
        buf.length = s_cam.buffer_size;
        ESP_GOTO_ON_ERROR(ioctl(s_cam.fd, VIDIOC_QBUF, &buf), fail, TAG, "qbuf");
    }

    example_encoder_config_t enc = {
        .width = s_cam.width,
        .height = s_cam.height,
        .pixel_format = s_cam.pixel_format,
        .quality = bsp_config()->cfg.camera.jpeg_quality,
    };
    ESP_GOTO_ON_ERROR(example_encoder_init(&enc, &s_cam.encoder), fail, TAG, "encoder init");
    ESP_GOTO_ON_ERROR(
        example_encoder_alloc_output_buffer(s_cam.encoder, &s_cam.jpeg_out, &s_cam.jpeg_out_size),
        fail, TAG, "encoder buffer");
    s_cam.enc_lock = xSemaphoreCreateMutex();
    s_cam.capture_lock = xSemaphoreCreateMutex();
    ESP_GOTO_ON_FALSE(s_cam.enc_lock && s_cam.capture_lock, ESP_ERR_NO_MEM, fail, TAG, "locks");
    /* Before STREAMON: the gains are then applied once as the ISP starts. Setting them on a running
     * ISP fails on chip revision 3.x when two updates land in the same frame. */
    set_white_balance();
    ESP_GOTO_ON_ERROR(ioctl(s_cam.fd, VIDIOC_STREAMON, &type), fail, TAG, "streamon");

    s_ready = true;
    set_error("ok", ESP_OK);
    ESP_LOGI(TAG, "ready %" PRIu32 "x%" PRIu32 " fmt=%" PRIu32 " buffer=%" PRIu32, s_cam.width,
             s_cam.height, s_cam.pixel_format, s_cam.buffer_size);
    return ESP_OK;
fail:
    set_error("init_failed", ret);
    ESP_LOGE(TAG, "init failed: %s", s_last_error);
    return ret;
}

void bsp_camera_pre_net_init(void)
{
    if (!bsp_config()->cfg.camera.enabled || s_video_init_done)
    {
        return;
    }
    esp_err_t ret = example_video_init();
    if (ret == ESP_OK)
    {
        s_video_init_done = true;
        set_error("video_init_ok", ESP_OK);
    }
    else
    {
        set_error("video_init_failed", ret);
        ESP_LOGE(TAG, "video init failed: %s", esp_err_to_name(ret));
    }
}

static void camera_start_task(void *arg)
{
    (void)arg;
    static const httpd_uri_t uris[] = {
        {.uri = "/snapshot.jpg", .method = HTTP_GET, .handler = h_snapshot},
        {.uri = "/focus", .method = HTTP_GET, .handler = h_focus},
        {.uri = "/camtune", .method = HTTP_GET, .handler = h_camtune},
    };
    if (s_video_init_done)
    {
        s_prev_vprintf = esp_log_set_vprintf(init_log_vprintf);
        (void)init_device();
        (void)esp_log_set_vprintf(s_prev_vprintf);
    }
    for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); i++)
    {
        (void)bsp_http_register_uri(&uris[i]);
    }
    if (s_ready)
    {
        /* Colour settles at the sensor's default target first: lowering it straight after start
         * left a green cast on the bottle board, 80 for 4 s and then 10 did not (2026-12-17). */
        vTaskDelay(pdMS_TO_TICKS(AE_SETTLE_MS));
        set_exposure_target();
    }
    vTaskDelete(NULL);
}

void bsp_camera_start(void)
{
    if (!bsp_config()->cfg.camera.enabled)
    {
        return;
    }
    xTaskCreate(camera_start_task, "camera_start", 8192, NULL, 5, NULL);
}

/* The stream is stopped while an update writes flash: on the bottle board (chip revision 3.x) the
 * running firmware panicked mid-download in two of three updates with the camera streaming. */
void bsp_camera_suspend(void)
{
    const int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (!s_ready)
    {
        return;
    }
    (void)xSemaphoreTake(s_cam.capture_lock, portMAX_DELAY);
    s_ready = false;
    s_suspended = true;
    (void)ioctl(s_cam.fd, VIDIOC_STREAMOFF, &type);
    set_error("suspended_for_update", ESP_OK);
    xSemaphoreGive(s_cam.capture_lock);
}

void bsp_camera_resume(void)
{
    const int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (!s_suspended)
    {
        return;
    }
    (void)xSemaphoreTake(s_cam.capture_lock, portMAX_DELAY);
    s_suspended = false;
    for (uint32_t i = 0; i < BUFFER_COUNT; i++) /* STREAMOFF handed every buffer back */
    {
        struct v4l2_buffer buf = {
            .type = (uint32_t)type, .memory = s_cam.buffer_memory, .index = i};
        requeue(&buf);
    }
    if (ioctl(s_cam.fd, VIDIOC_STREAMON, &type) == 0)
    {
        set_exposure_target();
        s_ready = true;
        set_error("ok", ESP_OK);
    }
    else
    {
        set_error("resume_failed", ESP_FAIL);
        ESP_LOGE(TAG, "stream not restarted after update (errno %d)", errno);
    }
    xSemaphoreGive(s_cam.capture_lock);
}

void bsp_camera_fill_health(hh_health_t *h)
{
    h->camera.ready = s_ready;
    h->camera.capture_ok = s_ok;
    h->camera.capture_errors = s_errors;
}
