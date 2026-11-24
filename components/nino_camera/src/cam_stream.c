#include "cam_stream.h"

#include <stdbool.h>

#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include "driver/jpeg_encode.h"
#include "esp_cache.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_video_device.h"
#include "esp_video_init.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "linux/videodev2.h"
#include "sdkconfig.h"
#include "sirena_sensors.h"

/* Function EV Board 15-pin CSI: SCCB is GPIO8/GPIO7. The IMX219-200
 * has its own oscillator, and reset/pwdn are not on that connector.
 * The speaker and the other sensors already own this bus, so the
 * camera is added as another device on that handle. */
#define SCCB_PORT 0
#define SCCB_SCL 8
#define SCCB_SDA 7
#define SCCB_HZ 100000

#define CAP_W 1632
#define CAP_H 1232
#define CAP_BUFS 2
#define RING_SLOTS 3
#define JPEG_SLOT_BYTES (512 * 1024)

static const char *TAG = "cam";

static esp_video_init_csi_config_t s_csi;

typedef struct {
    uint8_t *data;
    size_t cap;
    size_t len;
    uint32_t seq;
    int readers;
} slot_t;

static slot_t s_ring[RING_SLOTS];
static int s_latest = -1;
static uint32_t s_seq;
static SemaphoreHandle_t s_mu;
static SemaphoreHandle_t s_frame;
static jpeg_encoder_handle_t s_jpeg;
static uint32_t s_width;
static uint32_t s_height;
static int s_fd = -1;
static uint8_t *s_cap[CAP_BUFS];
static volatile bool s_session_active;
static volatile int s_http_viewers;
static volatile bool s_streaming;
static TaskHandle_t s_cap_task;
static portMUX_TYPE s_viewer_mux = portMUX_INITIALIZER_UNLOCKED;

static bool capture_wanted(void)
{
    return s_session_active || s_http_viewers > 0;
}

static void http_viewer(int delta)
{
    portENTER_CRITICAL(&s_viewer_mux);
    s_http_viewers += delta;
    if (s_http_viewers < 0) {
        s_http_viewers = 0;
    }
    portEXIT_CRITICAL(&s_viewer_mux);
    if (s_cap_task != NULL) {
        xTaskNotifyGive(s_cap_task);
    }
}

static int align16(int v)
{
    return v & ~15;
}

static esp_err_t publish(const uint8_t *jpeg, size_t len)
{
    if (xSemaphoreTake(s_mu, pdMS_TO_TICKS(50)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    int slot = -1;
    for (int n = 0; n < RING_SLOTS; n++) {
        int i = (s_latest + 1 + n) % RING_SLOTS;
        if (s_ring[i].readers == 0 && s_ring[i].data != NULL && len <= s_ring[i].cap) {
            slot = i;
            break;
        }
    }
    if (slot < 0) {
        xSemaphoreGive(s_mu);
        return ESP_ERR_NO_MEM;
    }
    memcpy(s_ring[slot].data, jpeg, len);
    s_ring[slot].len = len;
    s_ring[slot].seq = ++s_seq;
    s_latest = slot;
    xSemaphoreGive(s_mu);
    xSemaphoreGive(s_frame);
    return ESP_OK;
}

/** Copy the newest JPEG. *seq is the caller's last sequence; returns
 *  ESP_ERR_NOT_FOUND when nothing newer is waiting. */
static esp_err_t copy_latest(uint8_t *dst, size_t dst_cap, size_t *out_len, uint32_t *seq)
{
    if (s_mu == NULL || xSemaphoreTake(s_mu, pdMS_TO_TICKS(200)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    if (s_latest < 0 || s_ring[s_latest].seq == *seq) {
        xSemaphoreGive(s_mu);
        return ESP_ERR_NOT_FOUND;
    }
    size_t n = s_ring[s_latest].len;
    if (n > dst_cap) {
        xSemaphoreGive(s_mu);
        return ESP_ERR_NO_MEM;
    }
    memcpy(dst, s_ring[s_latest].data, n);
    *seq = s_ring[s_latest].seq;
    *out_len = n;
    xSemaphoreGive(s_mu);
    return ESP_OK;
}

bool cam_stream_copy_latest(uint8_t *dst, size_t dst_cap, size_t *out_len, uint32_t *out_seq)
{
    if (dst == NULL || out_len == NULL || out_seq == NULL) {
        return false;
    }
    return copy_latest(dst, dst_cap, out_len, out_seq) == ESP_OK;
}

void cam_stream_set_session_active(bool active)
{
    if (s_cap_task == NULL) {
        if (active) {
            ESP_LOGW(TAG, "Camera session on requested, capture is not running");
        }
        s_session_active = false;
        return;
    }
    if (s_session_active == active) {
        return;
    }
    s_session_active = active;
    xTaskNotifyGive(s_cap_task);
    ESP_LOGI(TAG, "Camera session %s", active ? "on" : "off");
}

bool cam_stream_session_is_active(void)
{
    return s_session_active;
}

bool cam_stream_is_streaming(void)
{
    return s_streaming;
}

static bool stream_on(void)
{
    for (int i = 0; i < CAP_BUFS; i++) {
        struct v4l2_buffer buf = {
            .type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
            .memory = V4L2_MEMORY_MMAP,
            .index = (uint32_t)i,
        };
        if (ioctl(s_fd, VIDIOC_QBUF, &buf) != 0) {
            ESP_LOGE(TAG, "QBUF %d failed errno=%d", i, errno);
            int off = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            ioctl(s_fd, VIDIOC_STREAMOFF, &off);
            return false;
        }
    }
    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (ioctl(s_fd, VIDIOC_STREAMON, &type) != 0) {
        ESP_LOGE(TAG, "STREAMON failed errno=%d", errno);
        ioctl(s_fd, VIDIOC_STREAMOFF, &type);
        return false;
    }
    s_streaming = true;
    ESP_LOGI(TAG, "CSI streaming");
    return true;
}

static void stream_off(void)
{
    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (ioctl(s_fd, VIDIOC_STREAMOFF, &type) != 0) {
        ESP_LOGW(TAG, "STREAMOFF errno=%d", errno);
    }
    s_streaming = false;
    if (s_mu != NULL && xSemaphoreTake(s_mu, pdMS_TO_TICKS(50)) == pdTRUE) {
        s_latest = -1;
        xSemaphoreGive(s_mu);
    }
    ESP_LOGI(TAG, "CSI stopped");
}

static void capture_task(void *arg)
{
    (void)arg;
    const int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    jpeg_encode_cfg_t enc = {
        .src_type = JPEG_ENCODE_IN_FORMAT_RGB888,
        .sub_sample = JPEG_DOWN_SAMPLING_YUV422,
        .image_quality = CONFIG_EXAMPLE_JPEG_QUALITY,
        .width = s_width,
        .height = s_height,
    };
    size_t scratch_cap = 0;
    jpeg_encode_memory_alloc_cfg_t out_cfg = {.buffer_direction = JPEG_DEC_ALLOC_OUTPUT_BUFFER};
    uint8_t *scratch = jpeg_alloc_encoder_mem(JPEG_SLOT_BYTES, &out_cfg, &scratch_cap);
    if (scratch == NULL) {
        ESP_LOGE(TAG, "jpeg scratch alloc failed");
        vTaskDelete(NULL);
        return;
    }

    uint32_t frames = 0;
    int64_t t0 = esp_timer_get_time();
    bool on = false;
    ESP_LOGI(TAG, "CSI idle until a viewer");
    while (1) {
        if (!capture_wanted()) {
            if (on) {
                stream_off();
                on = false;
            }
            (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(500));
            continue;
        }
        if (!on) {
            if (!stream_on()) {
                vTaskDelay(pdMS_TO_TICKS(200));
                continue;
            }
            on = true;
            frames = 0;
            t0 = esp_timer_get_time();
        }
        struct v4l2_buffer buf = {.type = type, .memory = V4L2_MEMORY_MMAP};
        if (ioctl(s_fd, VIDIOC_DQBUF, &buf) != 0) {
            ESP_LOGE(TAG, "DQBUF failed");
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        if ((buf.flags & V4L2_BUF_FLAG_DONE) && buf.index < CAP_BUFS) {
            uint8_t *raw = s_cap[buf.index];
            esp_cache_msync(raw, buf.bytesused, ESP_CACHE_MSYNC_FLAG_DIR_M2C | ESP_CACHE_MSYNC_FLAG_INVALIDATE);
            uint32_t jpg_len = 0;
            esp_err_t err = jpeg_encoder_process(s_jpeg, &enc, raw, buf.bytesused, scratch, scratch_cap, &jpg_len);
            if (err == ESP_OK && jpg_len > 0) {
                publish(scratch, jpg_len);
                frames++;
                int64_t now = esp_timer_get_time();
                if (now - t0 >= 5000000) {
                    ESP_LOGI(TAG, "%.1f fps, last jpeg %u bytes, ring seq %u",
                             frames * 1e6 / (double)(now - t0), (unsigned)jpg_len, (unsigned)s_seq);
                    frames = 0;
                    t0 = now;
                }
            } else {
                ESP_LOGW(TAG, "jpeg encode %s", esp_err_to_name(err));
            }
        }
        if (ioctl(s_fd, VIDIOC_QBUF, &buf) != 0) {
            ESP_LOGE(TAG, "QBUF recycle failed");
        }
    }
}

static void fill_csi_config(void)
{
    memset(&s_csi, 0, sizeof(s_csi));
    s_csi.reset_pin = -1;
    s_csi.pwdn_pin = -1;
    s_csi.sccb_config.freq = SCCB_HZ;

    i2c_master_bus_handle_t bus = sirena_sensors_bus();
    if (bus != NULL) {
        s_csi.sccb_config.init_sccb = false;
        s_csi.sccb_config.i2c_handle = bus;
    } else {
        s_csi.sccb_config.init_sccb = true;
        s_csi.sccb_config.i2c_config.port = SCCB_PORT;
        s_csi.sccb_config.i2c_config.scl_pin = SCCB_SCL;
        s_csi.sccb_config.i2c_config.sda_pin = SCCB_SDA;
    }
}

esp_err_t cam_stream_start(void)
{
    fill_csi_config();
    const esp_video_init_config_t cfg = {.csi = &s_csi};

    /* The sensor shares the bus with the codec. A reset while it was
       streaming leaves the first chip-id read unanswered. */
    s_fd = -1;
    for (int attempt = 0; attempt < 5; attempt++) {
        if (attempt > 0) {
            i2c_master_bus_handle_t bus = sirena_sensors_bus();
            if (bus != NULL) {
                i2c_master_bus_reset(bus);
            }
            vTaskDelay(pdMS_TO_TICKS(200));
            ESP_LOGW(TAG, "camera probe retry %d", attempt + 1);
        }
        if (esp_video_init(&cfg) != ESP_OK) {
            continue;
        }
        s_fd = open(ESP_VIDEO_MIPI_CSI_DEVICE_NAME, O_RDWR);
        if (s_fd >= 0) {
            break;
        }
        ESP_LOGW(TAG, "camera sensor did not answer");
    }
    ESP_RETURN_ON_FALSE(s_fd >= 0, ESP_FAIL, TAG, "open /dev/video0");

    struct v4l2_format fmt = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE};
    fmt.fmt.pix.width = CAP_W;
    fmt.fmt.pix.height = CAP_H;
    fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_RGB24;
    if (ioctl(s_fd, VIDIOC_S_FMT, &fmt) != 0) {
        ESP_LOGW(TAG, "S_FMT RGB888 %dx%d failed, using sensor default", CAP_W, CAP_H);
        ESP_RETURN_ON_FALSE(ioctl(s_fd, VIDIOC_G_FMT, &fmt) == 0, ESP_FAIL, TAG, "G_FMT");
    }
    s_width = align16((int)fmt.fmt.pix.width);
    s_height = align16((int)fmt.fmt.pix.height);
    if (s_width != fmt.fmt.pix.width || s_height != fmt.fmt.pix.height) {
        fmt.fmt.pix.width = s_width;
        fmt.fmt.pix.height = s_height;
        ioctl(s_fd, VIDIOC_S_FMT, &fmt);
        s_width = fmt.fmt.pix.width;
        s_height = fmt.fmt.pix.height;
    }
    ESP_LOGI(TAG, "capture %" PRIu32 "x%" PRIu32 " fourcc %c%c%c%c, %u bytes",
             s_width, s_height,
             (char)(fmt.fmt.pix.pixelformat & 0xff),
             (char)((fmt.fmt.pix.pixelformat >> 8) & 0xff),
             (char)((fmt.fmt.pix.pixelformat >> 16) & 0xff),
             (char)((fmt.fmt.pix.pixelformat >> 24) & 0xff),
             (unsigned)fmt.fmt.pix.sizeimage);
    ESP_RETURN_ON_FALSE(fmt.fmt.pix.pixelformat == V4L2_PIX_FMT_RGB24, ESP_ERR_NOT_SUPPORTED, TAG,
                        "need RGB888 from the ISP");

    struct v4l2_requestbuffers req = {
        .count = CAP_BUFS,
        .type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
        .memory = V4L2_MEMORY_MMAP,
    };
    ESP_RETURN_ON_FALSE(ioctl(s_fd, VIDIOC_REQBUFS, &req) == 0, ESP_FAIL, TAG, "REQBUFS");

    for (int i = 0; i < CAP_BUFS; i++) {
        struct v4l2_buffer buf = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP, .index = i};
        ESP_RETURN_ON_FALSE(ioctl(s_fd, VIDIOC_QUERYBUF, &buf) == 0, ESP_FAIL, TAG, "QUERYBUF");
        s_cap[i] = mmap(NULL, buf.length, PROT_READ | PROT_WRITE, MAP_SHARED, s_fd, buf.m.offset);
        ESP_RETURN_ON_FALSE(s_cap[i] != MAP_FAILED, ESP_FAIL, TAG, "mmap");
    }

    jpeg_encode_engine_cfg_t eng = {.timeout_ms = 200};
    ESP_RETURN_ON_ERROR(jpeg_new_encoder_engine(&eng, &s_jpeg), TAG, "jpeg engine");

    s_mu = xSemaphoreCreateMutex();
    s_frame = xSemaphoreCreateCounting(RING_SLOTS, 0);
    ESP_RETURN_ON_FALSE(s_mu && s_frame, ESP_ERR_NO_MEM, TAG, "sync");

    jpeg_encode_memory_alloc_cfg_t mem = {.buffer_direction = JPEG_DEC_ALLOC_OUTPUT_BUFFER};
    for (int i = 0; i < RING_SLOTS; i++) {
        s_ring[i].data = jpeg_alloc_encoder_mem(JPEG_SLOT_BYTES, &mem, &s_ring[i].cap);
        ESP_RETURN_ON_FALSE(s_ring[i].data != NULL, ESP_ERR_NO_MEM, TAG, "ring slot");
    }

    BaseType_t ok = xTaskCreatePinnedToCore(capture_task, "imx219", 8192, NULL, 6, &s_cap_task, 1);
    ESP_RETURN_ON_FALSE(ok == pdPASS, ESP_ERR_NO_MEM, TAG, "task");
    ESP_LOGI(TAG, "capture and JPEG on core 1, %d-slot ring", RING_SLOTS);
    return ESP_OK;
}

static const char INDEX_HTML[] =
    "<!doctype html><html><head><meta charset=utf-8>"
    "<meta name=viewport content=\"width=device-width,initial-scale=1\">"
    "<title>IMX219</title>"
    "<style>html,body{margin:0;height:100%;background:#000;"
    "display:flex;align-items:center;justify-content:center}"
    ".v{width:min(100vw,100vh);aspect-ratio:1;border-radius:50%;overflow:hidden;position:relative}"
    "img{position:absolute;height:100%;width:auto;max-width:none;left:50%;top:0;transform:translateX(-50%)}</style>"
    "</head><body><div class=v><img src=/stream alt=stream></div></body></html>";

static esp_err_t index_get(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, INDEX_HTML, sizeof(INDEX_HTML) - 1);
}

static esp_err_t jpg_get(httpd_req_t *req)
{
    static uint8_t *buf;
    static size_t cap;
    if (buf == NULL) {
        buf = heap_caps_malloc(JPEG_SLOT_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        cap = buf ? JPEG_SLOT_BYTES : 0;
    }
    if (buf == NULL) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no mem");
        return ESP_FAIL;
    }
    http_viewer(1);
    uint32_t seq = 0;
    size_t len = 0;
    if (s_frame != NULL && xSemaphoreTake(s_frame, pdMS_TO_TICKS(3000)) == pdTRUE) {
        /* drain extra gives so a slow client does not pile up */
        while (xSemaphoreTake(s_frame, 0) == pdTRUE) {
        }
    }
    esp_err_t err = copy_latest(buf, cap, &len, &seq);
    http_viewer(-1);
    if (err != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no frame");
        return ESP_FAIL;
    }
    httpd_resp_set_type(req, "image/jpeg");
    return httpd_resp_send(req, (const char *)buf, len);
}

static esp_err_t stream_get(httpd_req_t *req)
{
    static const char *boundary = "imx219";
    char hdr[96];
    uint8_t *buf = heap_caps_malloc(JPEG_SLOT_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (buf == NULL || s_frame == NULL) {
        heap_caps_free(buf);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no mem");
        return ESP_FAIL;
    }
    snprintf(hdr, sizeof(hdr), "multipart/x-mixed-replace; boundary=%s", boundary);
    httpd_resp_set_type(req, hdr);
    http_viewer(1);

    uint32_t seq = 0;
    esp_err_t ret = ESP_OK;
    while (ret == ESP_OK) {
        if (xSemaphoreTake(s_frame, pdMS_TO_TICKS(2000)) != pdTRUE) {
            continue;
        }
        while (xSemaphoreTake(s_frame, 0) == pdTRUE) {
        }
        size_t len = 0;
        if (copy_latest(buf, JPEG_SLOT_BYTES, &len, &seq) != ESP_OK) {
            continue;
        }
        char part[80];
        int n = snprintf(part, sizeof(part), "--%s\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
                         boundary, (unsigned)len);
        if (httpd_resp_send_chunk(req, part, n) != ESP_OK) {
            break;
        }
        if (httpd_resp_send_chunk(req, (const char *)buf, len) != ESP_OK) {
            break;
        }
        if (httpd_resp_send_chunk(req, "\r\n", 2) != ESP_OK) {
            break;
        }
    }
    http_viewer(-1);
    heap_caps_free(buf);
    return ret;
}

static esp_err_t register_route(void *server, const httpd_uri_t *route)
{
    esp_err_t err = httpd_register_uri_handler(server, route);
    if (err == ESP_ERR_HTTPD_HANDLER_EXISTS) {
        httpd_unregister_uri_handler(server, route->uri, route->method);
        err = httpd_register_uri_handler(server, route);
    }
    return err;
}

static void format_ip(char *ip, size_t n)
{
    snprintf(ip, n, "0.0.0.0");
    esp_netif_t *netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    esp_netif_ip_info_t info;
    if (netif != NULL && esp_netif_get_ip_info(netif, &info) == ESP_OK && info.ip.addr != 0) {
        esp_ip4addr_ntoa(&info.ip, ip, n);
    }
}

esp_err_t cam_http_attach(void *server)
{
    if (server == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    const httpd_uri_t index = {.uri = "/", .method = HTTP_GET, .handler = index_get};
    const httpd_uri_t jpg = {.uri = "/jpg", .method = HTTP_GET, .handler = jpg_get};
    const httpd_uri_t snapshot = {.uri = "/snapshot.jpg", .method = HTTP_GET, .handler = jpg_get};
    const httpd_uri_t stream = {.uri = "/stream", .method = HTTP_GET, .handler = stream_get};
    /* Stream first. GET / may already be the status JSON; a failure there
       must not leave /stream unregistered. */
    ESP_RETURN_ON_ERROR(register_route(server, &stream), TAG, "httpd /stream");
    ESP_RETURN_ON_ERROR(register_route(server, &jpg), TAG, "httpd /jpg");
    ESP_RETURN_ON_ERROR(register_route(server, &snapshot), TAG, "httpd /snapshot.jpg");
    ESP_RETURN_ON_ERROR(register_route(server, &index), TAG, "httpd /");

    char ip[16];
    format_ip(ip, sizeof(ip));
    ESP_LOGI(TAG, "HTTP and stream on core 0, http://%s/  (sta)", ip);
    return ESP_OK;
}
