/*
 * Wi-Fi camera on the Waveshare ESP32-P4-WIFI6: OV5647 on MIPI-CSI, JPEG from the P4
 * hardware encoder, MJPEG over HTTP through the on-board ESP32-C6 (ESP-Hosted, SoftAP).
 *
 * Pipeline: OV5647 (1280x960 RAW10, 2 CSI lanes) -> CSI -> ISP (demosaic, AE/AWB via
 * esp_ipa) -> RGB565 V4L2 buffers (esp_video) -> HW JPEG encoder -> 3 frame slots ->
 * HTTP /stream (multipart MJPEG), /jpg (single frame), / (viewer page).
 *
 * Wi-Fi mode (menuconfig): own access point, matching the Freenove sender so the JC8012
 * receiver (wifi_camera_freenove/display_p4) works unchanged; or station on a router,
 * the only mode in which the C6 can use 802.11ax. mDNS announces <name>.local in both.
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>

#include "driver/jpeg_encode.h"
#include "esp_check.h"
#include "esp_event.h"
#include "esp_hosted.h"
#include "esp_hosted_ota.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_video_device.h"
#include "esp_video_init.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "linux/videodev2.h"
#include "lwip/sockets.h"
#include "mdns.h"
#include "nvs_flash.h"
#include "ota_partition.h"

static const char *TAG = "wifi_cam";

/* Camera SCCB: shared I2C bus of the board (also the ES8311 codec) */
#define CAM_SCCB_I2C_PORT 0
#define CAM_SCCB_SCL 8
#define CAM_SCCB_SDA 7
#define CAM_SCCB_FREQ 100000
#define CAM_BUF_COUNT 3

#define JPEG_SLOTS 3
#define JPEG_SLOT_SIZE (512 * 1024)

#define PART_BOUNDARY "jc8012camframe"
static const char *STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
/* Boundary and part header go out as one piece together with each frame */
static const char *STREAM_PART = "\r\n--" PART_BOUNDARY "\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

/* Triple-buffered JPEG frames shared between the encoder and the HTTP handlers */
static uint8_t *s_slot[JPEG_SLOTS];
static size_t s_slot_alloc;
static uint32_t s_slot_len[JPEG_SLOTS];
static int s_latest = -1;        /* newest finished slot */
static int s_in_use[JPEG_SLOTS]; /* number of senders reading the slot */
static uint32_t s_seq;           /* increments with every finished frame */
static SemaphoreHandle_t s_lock;

/* ------------------------------------------------------------ C6 update */

static void update_c6_if_needed(void)
{
    esp_hosted_coprocessor_fwver_t ver = {0};
    if (esp_hosted_get_coprocessor_fwversion(&ver) == ESP_OK) {
        ESP_LOGI(TAG, "C6 runs ESP-Hosted %" PRIu32 ".%" PRIu32 ".%" PRIu32, ver.major1, ver.minor1, ver.patch1);
    } else {
        ESP_LOGW(TAG, "Could not read the C6 firmware version");
    }
    int ret = ota_partition_perform("slave_fw");
    if (ret == ESP_HOSTED_SLAVE_OTA_NOT_REQUIRED) {
        return;
    }
    if (ret != ESP_HOSTED_SLAVE_OTA_COMPLETED) {
        ESP_LOGE(TAG, "C6 update failed (%d) - keeping the current C6 firmware", ret);
        return;
    }
    if (ver.major1 > 2 || (ver.major1 == 2 && ver.minor1 > 5)) {
        esp_hosted_slave_ota_activate();
    }
    ESP_LOGW(TAG, "C6 updated - restarting to resync");
    vTaskDelay(pdMS_TO_TICKS(2000));
    esp_restart();
}

/* --------------------------------------------------------------- camera */

static esp_err_t camera_init(void)
{
    static const esp_video_init_csi_config_t csi_cfg = {
        .sccb_config = {
            .init_sccb = true,
            .i2c_config = {.port = CAM_SCCB_I2C_PORT, .scl_pin = CAM_SCCB_SCL, .sda_pin = CAM_SCCB_SDA},
            .freq = CAM_SCCB_FREQ,
        },
        .reset_pin = -1, /* the 15-pin RPi camera FPC has no reset/power-down line to the P4 */
        .pwdn_pin = -1,
    };
    const esp_video_init_config_t cfg = {.csi = &csi_cfg};
    return esp_video_init(&cfg);
}

static void encoder_task(void *arg)
{
    int fd = open(ESP_VIDEO_MIPI_CSI_DEVICE_NAME, O_RDONLY);
    if (fd < 0) {
        ESP_LOGE(TAG, "open %s failed (errno %d)", ESP_VIDEO_MIPI_CSI_DEVICE_NAME, errno);
        vTaskDelete(NULL);
    }
    struct v4l2_capability cap = {0};
    if (ioctl(fd, VIDIOC_QUERYCAP, &cap) == 0) {
        ESP_LOGI(TAG, "Video device: %s (%s)", cap.card, cap.driver);
    }

    /* Keep the sensor resolution, ask the ISP for RGB565. */
    struct v4l2_format fmt = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE};
    ESP_ERROR_CHECK(ioctl(fd, VIDIOC_G_FMT, &fmt));
    uint32_t w = fmt.fmt.pix.width;
    uint32_t h = fmt.fmt.pix.height;
    if (fmt.fmt.pix.pixelformat != V4L2_PIX_FMT_RGB565) {
        struct v4l2_format set = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE};
        set.fmt.pix.width = w;
        set.fmt.pix.height = h;
        set.fmt.pix.pixelformat = V4L2_PIX_FMT_RGB565;
        if (ioctl(fd, VIDIOC_S_FMT, &set) != 0) {
            ESP_LOGE(TAG, "RGB565 not supported");
            vTaskDelete(NULL);
        }
    }
    ESP_LOGI(TAG, "Camera %" PRIu32 "x%" PRIu32 " RGB565, JPEG quality %d", w, h, CONFIG_CAM_JPEG_QUALITY);

    struct v4l2_requestbuffers req = {.count = CAM_BUF_COUNT, .type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP};
    ESP_ERROR_CHECK(ioctl(fd, VIDIOC_REQBUFS, &req));
    void *bufs[CAM_BUF_COUNT];
    uint32_t buf_len[CAM_BUF_COUNT];
    for (int i = 0; i < CAM_BUF_COUNT; i++) {
        struct v4l2_buffer b = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP, .index = i};
        ESP_ERROR_CHECK(ioctl(fd, VIDIOC_QUERYBUF, &b));
        bufs[i] = mmap(NULL, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, b.m.offset);
        assert(bufs[i] != MAP_FAILED);
        buf_len[i] = b.length;
        ESP_ERROR_CHECK(ioctl(fd, VIDIOC_QBUF, &b));
    }

    jpeg_encoder_handle_t enc = NULL;
    const jpeg_encode_engine_cfg_t eng_cfg = {.timeout_ms = 100};
    ESP_ERROR_CHECK(jpeg_new_encoder_engine(&eng_cfg, &enc));
    const jpeg_encode_cfg_t enc_cfg = {
        .width = w,
        .height = h,
        .src_type = JPEG_ENCODE_IN_FORMAT_RGB565,
        .sub_sample = JPEG_DOWN_SAMPLING_YUV420,
        .image_quality = CONFIG_CAM_JPEG_QUALITY,
    };

    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    ESP_ERROR_CHECK(ioctl(fd, VIDIOC_STREAMON, &type));
    ESP_LOGI(TAG, "Streaming");

    int64_t t0 = esp_timer_get_time();
    int64_t enc_us = 0;
    int frames = 0;
    while (1) {
        struct v4l2_buffer b = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP};
        if (ioctl(fd, VIDIOC_DQBUF, &b) != 0) {
            ESP_LOGW(TAG, "DQBUF failed (errno %d)", errno);
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        /* Pick a slot that is neither the newest frame nor being sent */
        xSemaphoreTake(s_lock, portMAX_DELAY);
        int slot = -1;
        for (int i = 0; i < JPEG_SLOTS; i++) {
            if (i != s_latest && s_in_use[i] == 0) {
                slot = i;
                break;
            }
        }
        xSemaphoreGive(s_lock);

        uint32_t out_len = 0;
        esp_err_t err = ESP_FAIL;
        if (slot >= 0) {
            int64_t e0 = esp_timer_get_time();
            err = jpeg_encoder_process(enc, &enc_cfg, bufs[b.index], w * h * 2 <= buf_len[b.index] ? w * h * 2 : buf_len[b.index],
                                       s_slot[slot], s_slot_alloc, &out_len);
            enc_us += esp_timer_get_time() - e0;
        }
        ioctl(fd, VIDIOC_QBUF, &b);
        if (err != ESP_OK) {
            if (slot >= 0) {
                ESP_LOGW(TAG, "JPEG encode failed: %s", esp_err_to_name(err));
            }
            continue;
        }

        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_slot_len[slot] = out_len;
        s_latest = slot;
        s_seq++;
        xSemaphoreGive(s_lock);

        frames++;
        int64_t now = esp_timer_get_time();
        if (now - t0 >= 5000000) {
            ESP_LOGI(TAG, "Encoder: %.1f fps, %" PRIu32 " KB/frame, %.1f ms/frame", frames * 1e6f / (now - t0),
                     out_len / 1024, enc_us / 1000.0f / frames);
            frames = 0;
            enc_us = 0;
            t0 = now;
        }
    }
}

/* ----------------------------------------------------------------- HTTP */

/* Borrow the newest frame newer than *seq; returns the slot or -1. */
static int acquire_frame(uint32_t *seq, int timeout_ms)
{
    for (int waited = 0; waited <= timeout_ms; waited += 5) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        if (s_latest >= 0 && s_seq != *seq) {
            int slot = s_latest;
            s_in_use[slot]++;
            *seq = s_seq;
            xSemaphoreGive(s_lock);
            return slot;
        }
        xSemaphoreGive(s_lock);
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    return -1;
}

static void release_frame(int slot)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_in_use[slot]--;
    xSemaphoreGive(s_lock);
}

static esp_err_t index_handler(httpd_req_t *req)
{
    static const char page[] =
        "<!doctype html><html><head><meta name=viewport content='width=device-width'>"
        "<title>P4 camera</title></head><body style='margin:0;background:#000'>"
        "<img src='/stream' style='width:100%'></body></html>";
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, page, sizeof(page) - 1);
}

static esp_err_t jpg_handler(httpd_req_t *req)
{
    uint32_t seq = 0;
    int slot = acquire_frame(&seq, 1000);
    if (slot < 0) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    httpd_resp_set_type(req, "image/jpeg");
    esp_err_t res = httpd_resp_send(req, (const char *)s_slot[slot], s_slot_len[slot]);
    release_frame(slot);
    return res;
}

static esp_err_t stream_handler(httpd_req_t *req)
{
    esp_err_t res = httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    /* Without TCP_NODELAY, Nagle holds back the small header piece until the previous
     * segment is ACKed; with the receiver's delayed ACKs the rate collapses to a few fps. */
    int one = 1;
    setsockopt(httpd_req_to_sockfd(req), IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    char part[128];
    uint32_t seq = 0;
    int frames = 0;
    size_t bytes = 0;
    int64_t t0 = esp_timer_get_time();
    ESP_LOGI(TAG, "Stream client connected");

    while (res == ESP_OK) {
        int slot = acquire_frame(&seq, 2000);
        if (slot < 0) {
            ESP_LOGW(TAG, "No new frame from the encoder");
            continue;
        }
        uint32_t len = s_slot_len[slot];
        int hlen = snprintf(part, sizeof(part), STREAM_PART, (unsigned)len);
        res = httpd_resp_send_chunk(req, part, hlen);
        if (res == ESP_OK) {
            res = httpd_resp_send_chunk(req, (const char *)s_slot[slot], len);
        }
        release_frame(slot);
        bytes += len;
        frames++;

        int64_t now = esp_timer_get_time();
        if (now - t0 >= 5000000) {
            float s = (now - t0) / 1e6f;
            ESP_LOGI(TAG, "Stream: %.1f fps sent, %.0f kbit/s", frames / s, bytes * 8 / s / 1000);
            frames = 0;
            bytes = 0;
            t0 = now;
        }
    }
    ESP_LOGI(TAG, "Stream client gone");
    return res;
}

static void start_http_server(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.stack_size = 6144;
    cfg.max_open_sockets = 4;
    cfg.lru_purge_enable = true;
    cfg.core_id = 1;
    httpd_handle_t server = NULL;
    ESP_ERROR_CHECK(httpd_start(&server, &cfg));
    static const httpd_uri_t uris[] = {
        {.uri = "/", .method = HTTP_GET, .handler = index_handler},
        {.uri = "/jpg", .method = HTTP_GET, .handler = jpg_handler},
        {.uri = "/stream", .method = HTTP_GET, .handler = stream_handler},
    };
    for (int i = 0; i < sizeof(uris) / sizeof(uris[0]); i++) {
        httpd_register_uri_handler(server, &uris[i]);
    }
}

/* ---------------------------------------------------------------- Wi-Fi */

static void start_mdns(void)
{
    if (mdns_init() != ESP_OK) {
        ESP_LOGW(TAG, "mDNS init failed");
        return;
    }
    mdns_hostname_set(CONFIG_CAM_MDNS_HOSTNAME);
    mdns_instance_name_set("P4 OV5647 camera");
    mdns_service_add(NULL, "_http", "_tcp", 80, NULL, 0);
    ESP_LOGI(TAG, "mDNS name %s.local", CONFIG_CAM_MDNS_HOSTNAME);
}

static void wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_AP_STACONNECTED) {
        wifi_event_ap_staconnected_t *e = data;
        ESP_LOGI(TAG, "Client " MACSTR " joined", MAC2STR(e->mac));
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_AP_STADISCONNECTED) {
        wifi_event_ap_stadisconnected_t *e = data;
        ESP_LOGI(TAG, "Client " MACSTR " left", MAC2STR(e->mac));
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_event_sta_disconnected_t *e = data;
        ESP_LOGW(TAG, "Router Wi-Fi lost (reason %d), retrying", e->reason);
        vTaskDelay(pdMS_TO_TICKS(1000));
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = data;
        wifi_ap_record_t ap = {0};
        const char *phy = "?";
        if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
            phy = ap.phy_11ax ? "802.11ax (Wi-Fi 6)" : ap.phy_11n ? "802.11n (Wi-Fi 4)" : "802.11b/g";
        }
        ESP_LOGI(TAG, "Joined \"%s\" (%s, channel %d, RSSI %d dBm), IP " IPSTR, (const char *)ap.ssid, phy,
                 ap.primary, ap.rssi, IP2STR(&e->ip_info.ip));
        ESP_LOGI(TAG, "Stream at http://" IPSTR "/stream or http://%s.local/stream", IP2STR(&e->ip_info.ip),
                 CONFIG_CAM_MDNS_HOSTNAME);
    }
}

#if CONFIG_CAM_WIFI_MODE_STA
static void wifi_start(void)
{
    esp_netif_create_default_wifi_sta();
    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event, NULL));

    if (strlen(CONFIG_CAM_STA_SSID) == 0) {
        ESP_LOGE(TAG, "No router SSID set - run idf.py menuconfig (Wi-Fi camera)");
        return;
    }
    wifi_config_t sta = {0};
    strlcpy((char *)sta.sta.ssid, CONFIG_CAM_STA_SSID, sizeof(sta.sta.ssid));
    strlcpy((char *)sta.sta.password, CONFIG_CAM_STA_PASSWORD, sizeof(sta.sta.password));
    sta.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    /* Allow 802.11ax; the C6 negotiates HE only as a station */
    esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N | WIFI_PROTOCOL_11AX);
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &sta));
    ESP_ERROR_CHECK(esp_wifi_start());
    esp_wifi_set_ps(WIFI_PS_NONE); /* lowest latency for the video stream */
    ESP_LOGI(TAG, "Joining router \"%s\"", CONFIG_CAM_STA_SSID);
}
#else
static void wifi_start(void)
{
    esp_netif_create_default_wifi_ap();
    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event, NULL));

    wifi_config_t ap = {
        .ap = {
            .ssid = CONFIG_CAM_AP_SSID,
            .ssid_len = strlen(CONFIG_CAM_AP_SSID),
            .password = CONFIG_CAM_AP_PASSWORD,
            .channel = CONFIG_CAM_AP_CHANNEL,
            .max_connection = 3,
            .authmode = WIFI_AUTH_WPA2_PSK,
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap));
    ESP_ERROR_CHECK(esp_wifi_start());
    esp_wifi_set_ps(WIFI_PS_NONE); /* lowest latency for the video stream */
    ESP_LOGI(TAG, "Wi-Fi AP \"%s\" on channel %d, stream at http://192.168.4.1/stream", CONFIG_CAM_AP_SSID,
             CONFIG_CAM_AP_CHANNEL);
}
#endif

void app_main(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    ESP_ERROR_CHECK(esp_hosted_init());
    ESP_ERROR_CHECK(esp_hosted_connect_to_slave());
    update_c6_if_needed();

    err = camera_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Camera init failed: %s (is the OV5647 connected?)", esp_err_to_name(err));
        return;
    }

    s_lock = xSemaphoreCreateMutex();
    const jpeg_encode_memory_alloc_cfg_t mem_cfg = {.buffer_direction = JPEG_ENC_ALLOC_OUTPUT_BUFFER};
    for (int i = 0; i < JPEG_SLOTS; i++) {
        s_slot[i] = jpeg_alloc_encoder_mem(JPEG_SLOT_SIZE, &mem_cfg, &s_slot_alloc);
        assert(s_slot[i]);
    }
    /* Core 0 for the camera, as in the CSI demo (shares the DW-GDMA interrupt with DSI) */
    xTaskCreatePinnedToCore(encoder_task, "jpeg_enc", 6144, NULL, 5, NULL, 0);

    wifi_start();
    start_mdns();
    start_http_server();
}
