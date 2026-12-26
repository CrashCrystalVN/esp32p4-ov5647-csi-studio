/*
 * Guition JC-ESP32P4-M3-DEV + OV5647 5MP (MIPI-CSI RAW10)
 * Hardware ISP + ESP-IPA + Hardware JPEG + TinyUSB High-Speed (480 Mbps)
 *
 * Protocol 100% compatible with pc_viewer.py:
 *   - JPEG frame: \xAA\x55JP + uint32 len + uint16 w + uint16 h + uint32 ts_ms + JPEG + \r\n
 *   - JSON packet: \xAA\x55JS + uint32 len + UTF-8 JSON
 */

#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/time.h>
#include <unistd.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "cJSON.h"
#include "driver/i2c_master.h"
#include "driver/jpeg_encode.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_psram.h"
#include "esp_timer.h"

#include "esp_video_device.h"
#include "esp_video_init.h"
#include "esp_video_ioctl.h"
#include "esp_video_isp_ioctl.h"
#include "linux/videodev2.h"

#include "tinyusb.h"
#include "tinyusb_cdc_acm.h"
#include "tinyusb_default_config.h"
#include "tusb.h"

extern bool esp_video_isp_pipeline_is_initialized(void);

static const char *TAG = "ov5647_pro";

// =====================================================================
// Guition JC-ESP32P4-M3-DEV MIPI-CSI Pinout
// =====================================================================
#define CAM_I2C_PORT      I2C_NUM_0
#define CAM_I2C_SDA_PIN   7
#define CAM_I2C_SCL_PIN   8
#define CAM_I2C_FREQ_HZ   400000
#define CAM_RESET_PIN     (-1)
#define CAM_PWDN_PIN      (-1)
#define CAM_BUF_COUNT     3

// =====================================================================
// Binary + JSON Framing Protocol
// =====================================================================
static const uint8_t MAGIC_JPEG[4] = {0xAA, 0x55, 0x4A, 0x50}; // \xAA\x55JP
static const uint8_t MAGIC_JSON[4] = {0xAA, 0x55, 0x4A, 0x53}; // \xAA\x55JS
static const uint8_t JPEG_FOOTER[2] = {0x0D, 0x0A};

// =====================================================================
// Dual-Port USB Transport (TinyUSB HS 480 Mbps + USB-Serial/JTAG)
// =====================================================================
typedef enum {
    TRANSPORT_NONE = 0,
    TRANSPORT_USB_OTG_HS = 1,
    TRANSPORT_USB_JTAG_FS = 2
} transport_kind_t;

static volatile transport_kind_t s_active_transport = TRANSPORT_NONE;
static volatile bool s_jtag_binary_mode = false;
static volatile bool s_hs_cmd_seen = false;
static bool s_hs_boot_sent = false;
static bool s_jtag_boot_sent = false;
static SemaphoreHandle_t s_tx_mutex = NULL;

_Static_assert(CONFIG_TINYUSB_CDC_TX_BUFSIZE <= 32768,
               "TinyUSB tu_fifo_config limits CDC TX FIFO depth to <= 32768 (0x8000)");

// Thread-safe RX command ring for TinyUSB CDC callback -> main task
#define CMD_QUEUE_SIZE 8
#define CMD_LINE_MAX   512
static char s_hs_rx_line[CMD_LINE_MAX];
static size_t s_hs_rx_len = 0;
static char s_cmd_ring[CMD_QUEUE_SIZE][CMD_LINE_MAX];
static transport_kind_t s_cmd_ring_src[CMD_QUEUE_SIZE];
static volatile uint8_t s_cmd_head = 0;
static volatile uint8_t s_cmd_tail = 0;
static portMUX_TYPE s_cmd_spinlock = portMUX_INITIALIZER_UNLOCKED;

static char s_jtag_rx_line[CMD_LINE_MAX];
static size_t s_jtag_rx_len = 0;

// =====================================================================
// Log Capture (prevents ESP_LOG text from corrupting COM16 if JTAG fallback is active)
// =====================================================================
static char s_last_log[512] = "";
static char s_ipa_log_summary[512] = "";
static bool s_capture_init_logs = false;
static vprintf_like_t s_prev_vprintf = NULL;

static int captured_esp_log_vprintf(const char *fmt, va_list args)
{
    char tmp[256];
    va_list args_copy;
    va_copy(args_copy, args);
    int n = vsnprintf(tmp, sizeof(tmp), fmt, args_copy);
    va_end(args_copy);

    if (n > 0) {
        size_t len = strlen(tmp);
        if (s_capture_init_logs &&
            (strstr(tmp, "ipa") != NULL || strstr(tmp, "IPA") != NULL ||
             strstr(tmp, "isp") != NULL || strstr(tmp, "ISP") != NULL ||
             strstr(tmp, "ov5647") != NULL || strstr(tmp, "OV5647") != NULL)) {
            char clean[256];
            size_t clen = (len < sizeof(clean) - 1) ? len : (sizeof(clean) - 1);
            memcpy(clean, tmp, clen);
            clean[clen] = '\0';
            while (clen > 0 && (clean[clen - 1] == '\n' || clean[clen - 1] == '\r')) {
                clean[--clen] = '\0';
            }
            if (clen > 0) {
                size_t cur = strlen(s_ipa_log_summary);
                if (cur + 4 < sizeof(s_ipa_log_summary)) {
                    if (cur > 0) {
                        strncat(s_ipa_log_summary, " | ", sizeof(s_ipa_log_summary) - cur - 1);
                        cur = strlen(s_ipa_log_summary);
                    }
                    strncat(s_ipa_log_summary, clean, sizeof(s_ipa_log_summary) - cur - 1);
                }
            }
        }

        size_t l2 = len;
        while (l2 > 0 && (tmp[l2 - 1] == '\n' || tmp[l2 - 1] == '\r')) {
            tmp[--l2] = '\0';
        }
        if (l2 > 0) {
            snprintf(s_last_log, sizeof(s_last_log), "%s", tmp);
        }
    }

    // Only emit console text on USB-Serial/JTAG if JTAG is NOT in binary stream mode
    if (!s_jtag_binary_mode && s_prev_vprintf != NULL) {
        return s_prev_vprintf(fmt, args);
    }
    return n;
}

// =====================================================================
// Camera, V4L2, ISP & JPEG State
// =====================================================================
static bool s_video_inited = false;
static int s_fd_cam = -1;
static int s_fd_isp = -1;
static bool s_cam_ok = false;
static bool s_ipa_active = false;
static bool s_streaming_started = false;
static char s_cam_error[256] = "";
static char s_enum_fmts[128] = "";

typedef struct {
    uint8_t *ptr;
    size_t len;
} mmap_buffer_t;

static mmap_buffer_t s_cam_bufs[CAM_BUF_COUNT];
static uint32_t s_cam_buf_count = 0;

static uint32_t s_width = 0;
static uint32_t s_height = 0;
static uint32_t s_pix_fmt = 0;
static char s_pix_fmt_str[8] = "NONE";
static char s_pix_fmt_friendly[16] = "NONE";
static char s_driver_name[32] = "";
static char s_card_name[32] = "";
static char s_bus_info[32] = "";
static char s_sensor_fmt_name[64] = "";
static uint8_t s_sensor_fps = 0;
static uint32_t s_mipi_clk = 0;
static uint32_t s_mipi_lanes = 0;

// Hardware JPEG Encoder
static jpeg_encoder_handle_t s_jpeg_enc = NULL;
static uint8_t *s_jpeg_out_buf = NULL;
static size_t s_jpeg_out_cap = 0;

// Runtime Stream & Image Quality Settings
static bool s_stream_enabled = false;
static int32_t s_jpeg_quality = 85;  // 10..95
static int32_t s_fps_limit = 45;     // 1..50 (default 45 for RAW10 1280x960)
static bool s_pixel_reverse = false;
static int32_t s_image_mode = 1;     // 0=Manual, 1=Auto Dep (default), 2=Vivid, 3=Low-Light
static int32_t s_denoise_level = 10; // 0..20 (ISP BF level, default 10 in Auto Dep)
static int32_t s_sharpen_level = 5;  // 0..10 (ISP Sharpen level, default 5 in Auto Dep)
static int32_t s_wdr_level = 6;      // 0..10 (Adaptive WDR Gamma strength)
static bool s_highlight_protect = true;
static bool s_user_isp_override = false;
static bool s_user_wdr_override = false;

static uint32_t s_last_frame_sent_ms = 0;
static uint32_t s_frames_captured = 0;
static uint32_t s_frames_sent = 0;
static uint32_t s_frames_dropped = 0;
static uint32_t s_last_jpeg_size = 0;
static uint32_t s_last_encode_us = 0;

// ISP BF / Sharpen / Gamma cached defaults
static bool s_isp_bf_supported = false;
static bool s_isp_sharpen_supported = false;
static bool s_isp_gamma_supported = false;
static esp_video_isp_bf_t s_isp_bf_default;
static esp_video_isp_sharpen_t s_isp_sharpen_default;
static int32_t s_last_gamma_step = -1;
static float s_wdr_strength = 0.65f;

// Closed-loop Neutral-Gray AWB + Center-Weighted Highlight-Protected AE state
static float s_auto_rb = 1050.0f;
static float s_auto_bb = 1020.0f;
static float s_auto_exp = 105.0f;
static float s_auto_br = 0.0f;
static uint32_t s_auto_tick = 0;

// =====================================================================
// V4L2 Control Table
// =====================================================================
typedef struct {
    const char *name;
    uint32_t cid;
    uint32_t fallback_cid;
    bool is_bool;
    bool supported;
    bool readable;
    int target_fd; // 0 = cam, 1 = isp
    int32_t min_val;
    int32_t max_val;
    int32_t step;
    int32_t def_val;
    int32_t cur_val;
    uint32_t active_cid;
} control_entry_t;

static control_entry_t s_controls[] = {
    {"gain",          V4L2_CID_GAIN,                 V4L2_CID_ANALOGUE_GAIN, false, false, false, 0, 0, 0, 1, 0, 0, 0},
    {"exposure",      V4L2_CID_EXPOSURE,             0,                      false, false, false, 0, 0, 0, 1, 0, 0, 0},
    {"exposure_time", V4L2_CID_EXPOSURE_ABSOLUTE,    0,                      false, false, false, 0, 0, 0, 1, 0, 0, 0},
    {"ae_target",     V4L2_CID_CAMERA_AE_LEVEL,      0,                      false, false, false, 0, 0, 0, 1, 0, 0, 0},
    {"ae_enable",     V4L2_CID_EXPOSURE_AUTO,        0,                      false, false, false, 0, 0, 0, 1, 0, 0, 0},
    {"vflip",         V4L2_CID_VFLIP,                0,                      true,  false, false, 0, 0, 1, 1, 0, 0, 0},
    {"hflip",         V4L2_CID_HFLIP,                0,                      true,  false, false, 0, 0, 1, 1, 0, 0, 0},
    {"test_pattern",  V4L2_CID_TEST_PATTERN,         0,                      false, false, false, 0, 0, 1, 1, 0, 0, 0},
    {"brightness",    V4L2_CID_BRIGHTNESS,           0,                      false, false, false, 0, 0, 0, 1, 0, 0, 0},
    {"contrast",      V4L2_CID_CONTRAST,             0,                      false, false, false, 0, 0, 0, 1, 0, 0, 0},
    {"saturation",    V4L2_CID_SATURATION,           0,                      false, false, false, 0, 0, 0, 1, 0, 0, 0},
    {"hue",           V4L2_CID_HUE,                  0,                      false, false, false, 0, 0, 0, 1, 0, 0, 0},
    {"awb",           V4L2_CID_AUTO_WHITE_BALANCE,   0,                      true,  false, false, 0, 0, 1, 1, 0, 0, 0},
    {"red_balance",   V4L2_CID_RED_BALANCE,          0,                      false, false, false, 0, 0, 0, 1, 0, 0, 0},
    {"blue_balance",  V4L2_CID_BLUE_BALANCE,         0,                      false, false, false, 0, 0, 0, 1, 0, 0, 0},
    {"sharpness",     V4L2_CID_SHARPNESS,            0,                      false, false, false, 0, 0, 0, 1, 0, 0, 0},
    {"gamma",         V4L2_CID_GAMMA,                0,                      false, false, false, 0, 0, 0, 1, 0, 0, 0},
};
#define NUM_CONTROLS (sizeof(s_controls) / sizeof(s_controls[0]))

static control_entry_t *find_control(const char *name)
{
    for (size_t i = 0; i < NUM_CONTROLS; i++) {
        if (strcmp(s_controls[i].name, name) == 0) {
            return &s_controls[i];
        }
    }
    return NULL;
}

static inline uint32_t millis_now(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

static inline uint32_t micros_now(void)
{
    return (uint32_t)esp_timer_get_time();
}

// =====================================================================
// USB Transport Helpers
// =====================================================================
static bool is_usb_hs_ep_ready(void)
{
    return tinyusb_cdcacm_initialized(TINYUSB_CDC_ACM_0) &&
           tud_mounted() &&
           tud_cdc_n_ready(0);
}

static bool is_usb_hs_ready(void)
{
    return is_usb_hs_ep_ready() &&
           (tud_cdc_n_connected(0) || s_hs_cmd_seen);
}

static bool is_usb_jtag_ready(void)
{
    return usb_serial_jtag_is_driver_installed() && usb_serial_jtag_is_connected();
}

static transport_kind_t get_effective_transport(void)
{
    if (is_usb_hs_ready()) {
        return TRANSPORT_USB_OTG_HS;
    }
    if (s_active_transport == TRANSPORT_USB_JTAG_FS && is_usb_jtag_ready()) {
        return TRANSPORT_USB_JTAG_FS;
    }
    return TRANSPORT_NONE;
}

static const char *transport_name(transport_kind_t t)
{
    switch (t) {
    case TRANSPORT_USB_OTG_HS:  return "usb_otg_hs";
    case TRANSPORT_USB_JTAG_FS: return "usb_jtag_fs";
    default:                    return "none";
    }
}

static bool transport_write_all(transport_kind_t t, const uint8_t *buf, size_t len, uint32_t timeout_ms, bool flush_end)
{
    if (len == 0) {
        return true;
    }

    if (t == TRANSPORT_USB_OTG_HS) {
        size_t sent = 0;
        uint32_t start_ms = millis_now();
        uint32_t idle_spins = 0;
        while (sent < len) {
            if (!is_usb_hs_ep_ready()) {
                return false;
            }
            uint32_t avail = tud_cdc_n_write_available(0);
            if (avail == 0) {
                tud_cdc_n_write_flush(0);
                if ((millis_now() - start_ms) >= timeout_ms) {
                    return false;
                }
                if (++idle_spins >= 4) {
                    vTaskDelay(1);
                    idle_spins = 0;
                } else {
                    taskYIELD();
                }
                continue;
            }
            idle_spins = 0;
            size_t chunk = len - sent;
            if (chunk > avail) {
                chunk = avail;
            }
            size_t w = tinyusb_cdcacm_write_queue(TINYUSB_CDC_ACM_0, buf + sent, chunk);
            if (w > 0) {
                sent += w;
                if (tud_cdc_n_write_available(0) == 0 || (flush_end && sent == len)) {
                    tud_cdc_n_write_flush(0);
                }
            } else {
                if ((millis_now() - start_ms) >= timeout_ms) {
                    return false;
                }
                vTaskDelay(1);
            }
        }
        return true;
    }

    if (t == TRANSPORT_USB_JTAG_FS) {
        if (!is_usb_jtag_ready()) {
            return false;
        }
        size_t sent = 0;
        uint32_t start_ms = millis_now();
        const size_t max_chunk = 4096;
        while (sent < len) {
            if (!is_usb_jtag_ready()) {
                return false;
            }
            size_t chunk = len - sent;
            if (chunk > max_chunk) {
                chunk = max_chunk;
            }
            int w = usb_serial_jtag_write_bytes(buf + sent, chunk, pdMS_TO_TICKS(50));
            if (w > 0) {
                sent += (size_t)w;
                continue;
            }
            if ((millis_now() - start_ms) >= timeout_ms) {
                return false;
            }
            vTaskDelay(1);
        }
        if (flush_end) {
            usb_serial_jtag_wait_tx_done(pdMS_TO_TICKS(30));
        }
        return true;
    }

    return false;
}

static void send_json_packet_to(transport_kind_t t, cJSON *doc)
{
    if (t == TRANSPORT_NONE || doc == NULL) {
        return;
    }
    if (t == TRANSPORT_USB_OTG_HS && !is_usb_hs_ep_ready()) {
        return;
    }
    if (t == TRANSPORT_USB_JTAG_FS && !is_usb_jtag_ready()) {
        return;
    }

    char *payload = cJSON_PrintUnformatted(doc);
    if (payload == NULL) {
        return;
    }
    uint32_t len = (uint32_t)strlen(payload);
    uint8_t hdr[8];
    memcpy(hdr, MAGIC_JSON, 4);
    hdr[4] = (uint8_t)(len & 0xFF);
    hdr[5] = (uint8_t)((len >> 8) & 0xFF);
    hdr[6] = (uint8_t)((len >> 16) & 0xFF);
    hdr[7] = (uint8_t)((len >> 24) & 0xFF);

    if (s_tx_mutex && xSemaphoreTake(s_tx_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        if (transport_write_all(t, hdr, sizeof(hdr), 80, len == 0) && len > 0) {
            transport_write_all(t, (const uint8_t *)payload, len, 150, true);
        }
        xSemaphoreGive(s_tx_mutex);
    }
    cJSON_free(payload);
}

static bool send_jpeg_packet(const uint8_t *jpeg_data, uint32_t len, uint16_t w, uint16_t h, uint32_t ts_ms)
{
    if (len == 0 || jpeg_data == NULL) {
        return false;
    }
    transport_kind_t t = get_effective_transport();
    if (t == TRANSPORT_NONE) {
        return false;
    }

    if (t == TRANSPORT_USB_OTG_HS) {
        uint32_t wait_start = millis_now();
        while (tud_cdc_n_write_available(0) < 64) {
            tud_cdc_n_write_flush(0);
            if (!is_usb_hs_ready() || (millis_now() - wait_start) >= 10) {
                return false;
            }
            vTaskDelay(1);
        }
    }

    uint8_t hdr[16];
    memcpy(hdr, MAGIC_JPEG, 4);
    hdr[4]  = (uint8_t)(len & 0xFF);
    hdr[5]  = (uint8_t)((len >> 8) & 0xFF);
    hdr[6]  = (uint8_t)((len >> 16) & 0xFF);
    hdr[7]  = (uint8_t)((len >> 24) & 0xFF);
    hdr[8]  = (uint8_t)(w & 0xFF);
    hdr[9]  = (uint8_t)((w >> 8) & 0xFF);
    hdr[10] = (uint8_t)(h & 0xFF);
    hdr[11] = (uint8_t)((h >> 8) & 0xFF);
    hdr[12] = (uint8_t)(ts_ms & 0xFF);
    hdr[13] = (uint8_t)((ts_ms >> 8) & 0xFF);
    hdr[14] = (uint8_t)((ts_ms >> 16) & 0xFF);
    hdr[15] = (uint8_t)((ts_ms >> 24) & 0xFF);

    const uint32_t data_to_ms = (t == TRANSPORT_USB_OTG_HS) ? 250 : 450;
    bool ok = false;

    if (s_tx_mutex && xSemaphoreTake(s_tx_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        ok = transport_write_all(t, hdr, sizeof(hdr), 60, false) &&
             transport_write_all(t, jpeg_data, len, data_to_ms, false) &&
             transport_write_all(t, JPEG_FOOTER, sizeof(JPEG_FOOTER), 60, true);
        xSemaphoreGive(s_tx_mutex);
    }

    if (!ok) {
        if ((t == TRANSPORT_USB_OTG_HS && !is_usb_hs_ready()) ||
            (t == TRANSPORT_USB_JTAG_FS && !is_usb_jtag_ready())) {
            s_stream_enabled = false;
        }
    }
    return ok;
}

// =====================================================================
// V4L2 Control & ISP Helpers
// =====================================================================
static bool v4l2_query_ctrl(int fd, uint32_t cid, int32_t *min_v, int32_t *max_v, int32_t *step_v, int32_t *def_v)
{
    if (fd < 0) return false;
    struct v4l2_queryctrl qc = {0};
    qc.id = cid;
    if (ioctl(fd, VIDIOC_QUERYCTRL, &qc) == 0) {
        if (qc.flags & V4L2_CTRL_FLAG_DISABLED) return false;
        *min_v = qc.minimum;
        *max_v = qc.maximum;
        *step_v = qc.step > 0 ? qc.step : 1;
        *def_v = qc.default_value;
        return true;
    }
    struct v4l2_query_ext_ctrl qec = {0};
    qec.id = cid;
    if (ioctl(fd, VIDIOC_QUERY_EXT_CTRL, &qec) == 0) {
        if (qec.flags & V4L2_CTRL_FLAG_DISABLED) return false;
        *min_v = (int32_t)qec.minimum;
        *max_v = (int32_t)qec.maximum;
        *step_v = qec.step > 0 ? (int32_t)qec.step : 1;
        *def_v = (int32_t)qec.default_value;
        return true;
    }
    return false;
}

static bool v4l2_get_ctrl(int fd, uint32_t cid, int32_t *val)
{
    if (fd < 0) return false;
    struct v4l2_ext_control ctrl = {0};
    struct v4l2_ext_controls ctrls = {0};
    ctrl.id = cid;
    ctrls.count = 1;
    ctrls.controls = &ctrl;
    if (ioctl(fd, VIDIOC_G_EXT_CTRLS, &ctrls) == 0) {
        *val = ctrl.value;
        return true;
    }
    struct v4l2_control c = {0};
    c.id = cid;
    if (ioctl(fd, VIDIOC_G_CTRL, &c) == 0) {
        *val = c.value;
        return true;
    }
    return false;
}

static bool v4l2_set_ctrl(int fd, uint32_t cid, int32_t val)
{
    if (fd < 0) return false;
    struct v4l2_ext_control ctrl = {0};
    struct v4l2_ext_controls ctrls = {0};
    ctrl.id = cid;
    ctrl.value = val;
    ctrls.count = 1;
    ctrls.controls = &ctrl;
    if (ioctl(fd, VIDIOC_S_EXT_CTRLS, &ctrls) == 0) {
        return true;
    }
    struct v4l2_control c = {0};
    c.id = cid;
    c.value = val;
    return ioctl(fd, VIDIOC_S_CTRL, &c) == 0;
}

static bool v4l2_get_ext_ptr(int fd, uint32_t cid, void *ptr, size_t size)
{
    if (fd < 0 || ptr == NULL || size == 0) return false;
    struct v4l2_ext_control ctrl = {0};
    struct v4l2_ext_controls ctrls = {0};
    ctrl.id = cid;
    ctrl.size = (uint32_t)size;
    ctrl.ptr = ptr;
    ctrls.count = 1;
    ctrls.controls = &ctrl;
    return ioctl(fd, VIDIOC_G_EXT_CTRLS, &ctrls) == 0;
}

static bool v4l2_set_ext_ptr(int fd, uint32_t cid, void *ptr, size_t size)
{
    if (fd < 0 || ptr == NULL || size == 0) return false;
    struct v4l2_ext_control ctrl = {0};
    struct v4l2_ext_controls ctrls = {0};
    ctrl.id = cid;
    ctrl.size = (uint32_t)size;
    ctrl.ptr = ptr;
    ctrls.count = 1;
    ctrls.controls = &ctrl;
    return ioctl(fd, VIDIOC_S_EXT_CTRLS, &ctrls) == 0;
}

static bool set_control_if_supported(const char *name, int32_t value)
{
    control_entry_t *e = find_control(name);
    if (e == NULL || !e->supported) return false;
    if (e->max_val > e->min_val) {
        if (value < e->min_val) value = e->min_val;
        if (value > e->max_val) value = e->max_val;
    }
    int fd = (e->target_fd == 0) ? s_fd_cam : s_fd_isp;
    if (!v4l2_set_ctrl(fd, e->active_cid, value)) return false;
    if (e->readable) {
        int32_t rb = value;
        e->cur_val = v4l2_get_ctrl(fd, e->active_cid, &rb) ? rb : value;
    } else {
        e->cur_val = value;
    }
    return true;
}

static void refresh_control_values(void)
{
    if (!s_cam_ok) return;
    for (size_t i = 0; i < NUM_CONTROLS; i++) {
        control_entry_t *e = &s_controls[i];
        if (!e->supported || !e->readable) continue;
        int fd = (e->target_fd == 0) ? s_fd_cam : s_fd_isp;
        int32_t cur = e->cur_val;
        if (v4l2_get_ctrl(fd, e->active_cid, &cur)) {
            e->cur_val = cur;
        }
    }
}

static void probe_controls(void)
{
    for (size_t i = 0; i < NUM_CONTROLS; i++) {
        control_entry_t *e = &s_controls[i];
        e->supported = false;
        e->readable = false;
        e->active_cid = 0;
        e->target_fd = 0;

        uint32_t cids[2] = {e->cid, e->fallback_cid};
        int fds[2] = {s_fd_cam, s_fd_isp};

        for (int f = 0; f < 2 && !e->supported; f++) {
            if (fds[f] < 0) continue;
            for (int c = 0; c < 2 && !e->supported; c++) {
                if (cids[c] == 0) continue;
                int32_t mn = 0, mx = 0, st = 1, df = 0;
                if (v4l2_query_ctrl(fds[f], cids[c], &mn, &mx, &st, &df)) {
                    e->supported = true;
                    e->target_fd = f;
                    e->active_cid = cids[c];
                    e->min_val = mn;
                    e->max_val = mx;
                    e->step = st;
                    e->def_val = df;
                    int32_t cur = df;
                    if (v4l2_get_ctrl(fds[f], cids[c], &cur)) {
                        e->readable = true;
                        e->cur_val = cur;
                    } else {
                        e->readable = false;
                        e->cur_val = df;
                    }
                }
            }
        }

        if (!e->supported && s_fd_cam >= 0) {
            int32_t cur = 0;
            if (v4l2_get_ctrl(s_fd_cam, e->cid, &cur)) {
                e->supported = true;
                e->readable = true;
                e->target_fd = 0;
                e->active_cid = e->cid;
                e->cur_val = cur;
                e->def_val = cur;
            }
        }
    }

    s_isp_bf_supported = false;
    s_isp_sharpen_supported = false;
    s_isp_gamma_supported = false;
    s_last_gamma_step = -1;
    if (s_fd_isp >= 0) {
        memset(&s_isp_bf_default, 0, sizeof(s_isp_bf_default));
        if (v4l2_get_ext_ptr(s_fd_isp, V4L2_CID_USER_ESP_ISP_BF, &s_isp_bf_default, sizeof(s_isp_bf_default))) {
            s_isp_bf_supported = true;
        }
        memset(&s_isp_sharpen_default, 0, sizeof(s_isp_sharpen_default));
        if (v4l2_get_ext_ptr(s_fd_isp, V4L2_CID_USER_ESP_ISP_SHARPEN, &s_isp_sharpen_default, sizeof(s_isp_sharpen_default))) {
            s_isp_sharpen_supported = true;
        }
        esp_video_isp_gamma_t gm_probe = {0};
        if (v4l2_get_ext_ptr(s_fd_isp, V4L2_CID_USER_ESP_ISP_GAMMA, &gm_probe, sizeof(gm_probe))) {
            s_isp_gamma_supported = true;
        }
    }
}

static bool apply_isp_denoise(int32_t level)
{
    if (level < 0) level = 0;
    if (level > 20) level = 20;
    s_denoise_level = level;

    if (!s_cam_ok || !s_isp_bf_supported || s_fd_isp < 0) {
        return false;
    }

    esp_video_isp_bf_t bf = s_isp_bf_default;
    // Ensure a valid 3x3 Gaussian Bayer Filter kernel if default matrix is unpopulated
    if (bf.matrix[1][1] == 0) {
        static const uint8_t k_bf_mat[3][3] = {
            {1, 2, 1},
            {2, 4, 2},
            {1, 2, 1},
        };
        memcpy(bf.matrix, k_bf_mat, sizeof(bf.matrix));
    }

    if (level == 0) {
        bf.enable = false;
        bf.level = 2;
    } else {
        bf.enable = true;
        // ESP32-P4 HW BF valid range is [2..20]
        bf.level = (uint8_t)((level < 2) ? 2 : level);
    }
    return v4l2_set_ext_ptr(s_fd_isp, V4L2_CID_USER_ESP_ISP_BF, &bf, sizeof(bf));
}

static bool apply_isp_sharpen(int32_t level)
{
    if (level < 0) level = 0;
    if (level > 10) level = 10;
    s_sharpen_level = level;

    if (!s_cam_ok || !s_isp_sharpen_supported || s_fd_isp < 0) {
        return false;
    }

    esp_video_isp_sharpen_t sp = s_isp_sharpen_default;
    static const uint8_t k_sp_mat[3][3] = {
        {1, 2, 1},
        {2, 2, 2},
        {1, 2, 1},
    };
    if (sp.matrix[1][1] == 0) {
        memcpy(sp.matrix, k_sp_mat, sizeof(sp.matrix));
    }

    if (level == 0) {
        sp.enable = false;
        sp.h_coeff = 0.0f;
        sp.m_coeff = 0.0f;
    } else {
        sp.enable = true;
        // High l_thresh=28 & h_thresh=80 prevent sharpening dark/flat sensor noise
        sp.l_thresh = 28;
        sp.h_thresh = 80;
        float hc = 0.10f * (float)level;
        float mc = 0.08f * (float)level;
        if (hc > 7.9f) hc = 7.9f;
        if (mc > 7.9f) mc = 7.9f;
        sp.h_coeff = hc;
        sp.m_coeff = mc;
    }
    return v4l2_set_ext_ptr(s_fd_isp, V4L2_CID_USER_ESP_ISP_SHARPEN, &sp, sizeof(sp));
}

static bool ov5647_read_reg(uint32_t regaddr, uint8_t *out_val)
{
    if (s_fd_cam < 0 || out_val == NULL) return false;
    esp_cam_sensor_reg_val_t rv = {
        .regaddr = regaddr,
        .value = 0,
    };
    struct v4l2_ext_control ctrl = {0};
    struct v4l2_ext_controls ctrls = {0};
    ctrl.id = ESP_CAM_SENSOR_IOC_G_REG;
    ctrl.size = sizeof(rv);
    ctrl.p_u8 = (uint8_t *)&rv;
    ctrls.ctrl_class = V4L2_CTRL_CLASS_ESP_CAM_IOCTL;
    ctrls.count = 1;
    ctrls.controls = &ctrl;
    if (ioctl(s_fd_cam, VIDIOC_G_EXT_CTRLS, &ctrls) != 0) {
        return false;
    }
    *out_val = (uint8_t)(rv.value & 0xFF);
    return true;
}

static bool ov5647_write_reg(uint32_t regaddr, uint32_t value)
{
    if (s_fd_cam < 0) return false;
    esp_cam_sensor_reg_val_t rv = {
        .regaddr = regaddr,
        .value = value,
    };
    struct v4l2_ext_control ctrl = {0};
    struct v4l2_ext_controls ctrls = {0};
    ctrl.id = ESP_CAM_SENSOR_IOC_S_REG;
    ctrl.size = sizeof(rv);
    ctrl.p_u8 = (uint8_t *)&rv;
    ctrls.ctrl_class = V4L2_CTRL_CLASS_ESP_CAM_IOCTL;
    ctrls.count = 1;
    ctrls.controls = &ctrl;
    return ioctl(s_fd_cam, VIDIOC_S_EXT_CTRLS, &ctrls) == 0;
}

// Configure OV5647 optical exposure ceiling (Hardware Night Mode) and AGC gain ceiling per mode.
// Night Mode allows the sensor to stretch exposure automatically (up to ~2x VTS, ~44-66ms) ONLY
// when indoor lighting is dim, keeping full frame rate in bright rooms while boosting brightness
// optically without high-ISO noise.
static void configure_ov5647_sensor_profile(int32_t mode)
{
    if (s_fd_cam < 0 || !s_cam_ok) return;

    uint8_t vts_h = 0, vts_l = 0, ctrl00 = 0;
    uint32_t vts = 1100;
    if (ov5647_read_reg(0x380e, &vts_h) && ov5647_read_reg(0x380f, &vts_l)) {
        uint32_t parsed = ((uint32_t)vts_h << 8) | vts_l;
        if (parsed >= 500 && parsed <= 4000) {
            vts = parsed;
        }
    }

    if (ov5647_read_reg(0x3a00, &ctrl00)) {
        if (mode == 0) {
            ov5647_write_reg(0x3a00, (uint32_t)(ctrl00 & (uint8_t)~0x04));
        } else {
            uint32_t night_vts = (mode == 3) ? ((vts * 5U) / 2U) : (vts * 2U);
            if (night_vts < 1800U) night_vts = 1800U;
            if (night_vts > 2800U) night_vts = 2800U;
            uint8_t hi = (uint8_t)((night_vts >> 8) & 0xFF);
            uint8_t lo = (uint8_t)(night_vts & 0xFF);
            ov5647_write_reg(0x3a02, hi); // 60Hz max exposure
            ov5647_write_reg(0x3a03, lo);
            ov5647_write_reg(0x3a14, hi); // 50Hz max exposure
            ov5647_write_reg(0x3a15, lo);
            ov5647_write_reg(0x3a00, (uint32_t)(ctrl00 | 0x04));
        }
    }

    // Balanced AGC ceiling: 24x (0x0180) in Auto/Vivid, 36x (0x0240) in Low-Light, 32x (0x0200) Manual
    uint8_t agc_h = 0x01, agc_l = 0x80;
    if (mode == 3) {
        agc_h = 0x02; agc_l = 0x40;
    } else if (mode == 0) {
        agc_h = 0x02; agc_l = 0x00;
    }
    ov5647_write_reg(0x3a18, agc_h);
    ov5647_write_reg(0x3a19, agc_l);
}

// Hardware ISP Adaptive WDR 16-point Gamma (power-of-2 X deltas required by ESP32-P4 ISP)
static bool apply_isp_wdr_gamma(float strength)
{
    if (strength < 0.0f) strength = 0.0f;
    if (strength > 1.0f) strength = 1.0f;
    s_wdr_strength = strength;
    s_wdr_level = (int32_t)lroundf(strength * 10.0f);

    if (!s_cam_ok || !s_isp_gamma_supported || s_fd_isp < 0) {
        return false;
    }

    int32_t step = (int32_t)lroundf(strength * 20.0f);
    if (step == s_last_gamma_step) {
        return true;
    }

    static const uint8_t k_x[ISP_GAMMA_CURVE_POINTS_NUM] = {
        4, 8, 12, 16, 20, 24, 28, 32, 40, 48, 56, 64, 80, 96, 128, 255
    };
    static const uint8_t k_y_norm[ISP_GAMMA_CURVE_POINTS_NUM] = {
        12, 24, 35, 45, 54, 63, 71, 78, 92, 104, 115, 126, 145, 162, 190, 255
    };
    static const uint8_t k_y_wdr[ISP_GAMMA_CURVE_POINTS_NUM] = {
        22, 42, 59, 74, 87, 98, 108, 117, 132, 144, 155, 165, 181, 195, 216, 255
    };

    esp_video_isp_gamma_t gm = {0};
    gm.enable = true;
    float t = (float)step / 20.0f;
    uint8_t prev_y = 0;
    for (int i = 0; i < ISP_GAMMA_CURVE_POINTS_NUM; i++) {
        float yv = (1.0f - t) * (float)k_y_norm[i] + t * (float)k_y_wdr[i];
        int32_t yi = (int32_t)lroundf(yv);
        if (yi < (int32_t)prev_y) yi = (int32_t)prev_y;
        if (yi > 255) yi = 255;
        if (i == ISP_GAMMA_CURVE_POINTS_NUM - 1) yi = 255;
        gm.points[i].x = k_x[i];
        gm.points[i].y = (uint8_t)yi;
        prev_y = (uint8_t)yi;
    }

    if (v4l2_set_ext_ptr(s_fd_isp, V4L2_CID_USER_ESP_ISP_GAMMA, &gm, sizeof(gm))) {
        s_last_gamma_step = step;
        return true;
    }
    return false;
}

// =====================================================================
// Smart Image Modes (0=Manual, 1=Auto Dep, 2=Vivid, 3=Low-Light)
// =====================================================================
static void apply_image_mode(int32_t mode)
{
    if (mode < 0) mode = 0;
    if (mode > 3) mode = 3;
    s_image_mode = mode;

    if (!s_cam_ok) {
        return;
    }

    configure_ov5647_sensor_profile(mode);
    if (mode == 0) {
        return;
    }

    control_entry_t *rb_c = find_control("red_balance");
    control_entry_t *bb_c = find_control("blue_balance");
    control_entry_t *ex_c = find_control("exposure");
    if (rb_c && rb_c->supported && rb_c->cur_val >= 880 && rb_c->cur_val <= 1380) {
        s_auto_rb = (float)rb_c->cur_val;
    } else {
        s_auto_rb = 1050.0f;
    }
    if (bb_c && bb_c->supported && bb_c->cur_val >= 880 && bb_c->cur_val <= 1280) {
        s_auto_bb = (float)bb_c->cur_val;
    } else {
        s_auto_bb = 1020.0f;
    }
    if (ex_c && ex_c->supported && ex_c->cur_val >= 75 && ex_c->cur_val <= 185) {
        s_auto_exp = (float)ex_c->cur_val;
    } else {
        s_auto_exp = 105.0f;
    }

    set_control_if_supported("awb", 1);
    control_entry_t *ae_en = find_control("ae_enable");
    if (ae_en && ae_en->supported) {
        set_control_if_supported("ae_enable", ae_en->def_val);
    }

    control_entry_t *br = find_control("brightness");
    control_entry_t *cn = find_control("contrast");
    control_entry_t *st = find_control("saturation");
    control_entry_t *hu = find_control("hue");
    control_entry_t *sh = find_control("sharpness");

    if (mode == 1) {
        s_auto_br = 0.0f;
        if (br && br->supported) set_control_if_supported("brightness", 0);
        if (cn && cn->supported) set_control_if_supported("contrast", 124);
        if (st && st->supported) set_control_if_supported("saturation", 128);
        if (hu && hu->supported) set_control_if_supported("hue", hu->def_val);
        if (sh && sh->supported) set_control_if_supported("sharpness", sh->def_val);
        if (!s_user_isp_override) {
            apply_isp_denoise(10);
            apply_isp_sharpen(5);
        } else {
            apply_isp_denoise(s_denoise_level);
            apply_isp_sharpen(s_sharpen_level);
        }
        apply_isp_wdr_gamma(s_user_wdr_override ? ((float)s_wdr_level / 10.0f) : 0.65f);
    } else if (mode == 2) {
        s_auto_br = 0.0f;
        if (br && br->supported) set_control_if_supported("brightness", 0);
        if (cn && cn->supported) set_control_if_supported("contrast", 132);
        if (st && st->supported) set_control_if_supported("saturation", 138);
        if (hu && hu->supported) set_control_if_supported("hue", hu->def_val);
        if (sh && sh->supported) set_control_if_supported("sharpness", sh->def_val + 8);
        if (!s_user_isp_override) {
            apply_isp_denoise(9);
            apply_isp_sharpen(6);
        } else {
            apply_isp_denoise(s_denoise_level);
            apply_isp_sharpen(s_sharpen_level);
        }
        apply_isp_wdr_gamma(s_user_wdr_override ? ((float)s_wdr_level / 10.0f) : 0.55f);
    } else if (mode == 3) {
        s_auto_br = 2.0f;
        if (br && br->supported) set_control_if_supported("brightness", 2);
        if (cn && cn->supported) set_control_if_supported("contrast", 122);
        if (st && st->supported) set_control_if_supported("saturation", 120);
        if (hu && hu->supported) set_control_if_supported("hue", hu->def_val);
        if (sh && sh->supported) set_control_if_supported("sharpness", sh->def_val);
        if (!s_user_isp_override) {
            apply_isp_denoise(13);
            apply_isp_sharpen(4);
        } else {
            apply_isp_denoise(s_denoise_level);
            apply_isp_sharpen(s_sharpen_level);
        }
        apply_isp_wdr_gamma(s_user_wdr_override ? ((float)s_wdr_level / 10.0f) : 0.90f);
    }
}

// Fast (<0.1ms) Neutral-Gray AWB + Center-Weighted Highlight-Protected AE + Adaptive WDR Gamma
static void run_auto_awb_ae(const uint8_t *frame, uint32_t frame_bytes)
{
    if (s_image_mode == 0 || !s_cam_ok || frame == NULL || s_width < 64 || s_height < 64) {
        return;
    }

    s_auto_tick++;
    if ((s_auto_tick % 3) != 1) {
        return;
    }

    const uint32_t grid = 28;
    const uint32_t x0 = s_width / 10;
    const uint32_t x1 = (s_width * 9) / 10;
    const uint32_t y0 = s_height / 10;
    const uint32_t y1 = (s_height * 9) / 10;
    const uint32_t cx0 = (s_width * 2) / 10;
    const uint32_t cx1 = (s_width * 8) / 10;
    const uint32_t cy0 = (s_height * 2) / 10;
    const uint32_t cy1 = (s_height * 8) / 10;
    uint32_t dx = (x1 - x0) / grid;
    uint32_t dy = (y1 - y0) / grid;
    if (dx < 2) dx = 2;
    if (dy < 2) dy = 2;

    double sum_u = 0.0, sum_v = 0.0;
    double all_y = 0.0, center_y_sum = 0.0;
    uint32_t neutral_cnt = 0, all_cnt = 0, center_cnt = 0, hi_cnt = 0, sh_cnt = 0;

    if (s_pix_fmt == V4L2_PIX_FMT_UYVY || s_pix_fmt == V4L2_PIX_FMT_YUYV) {
        const uint32_t stride = s_width * 2;
        if (frame_bytes < stride * s_height) return;
        const bool is_uyvy = (s_pix_fmt == V4L2_PIX_FMT_UYVY);
        uint32_t step_x = dx & ~1U;
        if (step_x < 2) step_x = 2;

        for (uint32_t y = y0; y < y1; y += dy) {
            const uint8_t *row = frame + y * stride;
            const bool in_cy = (y >= cy0 && y <= cy1);
            for (uint32_t x = (x0 & ~1U); x < x1; x += step_x) {
                size_t off = (size_t)x * 2;
                int32_t u, yv, v;
                if (is_uyvy) {
                    u = row[off + 0];
                    yv = row[off + 1];
                    v = row[off + 2];
                } else {
                    yv = row[off + 0];
                    u = row[off + 1];
                    v = row[off + 3];
                }
                all_y += yv;
                all_cnt++;
                if (in_cy && x >= cx0 && x <= cx1) {
                    center_y_sum += yv;
                    center_cnt++;
                }
                if (yv >= 245) {
                    hi_cnt++;
                } else if (yv < 55) {
                    sh_cnt++;
                }
                if (yv >= 55 && yv <= 232 && (abs(u - 128) + abs(v - 128)) <= 28) {
                    sum_u += u;
                    sum_v += v;
                    neutral_cnt++;
                }
            }
        }
    } else if (s_pix_fmt == V4L2_PIX_FMT_RGB24) {
        const uint32_t stride = s_width * 3;
        if (frame_bytes < stride * s_height) return;
        for (uint32_t y = y0; y < y1; y += dy) {
            const uint8_t *row = frame + y * stride;
            const bool in_cy = (y >= cy0 && y <= cy1);
            for (uint32_t x = x0; x < x1; x += dx) {
                size_t off = (size_t)x * 3;
                float r = (float)row[off + 0];
                float g = (float)row[off + 1];
                float b = (float)row[off + 2];
                float yv = 0.299f * r + 0.587f * g + 0.114f * b;
                float u = 128.0f + 0.564f * (b - yv);
                float v = 128.0f + 0.713f * (r - yv);
                all_y += yv;
                all_cnt++;
                if (in_cy && x >= cx0 && x <= cx1) {
                    center_y_sum += yv;
                    center_cnt++;
                }
                if (yv >= 245.0f) {
                    hi_cnt++;
                } else if (yv < 55.0f) {
                    sh_cnt++;
                }
                if (yv >= 55.0f && yv <= 232.0f && (fabsf(u - 128.0f) + fabsf(v - 128.0f)) <= 28.0f) {
                    sum_u += u;
                    sum_v += v;
                    neutral_cnt++;
                }
            }
        }
    } else {
        return;
    }

    if (all_cnt == 0) return;

    float global_y = (float)(all_y / all_cnt);
    float center_y = (center_cnt > 0) ? (float)(center_y_sum / center_cnt) : global_y;
    float highlight_ratio = (float)hi_cnt / (float)all_cnt;
    float shadow_ratio = (float)sh_cnt / (float)all_cnt;

    // 1) Neutral-Gray AWB: allow red_balance up to 1380 to eliminate subtle green tint
    uint32_t min_neutral = (all_cnt * 4U) / 100U;
    if (min_neutral < 24U) min_neutral = 24U;

    if (neutral_cnt >= min_neutral) {
        float mean_u = (float)(sum_u / neutral_cnt);
        float mean_v = (float)(sum_v / neutral_cnt);
        float err_v = 128.0f - mean_v;
        float err_u = 128.0f - mean_u;
        if (fabsf(err_v) > 1.2f) {
            s_auto_rb += err_v * 5.5f;
        }
        if (fabsf(err_u) > 1.2f) {
            s_auto_bb += err_u * 5.0f;
        }
    } else {
        s_auto_rb += (1050.0f - s_auto_rb) * 0.08f;
        s_auto_bb += (1020.0f - s_auto_bb) * 0.08f;
    }

    if (s_auto_rb < 880.0f) s_auto_rb = 880.0f;
    if (s_auto_rb > 1380.0f) s_auto_rb = 1380.0f;
    if (s_auto_bb < 880.0f) s_auto_bb = 880.0f;
    if (s_auto_bb > 1280.0f) s_auto_bb = 1280.0f;

    control_entry_t *rb_c = find_control("red_balance");
    control_entry_t *bb_c = find_control("blue_balance");
    if (rb_c && rb_c->supported) {
        int32_t new_rb = (int32_t)lroundf(s_auto_rb);
        if (abs(new_rb - rb_c->cur_val) >= 6) {
            set_control_if_supported("red_balance", new_rb);
        }
    }
    if (bb_c && bb_c->supported) {
        int32_t new_bb = (int32_t)lroundf(s_auto_bb);
        if (abs(new_bb - bb_c->cur_val) >= 6) {
            set_control_if_supported("blue_balance", new_bb);
        }
    }

    // 2) Center-Weighted & Highlight-Protected AE for bright indoor faces
    float ae_min = 75.0f, ae_max = 155.0f, target_y = 122.0f;
    if (s_image_mode == 2) {
        ae_min = 80.0f; ae_max = 165.0f; target_y = 126.0f;
    } else if (s_image_mode == 3) {
        ae_min = 95.0f; ae_max = 185.0f; target_y = 134.0f;
    }

    if (s_highlight_protect && highlight_ratio > 0.12f) {
        float cut = (highlight_ratio - 0.12f) * 65.0f;
        if (cut > 12.0f) cut = 12.0f;
        target_y -= cut;
    }

    float center_weight = (center_y + 15.0f < global_y) ? 0.84f : 0.72f;
    float eff_y = center_weight * center_y + (1.0f - center_weight) * global_y;
    float err_y = target_y - eff_y;

    if (fabsf(err_y) > 4.0f) {
        s_auto_exp += err_y * 0.34f;
    }
    if (s_auto_exp < ae_min) s_auto_exp = ae_min;
    if (s_auto_exp > ae_max) s_auto_exp = ae_max;

    control_entry_t *ex_c = find_control("exposure");
    if (ex_c && ex_c->supported) {
        int32_t new_exp = (int32_t)lroundf(s_auto_exp);
        if (abs(new_exp - ex_c->cur_val) >= 3) {
            set_control_if_supported("exposure", new_exp);
        }
    }

    // 3) Adaptive WDR Hardware Gamma (lifts dark faces/shadows cleanly without noise)
    if (!s_user_wdr_override && s_isp_gamma_supported) {
        float desired_wdr = (s_auto_exp - 75.0f) / 70.0f;
        if (desired_wdr < 0.25f) desired_wdr = 0.25f;
        if (desired_wdr > 0.85f) desired_wdr = 0.85f;

        if (shadow_ratio > 0.22f || (global_y - center_y) > 12.0f) {
            desired_wdr += 0.25f;
        }
        if (s_image_mode == 3 && desired_wdr < 0.70f) {
            desired_wdr = 0.70f;
        }
        if (desired_wdr > 1.0f) desired_wdr = 1.0f;

        float next_wdr = s_wdr_strength + (desired_wdr - s_wdr_strength) * 0.25f;
        apply_isp_wdr_gamma(next_wdr);
    }
}

// =====================================================================
// Hardware JPEG Encoder Init
// =====================================================================
static bool init_hw_jpeg(void)
{
    if (s_jpeg_enc == NULL) {
        jpeg_encode_engine_cfg_t eng_cfg = {
            .intr_priority = 0,
            .timeout_ms = 250,
        };
        esp_err_t err = jpeg_new_encoder_engine(&eng_cfg, &s_jpeg_enc);
        if (err != ESP_OK) {
            snprintf(s_cam_error, sizeof(s_cam_error), "jpeg_new_encoder_engine failed: %s", esp_err_to_name(err));
            return false;
        }
    }

    if (s_jpeg_out_buf == NULL) {
        jpeg_encode_memory_alloc_cfg_t mem_cfg = {
            .buffer_direction = JPEG_ENC_ALLOC_OUTPUT_BUFFER,
        };
        const size_t try_sizes[] = {1024 * 1024, 768 * 1024, 512 * 1024};
        for (size_t i = 0; i < sizeof(try_sizes) / sizeof(try_sizes[0]); i++) {
            size_t alloc_sz = 0;
            void *ptr = jpeg_alloc_encoder_mem(try_sizes[i], &mem_cfg, &alloc_sz);
            if (ptr != NULL) {
                s_jpeg_out_buf = (uint8_t *)ptr;
                s_jpeg_out_cap = alloc_sz;
                break;
            }
        }
        if (s_jpeg_out_buf == NULL) {
            snprintf(s_cam_error, sizeof(s_cam_error), "jpeg_alloc_encoder_mem failed");
            return false;
        }
    }
    return true;
}

// =====================================================================
// Camera V4L2 Buffer & Pipeline Management
// =====================================================================
static void release_cam_buffers(void)
{
    for (uint32_t i = 0; i < s_cam_buf_count; i++) {
        if (s_cam_bufs[i].ptr != NULL && s_cam_bufs[i].ptr != MAP_FAILED) {
            munmap(s_cam_bufs[i].ptr, s_cam_bufs[i].len);
        }
        s_cam_bufs[i].ptr = NULL;
        s_cam_bufs[i].len = 0;
    }
    s_cam_buf_count = 0;

    if (s_fd_cam >= 0) {
        struct v4l2_requestbuffers req = {0};
        req.count = 0;
        req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        req.memory = V4L2_MEMORY_MMAP;
        ioctl(s_fd_cam, VIDIOC_REQBUFS, &req);
    }
}

static void deinit_camera(void)
{
    s_stream_enabled = false;
    if (s_streaming_started && s_fd_cam >= 0) {
        int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        ioctl(s_fd_cam, VIDIOC_STREAMOFF, &type);
    }
    s_streaming_started = false;
    release_cam_buffers();

    if (s_fd_cam >= 0) {
        close(s_fd_cam);
        s_fd_cam = -1;
    }
    if (s_fd_isp >= 0) {
        close(s_fd_isp);
        s_fd_isp = -1;
    }
    if (s_video_inited) {
        esp_video_deinit();
        s_video_inited = false;
    }
    s_cam_ok = false;
    s_ipa_active = false;
}

static void update_friendly_pix_fmt(uint32_t pf)
{
    s_pix_fmt_str[0] = (char)(pf & 0xFF);
    s_pix_fmt_str[1] = (char)((pf >> 8) & 0xFF);
    s_pix_fmt_str[2] = (char)((pf >> 16) & 0xFF);
    s_pix_fmt_str[3] = (char)((pf >> 24) & 0xFF);
    s_pix_fmt_str[4] = '\0';

    if (pf == V4L2_PIX_FMT_YUYV || pf == V4L2_PIX_FMT_UYVY) {
        strcpy(s_pix_fmt_friendly, "YUV422");
    } else if (pf == V4L2_PIX_FMT_RGB24) {
        strcpy(s_pix_fmt_friendly, "RGB888");
    } else if (pf == V4L2_PIX_FMT_RGB565) {
        strcpy(s_pix_fmt_friendly, "RGB565");
    } else if (pf == V4L2_PIX_FMT_GREY) {
        strcpy(s_pix_fmt_friendly, "GRAY8");
    } else {
        snprintf(s_pix_fmt_friendly, sizeof(s_pix_fmt_friendly), "%s", s_pix_fmt_str);
    }
}

static void refresh_sensor_metadata(void)
{
    esp_cam_sensor_format_t sfmt = {0};
    if (s_fd_cam >= 0 && ioctl(s_fd_cam, VIDIOC_G_SENSOR_FMT, &sfmt) == 0) {
        if (sfmt.name) {
            snprintf(s_sensor_fmt_name, sizeof(s_sensor_fmt_name), "%s", sfmt.name);
        }
        s_sensor_fps = sfmt.fps;
        s_mipi_clk = sfmt.mipi_info.mipi_clk;
        s_mipi_lanes = sfmt.mipi_info.lane_num;
    }

    s_enum_fmts[0] = '\0';
    for (uint32_t idx = 0; idx < 16 && s_fd_cam >= 0; idx++) {
        struct v4l2_fmtdesc fdesc = {0};
        fdesc.index = idx;
        fdesc.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        if (ioctl(s_fd_cam, VIDIOC_ENUM_FMT, &fdesc) != 0) {
            break;
        }
        char fourcc[5] = {
            (char)(fdesc.pixelformat & 0xFF),
            (char)((fdesc.pixelformat >> 8) & 0xFF),
            (char)((fdesc.pixelformat >> 16) & 0xFF),
            (char)((fdesc.pixelformat >> 24) & 0xFF),
            '\0'
        };
        if (s_enum_fmts[0] != '\0') {
            strncat(s_enum_fmts, ",", sizeof(s_enum_fmts) - strlen(s_enum_fmts) - 1);
        }
        strncat(s_enum_fmts, fourcc, sizeof(s_enum_fmts) - strlen(s_enum_fmts) - 1);
    }
}

static bool setup_v4l2_buffers_and_start(uint32_t requested_pf)
{
    if (s_fd_cam < 0) return false;

    struct v4l2_format fmt = {0};
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (ioctl(s_fd_cam, VIDIOC_G_FMT, &fmt) != 0) {
        snprintf(s_cam_error, sizeof(s_cam_error), "VIDIOC_G_FMT failed (errno=%d)", errno);
        return false;
    }

    const uint32_t try_fmts[] = {
        requested_pf,
        V4L2_PIX_FMT_UYVY,
        V4L2_PIX_FMT_YUYV,
        V4L2_PIX_FMT_RGB24,
        V4L2_PIX_FMT_RGB565,
        fmt.fmt.pix.pixelformat
    };
    bool fmt_ok = false;
    for (size_t i = 0; i < sizeof(try_fmts) / sizeof(try_fmts[0]); i++) {
        if (try_fmts[i] == 0) continue;
        fmt.fmt.pix.pixelformat = try_fmts[i];
        if (ioctl(s_fd_cam, VIDIOC_S_FMT, &fmt) == 0) {
            fmt_ok = true;
            break;
        }
    }
    if (!fmt_ok) {
        snprintf(s_cam_error, sizeof(s_cam_error), "VIDIOC_S_FMT failed (errno=%d)", errno);
        return false;
    }

    ioctl(s_fd_cam, VIDIOC_G_FMT, &fmt);
    s_width = fmt.fmt.pix.width;
    s_height = fmt.fmt.pix.height;
    s_pix_fmt = fmt.fmt.pix.pixelformat;
    update_friendly_pix_fmt(s_pix_fmt);

    struct v4l2_requestbuffers req = {0};
    req.count = CAM_BUF_COUNT;
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    req.memory = V4L2_MEMORY_MMAP;
    if (ioctl(s_fd_cam, VIDIOC_REQBUFS, &req) != 0 || req.count == 0) {
        snprintf(s_cam_error, sizeof(s_cam_error), "VIDIOC_REQBUFS failed (errno=%d)", errno);
        return false;
    }
    if (req.count > CAM_BUF_COUNT) req.count = CAM_BUF_COUNT;
    s_cam_buf_count = req.count;

    for (uint32_t i = 0; i < s_cam_buf_count; i++) {
        struct v4l2_buffer buf = {0};
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = i;
        if (ioctl(s_fd_cam, VIDIOC_QUERYBUF, &buf) != 0) {
            snprintf(s_cam_error, sizeof(s_cam_error), "VIDIOC_QUERYBUF[%u] failed", (unsigned)i);
            return false;
        }
        void *ptr = mmap(NULL, buf.length, PROT_READ | PROT_WRITE, MAP_SHARED, s_fd_cam, buf.m.offset);
        if (ptr == MAP_FAILED) {
            snprintf(s_cam_error, sizeof(s_cam_error), "mmap[%u] failed", (unsigned)i);
            return false;
        }
        s_cam_bufs[i].ptr = (uint8_t *)ptr;
        s_cam_bufs[i].len = buf.length;
    }

    for (uint32_t i = 0; i < s_cam_buf_count; i++) {
        struct v4l2_buffer buf = {0};
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = i;
        if (ioctl(s_fd_cam, VIDIOC_QBUF, &buf) != 0) {
            snprintf(s_cam_error, sizeof(s_cam_error), "VIDIOC_QBUF[%u] failed", (unsigned)i);
            return false;
        }
    }

    struct timeval dq_to = { .tv_sec = 0, .tv_usec = 25000 };
    ioctl(s_fd_cam, VIDIOC_S_DQBUF_TIMEOUT, &dq_to);

    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (ioctl(s_fd_cam, VIDIOC_STREAMON, &type) != 0) {
        snprintf(s_cam_error, sizeof(s_cam_error), "VIDIOC_STREAMON failed (errno=%d)", errno);
        return false;
    }
    s_streaming_started = true;
    return true;
}

static bool set_camera_pixel_format(uint32_t requested_pf)
{
    if (s_fd_cam < 0) return false;
    bool was_streaming = s_streaming_started;
    bool was_stream_enabled = s_stream_enabled;
    s_stream_enabled = false;

    if (was_streaming) {
        int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        ioctl(s_fd_cam, VIDIOC_STREAMOFF, &type);
        s_streaming_started = false;
    }
    release_cam_buffers();

    if (!setup_v4l2_buffers_and_start(requested_pf)) {
        return false;
    }
    refresh_sensor_metadata();
    s_stream_enabled = was_stream_enabled;
    return true;
}

static bool set_camera_resolution(uint32_t target_w, uint32_t target_h, char *err_msg, size_t err_cap)
{
    if (s_fd_cam < 0 || !s_cam_ok) {
        snprintf(err_msg, err_cap, "camera not initialized");
        return false;
    }
    if (s_width == target_w && s_height == target_h) {
        return true;
    }

    struct v4l2_sensor_format_enum found = {0};
    bool matched = false;
    for (uint32_t i = 0; i < 16; i++) {
        struct v4l2_sensor_format_enum ef = {0};
        ef.index = i;
        if (ioctl(s_fd_cam, VIDIOC_ENUM_SENSOR_FMT, &ef) != 0) {
            break;
        }
        if (ef.format.width == target_w && ef.format.height == target_h) {
            found = ef;
            matched = true;
            break;
        }
    }

    if (!matched) {
        snprintf(err_msg, err_cap, "resolution %ux%u not supported by sensor", (unsigned)target_w, (unsigned)target_h);
        return false;
    }

    bool was_stream_enabled = s_stream_enabled;
    uint32_t prev_pf = s_pix_fmt ? s_pix_fmt : V4L2_PIX_FMT_UYVY;
    s_stream_enabled = false;

    if (s_streaming_started) {
        int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        ioctl(s_fd_cam, VIDIOC_STREAMOFF, &type);
        s_streaming_started = false;
    }
    release_cam_buffers();

    if (ioctl(s_fd_cam, VIDIOC_S_SENSOR_FMT, &found.format) != 0) {
        int saved_err = errno;
        ESP_LOGW(TAG, "VIDIOC_S_SENSOR_FMT(%ux%u) failed errno=%d, restoring stream",
                 (unsigned)target_w, (unsigned)target_h, saved_err);
        setup_v4l2_buffers_and_start(prev_pf);
        s_stream_enabled = was_stream_enabled;
        snprintf(err_msg, err_cap, "VIDIOC_S_SENSOR_FMT failed (errno=%d)", saved_err);
        return false;
    }

    if (!setup_v4l2_buffers_and_start(prev_pf)) {
        snprintf(err_msg, err_cap, "%s", s_cam_error[0] ? s_cam_error : "re-init buffers failed");
        return false;
    }

    refresh_sensor_metadata();
    // Adjust FPS limit smoothly to match sensor capability if user hadn't capped lower
    if (found.format.fps > 0 && s_fps_limit > (int32_t)found.format.fps) {
        s_fps_limit = (int32_t)found.format.fps;
    } else if (found.format.fps > 0 && s_fps_limit == 30 && found.format.fps >= 45) {
        s_fps_limit = (int32_t)found.format.fps;
    }

    esp_log_level_set("esp_video", ESP_LOG_NONE);
    probe_controls();
    esp_log_level_set("esp_video", ESP_LOG_WARN);
    s_auto_rb = 1050.0f;
    s_auto_bb = 1020.0f;
    s_auto_exp = 105.0f;
    s_auto_br = 0.0f;
    set_control_if_supported("red_balance", (int32_t)s_auto_rb);
    set_control_if_supported("blue_balance", (int32_t)s_auto_bb);
    set_control_if_supported("exposure", (int32_t)s_auto_exp);
    set_control_if_supported("brightness", (int32_t)s_auto_br);
    apply_image_mode(s_image_mode);

    s_stream_enabled = was_stream_enabled;
    s_last_frame_sent_ms = 0;
    ESP_LOGI(TAG, "Resolution switched to %ux%u @ %u fps (%s)",
             (unsigned)s_width, (unsigned)s_height, (unsigned)s_sensor_fps, s_pix_fmt_friendly);
    return true;
}

static bool init_camera(void)
{
    deinit_camera();
    s_cam_error[0] = '\0';
    s_last_log[0] = '\0';
    s_ipa_log_summary[0] = '\0';
    s_enum_fmts[0] = '\0';

    if (!init_hw_jpeg()) {
        return false;
    }

    esp_video_init_csi_config_t csi_config = {
        .sccb_config = {
            .init_sccb = true,
            .i2c_config = {
                .port = CAM_I2C_PORT,
                .scl_pin = CAM_I2C_SCL_PIN,
                .sda_pin = CAM_I2C_SDA_PIN,
            },
            .freq = CAM_I2C_FREQ_HZ,
        },
        .reset_pin = CAM_RESET_PIN,
        .pwdn_pin = CAM_PWDN_PIN,
    };
    esp_video_init_config_t video_config = {
        .csi = &csi_config,
    };

    esp_log_level_set("esp_ipa", ESP_LOG_INFO);
    esp_log_level_set("esp_video", ESP_LOG_INFO);
    esp_log_level_set("ov5647", ESP_LOG_INFO);

    s_capture_init_logs = true;
    esp_err_t ret = esp_video_init(&video_config);
    s_capture_init_logs = false;

    if (ret != ESP_OK) {
        snprintf(s_cam_error, sizeof(s_cam_error),
                 "esp_video_init failed (%s). Last log: %s",
                 esp_err_to_name(ret), s_last_log[0] ? s_last_log : "none");
        return false;
    }
    s_video_inited = true;
    s_ipa_active = esp_video_isp_pipeline_is_initialized();

    s_fd_cam = open(ESP_VIDEO_MIPI_CSI_DEVICE_NAME, O_RDWR);
    if (s_fd_cam < 0) {
        snprintf(s_cam_error, sizeof(s_cam_error), "open %s failed (errno=%d)", ESP_VIDEO_MIPI_CSI_DEVICE_NAME, errno);
        deinit_camera();
        return false;
    }

    s_fd_isp = open(ESP_VIDEO_ISP1_DEVICE_NAME, O_RDWR);

    struct v4l2_capability cap = {0};
    if (ioctl(s_fd_cam, VIDIOC_QUERYCAP, &cap) == 0) {
        snprintf(s_driver_name, sizeof(s_driver_name), "%s", (const char *)cap.driver);
        snprintf(s_card_name, sizeof(s_card_name), "%s", (const char *)cap.card);
        snprintf(s_bus_info, sizeof(s_bus_info), "%s", (const char *)cap.bus_info);
    }

    refresh_sensor_metadata();

    // Native YUV422 (UYVY) -> Hardware JPEG Encoder (fastest, 24-bit accurate color)
    if (!setup_v4l2_buffers_and_start(V4L2_PIX_FMT_UYVY)) {
        deinit_camera();
        return false;
    }

    esp_log_level_set("esp_video", ESP_LOG_NONE);
    probe_controls();
    esp_log_level_set("esp_video", ESP_LOG_WARN);
    s_last_log[0] = '\0';

    s_cam_ok = true;

    // Seed initial neutral AWB & bounded AE, then apply Auto Dep defaults + Night Mode + Adaptive WDR Gamma
    s_auto_rb = 1050.0f;
    s_auto_bb = 1020.0f;
    s_auto_exp = 105.0f;
    s_auto_br = 0.0f;
    set_control_if_supported("red_balance", (int32_t)s_auto_rb);
    set_control_if_supported("blue_balance", (int32_t)s_auto_bb);
    set_control_if_supported("exposure", (int32_t)s_auto_exp);
    set_control_if_supported("brightness", (int32_t)s_auto_br);
    apply_image_mode(s_image_mode);

    ESP_LOGI(TAG, "Camera ready: %ux%u @ %u fps, fmt=%s (%s), IPA=%s, sensor=%s",
             (unsigned)s_width, (unsigned)s_height, (unsigned)s_sensor_fps,
             s_pix_fmt_friendly, s_pix_fmt_str,
             s_ipa_active ? "ON" : "OFF", s_sensor_fmt_name);
    return true;
}

// =====================================================================
// JSON State Builder (100% Compatible with pc_viewer.py)
// =====================================================================
static void add_int_param(cJSON *params, const char *name, int32_t mn, int32_t mx, int32_t st, int32_t df, int32_t val, const char *dev)
{
    cJSON *p = cJSON_AddObjectToObject(params, name);
    cJSON_AddBoolToObject(p, "supported", true);
    cJSON_AddStringToObject(p, "type", "int");
    cJSON_AddNumberToObject(p, "min", mn);
    cJSON_AddNumberToObject(p, "max", mx);
    cJSON_AddNumberToObject(p, "step", st);
    cJSON_AddNumberToObject(p, "default", df);
    cJSON_AddNumberToObject(p, "value", val);
    if (dev != NULL) {
        cJSON_AddStringToObject(p, "dev", dev);
    }
}

static void add_bool_param(cJSON *params, const char *name, int32_t df, int32_t val)
{
    cJSON *p = cJSON_AddObjectToObject(params, name);
    cJSON_AddBoolToObject(p, "supported", true);
    cJSON_AddStringToObject(p, "type", "bool");
    cJSON_AddNumberToObject(p, "min", 0);
    cJSON_AddNumberToObject(p, "max", 1);
    cJSON_AddNumberToObject(p, "step", 1);
    cJSON_AddNumberToObject(p, "default", df);
    cJSON_AddNumberToObject(p, "value", val);
}

static void append_state_fields(cJSON *doc)
{
    refresh_control_values();
    s_ipa_active = s_cam_ok ? esp_video_isp_pipeline_is_initialized() : false;
    transport_kind_t eff = get_effective_transport();

    cJSON_AddBoolToObject(doc, "cam_ok", s_cam_ok);
    cJSON_AddBoolToObject(doc, "stream", s_stream_enabled);
    cJSON_AddStringToObject(doc, "error", s_cam_ok ? "" : s_cam_error);
    cJSON_AddStringToObject(doc, "last_log", s_last_log);
    cJSON_AddBoolToObject(doc, "ipa_active", s_ipa_active);
    cJSON_AddStringToObject(doc, "ipa_logs", s_ipa_log_summary);
    cJSON_AddStringToObject(doc, "pixel_format", s_pix_fmt_friendly);
    cJSON_AddStringToObject(doc, "enum_formats", s_enum_fmts);
    cJSON_AddNumberToObject(doc, "image_mode", s_image_mode);
    cJSON_AddNumberToObject(doc, "auto_enhance", (s_image_mode > 0) ? 1 : 0);

    // Transport status
    cJSON_AddStringToObject(doc, "transport", transport_name(eff));
    cJSON_AddBoolToObject(doc, "usb_hs_ready", is_usb_hs_ready());
    cJSON_AddBoolToObject(doc, "usb_jtag_ready", is_usb_jtag_ready());
    cJSON_AddBoolToObject(doc, "dual_port", true);

    cJSON *sensor = cJSON_AddObjectToObject(doc, "sensor");
    cJSON_AddStringToObject(sensor, "driver", s_driver_name);
    cJSON_AddStringToObject(sensor, "card", s_card_name);
    cJSON_AddStringToObject(sensor, "bus_info", s_bus_info);
    cJSON_AddStringToObject(sensor, "format_name", s_sensor_fmt_name);
    cJSON_AddNumberToObject(sensor, "sensor_fps", s_sensor_fps);
    cJSON_AddNumberToObject(sensor, "mipi_clk", s_mipi_clk);
    cJSON_AddNumberToObject(sensor, "mipi_lanes", s_mipi_lanes);
    cJSON_AddNumberToObject(sensor, "i2c_port", (int)CAM_I2C_PORT);
    cJSON_AddNumberToObject(sensor, "sda_pin", CAM_I2C_SDA_PIN);
    cJSON_AddNumberToObject(sensor, "scl_pin", CAM_I2C_SCL_PIN);
    cJSON_AddNumberToObject(sensor, "i2c_freq", CAM_I2C_FREQ_HZ);

    char res_str[32];
    snprintf(res_str, sizeof(res_str), "%ux%u", (unsigned)s_width, (unsigned)s_height);

    cJSON *res = cJSON_AddObjectToObject(doc, "resolution");
    cJSON_AddNumberToObject(res, "width", s_width);
    cJSON_AddNumberToObject(res, "height", s_height);
    cJSON_AddStringToObject(res, "name", res_str);
    cJSON_AddStringToObject(res, "pix_fmt", s_pix_fmt_str);
    cJSON_AddStringToObject(res, "pixel_format", s_pix_fmt_friendly);

    cJSON *sup_res = cJSON_AddArrayToObject(doc, "supported_resolutions");
    if (s_fd_cam >= 0) {
        for (uint32_t i = 0; i < 16; i++) {
            struct v4l2_sensor_format_enum ef = {0};
            ef.index = i;
            if (ioctl(s_fd_cam, VIDIOC_ENUM_SENSOR_FMT, &ef) != 0) break;
            char item[32];
            snprintf(item, sizeof(item), "%ux%u", (unsigned)ef.format.width, (unsigned)ef.format.height);
            cJSON_AddItemToArray(sup_res, cJSON_CreateString(item));
        }
    }

    cJSON *stats = cJSON_AddObjectToObject(doc, "stats");
    cJSON_AddNumberToObject(stats, "frames_captured", s_frames_captured);
    cJSON_AddNumberToObject(stats, "frames_sent", s_frames_sent);
    cJSON_AddNumberToObject(stats, "frames_dropped", s_frames_dropped);
    cJSON_AddNumberToObject(stats, "last_jpeg_bytes", s_last_jpeg_size);
    cJSON_AddNumberToObject(stats, "last_encode_us", s_last_encode_us);
    cJSON_AddNumberToObject(stats, "free_psram", (uint32_t)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    cJSON_AddNumberToObject(stats, "free_heap", (uint32_t)esp_get_free_heap_size());

    cJSON *cfg = cJSON_AddObjectToObject(doc, "config");
    cJSON_AddNumberToObject(cfg, "jpeg_quality", s_jpeg_quality);
    cJSON_AddNumberToObject(cfg, "fps_limit", s_fps_limit);
    cJSON_AddNumberToObject(cfg, "pixel_reverse", s_pixel_reverse ? 1 : 0);
    cJSON_AddNumberToObject(cfg, "image_mode", s_image_mode);
    cJSON_AddNumberToObject(cfg, "auto_enhance", (s_image_mode > 0) ? 1 : 0);
    cJSON_AddNumberToObject(cfg, "denoise", s_denoise_level);
    cJSON_AddNumberToObject(cfg, "sharpen", s_sharpen_level);
    cJSON_AddNumberToObject(cfg, "wdr", s_wdr_level);
    cJSON_AddNumberToObject(cfg, "highlight_protect", s_highlight_protect ? 1 : 0);
    cJSON_AddStringToObject(cfg, "resolution", res_str);

    cJSON *params = cJSON_AddObjectToObject(doc, "params");
    add_int_param(params, "image_mode", 0, 3, 1, 1, s_image_mode, NULL);
    add_int_param(params, "jpeg_quality", 10, 95, 1, 85, s_jpeg_quality, NULL);
    add_int_param(params, "fps_limit", 1, 50, 1, 45, s_fps_limit, NULL);
    add_bool_param(params, "pixel_reverse", 0, s_pixel_reverse ? 1 : 0);
    add_bool_param(params, "highlight_protect", 1, s_highlight_protect ? 1 : 0);

    if (s_isp_bf_supported) {
        add_int_param(params, "denoise", 0, 20, 1, 10, s_denoise_level, "isp");
    } else {
        cJSON *p = cJSON_AddObjectToObject(params, "denoise");
        cJSON_AddBoolToObject(p, "supported", false);
    }

    if (s_isp_sharpen_supported) {
        add_int_param(params, "sharpen", 0, 10, 1, 5, s_sharpen_level, "isp");
    } else {
        cJSON *p = cJSON_AddObjectToObject(params, "sharpen");
        cJSON_AddBoolToObject(p, "supported", false);
    }

    if (s_isp_gamma_supported) {
        add_int_param(params, "wdr", 0, 10, 1, 6, s_wdr_level, "isp");
    } else {
        cJSON *p = cJSON_AddObjectToObject(params, "wdr");
        cJSON_AddBoolToObject(p, "supported", false);
    }

    for (size_t i = 0; i < NUM_CONTROLS; i++) {
        const control_entry_t *e = &s_controls[i];
        cJSON *p = cJSON_AddObjectToObject(params, e->name);
        cJSON_AddBoolToObject(p, "supported", e->supported);
        if (e->supported) {
            cJSON_AddStringToObject(p, "type", e->is_bool ? "bool" : "int");
            cJSON_AddNumberToObject(p, "min", e->min_val);
            cJSON_AddNumberToObject(p, "max", e->max_val);
            cJSON_AddNumberToObject(p, "step", e->step);
            cJSON_AddNumberToObject(p, "default", e->def_val);
            cJSON_AddNumberToObject(p, "value", e->cur_val);
            cJSON_AddStringToObject(p, "dev", (e->target_fd == 0) ? "cam" : "isp");
            cJSON_AddNumberToObject(cfg, e->name, e->cur_val);
        }
    }
}

static void send_info_to(transport_kind_t t, const char *type_str)
{
    cJSON *doc = cJSON_CreateObject();
    if (!doc) return;
    cJSON_AddStringToObject(doc, "type", type_str);
    cJSON_AddBoolToObject(doc, "ok", true);
    append_state_fields(doc);
    send_json_packet_to(t, doc);
    cJSON_Delete(doc);
}

// =====================================================================
// Command Handlers
// =====================================================================
static bool apply_param(const char *param, int32_t value, char *err_msg, size_t err_cap)
{
    if (strcmp(param, "jpeg_quality") == 0) {
        if (value < 10) value = 10;
        if (value > 95) value = 95;
        s_jpeg_quality = value;
        return true;
    }
    if (strcmp(param, "fps_limit") == 0) {
        if (value < 1) value = 1;
        if (value > 50) value = 50;
        s_fps_limit = value;
        return true;
    }
    if (strcmp(param, "pixel_reverse") == 0) {
        s_pixel_reverse = (value != 0);
        return true;
    }
    if (strcmp(param, "highlight_protect") == 0) {
        s_highlight_protect = (value != 0);
        return true;
    }
    if (strcmp(param, "image_mode") == 0 || strcmp(param, "auto_enhance") == 0) {
        if (value < 0) value = 0;
        if (value > 3) value = 3;
        s_user_isp_override = false;
        s_user_wdr_override = false;
        apply_image_mode(value);
        return true;
    }
    if (strcmp(param, "wdr") == 0) {
        if (!s_cam_ok || !s_isp_gamma_supported) {
            snprintf(err_msg, err_cap, "ISP WDR Gamma not supported");
            return false;
        }
        if (value < 0) value = 0;
        if (value > 10) value = 10;
        s_user_wdr_override = true;
        if (!apply_isp_wdr_gamma((float)value / 10.0f)) {
            snprintf(err_msg, err_cap, "ioctl failed for wdr (errno=%d)", errno);
            return false;
        }
        return true;
    }
    if (strcmp(param, "denoise") == 0) {
        if (!s_cam_ok || !s_isp_bf_supported) {
            snprintf(err_msg, err_cap, "ISP Bayer Filter denoise not supported");
            return false;
        }
        s_user_isp_override = true;
        if (!apply_isp_denoise(value)) {
            snprintf(err_msg, err_cap, "ioctl failed for denoise (errno=%d)", errno);
            return false;
        }
        return true;
    }
    if (strcmp(param, "sharpen") == 0) {
        if (!s_cam_ok || !s_isp_sharpen_supported) {
            snprintf(err_msg, err_cap, "ISP Sharpen not supported");
            return false;
        }
        s_user_isp_override = true;
        if (!apply_isp_sharpen(value)) {
            snprintf(err_msg, err_cap, "ioctl failed for sharpen (errno=%d)", errno);
            return false;
        }
        return true;
    }

    if (!s_cam_ok) {
        snprintf(err_msg, err_cap, "camera not initialized");
        return false;
    }

    control_entry_t *e = find_control(param);
    if (e == NULL) {
        snprintf(err_msg, err_cap, "unknown param: %s", param);
        return false;
    }
    if (!e->supported) {
        snprintf(err_msg, err_cap, "param not supported by sensor/ISP: %s", param);
        return false;
    }

    if (strcmp(param, "red_balance") == 0 || strcmp(param, "blue_balance") == 0 ||
        strcmp(param, "exposure") == 0 || strcmp(param, "exposure_time") == 0 ||
        strcmp(param, "gain") == 0 || strcmp(param, "brightness") == 0) {
        s_image_mode = 0;
    }

    if (e->max_val > e->min_val) {
        if (value < e->min_val) value = e->min_val;
        if (value > e->max_val) value = e->max_val;
    }
    int fd = (e->target_fd == 0) ? s_fd_cam : s_fd_isp;
    if (!v4l2_set_ctrl(fd, e->active_cid, value)) {
        snprintf(err_msg, err_cap, "ioctl failed for %s (errno=%d)", param, errno);
        return false;
    }
    if (e->readable) {
        int32_t readback = value;
        e->cur_val = v4l2_get_ctrl(fd, e->active_cid, &readback) ? readback : value;
    } else {
        e->cur_val = value;
    }
    return true;
}

static void handle_json_command(transport_kind_t src_port, const char *line)
{
    while (*line == ' ' || *line == '\t') {
        line++;
    }
    if (*line != '{') {
        return;
    }

    if (src_port == TRANSPORT_USB_OTG_HS || is_usb_hs_ready()) {
        if (src_port == TRANSPORT_USB_OTG_HS) {
            s_hs_cmd_seen = true;
        }
        s_active_transport = TRANSPORT_USB_OTG_HS;
        s_jtag_binary_mode = false;
    } else {
        s_active_transport = TRANSPORT_USB_JTAG_FS;
        s_jtag_binary_mode = true;
    }

    cJSON *req = cJSON_Parse(line);
    if (req == NULL) {
        cJSON *resp = cJSON_CreateObject();
        if (resp) {
            cJSON_AddStringToObject(resp, "type", "error");
            cJSON_AddBoolToObject(resp, "ok", false);
            cJSON_AddStringToObject(resp, "error", "json_parse_error");
            send_json_packet_to(src_port, resp);
            cJSON_Delete(resp);
        }
        return;
    }

    const cJSON *cmd_item = cJSON_GetObjectItemCaseSensitive(req, "cmd");
    const char *cmd = (cJSON_IsString(cmd_item) && cmd_item->valuestring) ? cmd_item->valuestring : "";

    if (strcmp(cmd, "get_info") == 0) {
        send_info_to(src_port, "info");
        cJSON_Delete(req);
        return;
    }

    if (strcmp(cmd, "stream") == 0) {
        const cJSON *en_item = cJSON_GetObjectItemCaseSensitive(req, "enable");
        bool enable = cJSON_IsBool(en_item) ? cJSON_IsTrue(en_item) : (cJSON_IsNumber(en_item) && en_item->valueint != 0);

        cJSON *resp = cJSON_CreateObject();
        cJSON_AddStringToObject(resp, "type", "ack");
        cJSON_AddStringToObject(resp, "cmd", "stream");
        if (enable && !s_cam_ok) {
            s_stream_enabled = false;
            cJSON_AddBoolToObject(resp, "ok", false);
            cJSON_AddStringToObject(resp, "error", s_cam_error[0] ? s_cam_error : "camera not initialized");
        } else {
            s_stream_enabled = enable;
            s_last_frame_sent_ms = 0;
            cJSON_AddBoolToObject(resp, "ok", true);
        }
        append_state_fields(resp);
        send_json_packet_to(src_port, resp);
        cJSON_Delete(resp);
        cJSON_Delete(req);
        return;
    }

    if (strcmp(cmd, "set") == 0) {
        const cJSON *param_item = cJSON_GetObjectItemCaseSensitive(req, "param");
        const cJSON *val_item = cJSON_GetObjectItemCaseSensitive(req, "value");
        const char *param = (cJSON_IsString(param_item) && param_item->valuestring) ? param_item->valuestring : "";
        int32_t val = 0;
        if (cJSON_IsBool(val_item)) {
            val = cJSON_IsTrue(val_item) ? 1 : 0;
        } else if (cJSON_IsNumber(val_item)) {
            val = (int32_t)lround(val_item->valuedouble);
        }

        char err_msg[128] = "";
        bool ok = apply_param(param, val, err_msg, sizeof(err_msg));

        cJSON *resp = cJSON_CreateObject();
        cJSON_AddStringToObject(resp, "type", "ack");
        cJSON_AddStringToObject(resp, "cmd", "set");
        cJSON_AddStringToObject(resp, "param", param);
        cJSON_AddBoolToObject(resp, "ok", ok);
        if (!ok) {
            cJSON_AddStringToObject(resp, "error", err_msg);
        }
        append_state_fields(resp);
        send_json_packet_to(src_port, resp);
        cJSON_Delete(resp);
        cJSON_Delete(req);
        return;
    }

    if (strcmp(cmd, "set_resolution") == 0) {
        uint32_t w = 0, h = 0;
        const cJSON *res_item = cJSON_GetObjectItemCaseSensitive(req, "resolution");
        if (cJSON_IsString(res_item) && res_item->valuestring) {
            unsigned pw = 0, ph = 0;
            if (sscanf(res_item->valuestring, "%ux%u", &pw, &ph) == 2 ||
                sscanf(res_item->valuestring, "%uX%u", &pw, &ph) == 2) {
                w = pw;
                h = ph;
            }
        } else {
            const cJSON *w_item = cJSON_GetObjectItemCaseSensitive(req, "width");
            const cJSON *h_item = cJSON_GetObjectItemCaseSensitive(req, "height");
            if (cJSON_IsNumber(w_item) && cJSON_IsNumber(h_item)) {
                w = (uint32_t)w_item->valueint;
                h = (uint32_t)h_item->valueint;
            }
        }

        char err_msg[256] = "";
        bool ok = false;
        if (w == 0 || h == 0) {
            snprintf(err_msg, sizeof(err_msg), "invalid resolution format (expected e.g. 1280x960)");
        } else {
            ok = set_camera_resolution(w, h, err_msg, sizeof(err_msg));
        }

        cJSON *resp = cJSON_CreateObject();
        cJSON_AddStringToObject(resp, "type", "ack");
        cJSON_AddStringToObject(resp, "cmd", "set_resolution");
        cJSON_AddBoolToObject(resp, "ok", ok);
        if (!ok) {
            cJSON_AddStringToObject(resp, "error", err_msg);
        }
        append_state_fields(resp);
        send_json_packet_to(src_port, resp);
        cJSON_Delete(resp);
        cJSON_Delete(req);
        return;
    }

    if (strcmp(cmd, "set_format") == 0) {
        const cJSON *fmt_item = cJSON_GetObjectItemCaseSensitive(req, "format");
        const char *fmt_req = (cJSON_IsString(fmt_item) && fmt_item->valuestring) ? fmt_item->valuestring : "UYVY";
        bool ok = false;
        if (s_cam_ok) {
            if (strcmp(fmt_req, "RGB888") == 0 || strcmp(fmt_req, "RGB24") == 0 || strcmp(fmt_req, "RGB3") == 0) {
                ok = set_camera_pixel_format(V4L2_PIX_FMT_RGB24);
            } else if (strcmp(fmt_req, "RGB565") == 0 || strcmp(fmt_req, "RGBP") == 0) {
                ok = set_camera_pixel_format(V4L2_PIX_FMT_RGB565);
            } else {
                ok = set_camera_pixel_format(V4L2_PIX_FMT_UYVY) || set_camera_pixel_format(V4L2_PIX_FMT_YUYV);
            }
            if (ok) {
                apply_image_mode(s_image_mode);
            }
        }
        cJSON *resp = cJSON_CreateObject();
        cJSON_AddStringToObject(resp, "type", "ack");
        cJSON_AddStringToObject(resp, "cmd", "set_format");
        cJSON_AddBoolToObject(resp, "ok", ok);
        if (!ok) {
            cJSON_AddStringToObject(resp, "error", "set_format failed");
        }
        append_state_fields(resp);
        send_json_packet_to(src_port, resp);
        cJSON_Delete(resp);
        cJSON_Delete(req);
        return;
    }

    if (strcmp(cmd, "reset_defaults") == 0) {
        s_jpeg_quality = 85;
        s_fps_limit = (s_sensor_fps > 0) ? (int32_t)s_sensor_fps : 45;
        s_pixel_reverse = false;
        s_highlight_protect = true;
        s_image_mode = 1;
        s_user_isp_override = false;
        s_user_wdr_override = false;
        s_denoise_level = 10;
        s_sharpen_level = 5;
        s_wdr_level = 6;
        if (s_cam_ok) {
            for (size_t i = 0; i < NUM_CONTROLS; i++) {
                control_entry_t *e = &s_controls[i];
                if (!e->supported) continue;
                if (strcmp(e->name, "red_balance") == 0 || strcmp(e->name, "blue_balance") == 0 ||
                    strcmp(e->name, "exposure") == 0 || strcmp(e->name, "exposure_time") == 0 ||
                    strcmp(e->name, "gain") == 0 || strcmp(e->name, "brightness") == 0) {
                    continue;
                }
                int fd = (e->target_fd == 0) ? s_fd_cam : s_fd_isp;
                if (v4l2_set_ctrl(fd, e->active_cid, e->def_val)) {
                    if (e->readable) {
                        int32_t rb = e->def_val;
                        e->cur_val = v4l2_get_ctrl(fd, e->active_cid, &rb) ? rb : e->def_val;
                    } else {
                        e->cur_val = e->def_val;
                    }
                }
            }
            s_auto_rb = 1050.0f;
            s_auto_bb = 1020.0f;
            s_auto_exp = 105.0f;
            s_auto_br = 0.0f;
            set_control_if_supported("red_balance", (int32_t)s_auto_rb);
            set_control_if_supported("blue_balance", (int32_t)s_auto_bb);
            set_control_if_supported("exposure", (int32_t)s_auto_exp);
            set_control_if_supported("brightness", (int32_t)s_auto_br);
            apply_image_mode(1);
        }
        cJSON *resp = cJSON_CreateObject();
        cJSON_AddStringToObject(resp, "type", "ack");
        cJSON_AddStringToObject(resp, "cmd", "reset_defaults");
        cJSON_AddBoolToObject(resp, "ok", true);
        append_state_fields(resp);
        send_json_packet_to(src_port, resp);
        cJSON_Delete(resp);
        cJSON_Delete(req);
        return;
    }

    if (strcmp(cmd, "reinit_cam") == 0) {
        bool ok = init_camera();
        cJSON *resp = cJSON_CreateObject();
        cJSON_AddStringToObject(resp, "type", "ack");
        cJSON_AddStringToObject(resp, "cmd", "reinit_cam");
        cJSON_AddBoolToObject(resp, "ok", ok);
        if (!ok) {
            cJSON_AddStringToObject(resp, "error", s_cam_error);
        }
        append_state_fields(resp);
        send_json_packet_to(src_port, resp);
        cJSON_Delete(resp);
        cJSON_Delete(req);
        return;
    }

    cJSON *resp = cJSON_CreateObject();
    if (resp) {
        char msg[96];
        snprintf(msg, sizeof(msg), "unknown cmd: %s", cmd);
        cJSON_AddStringToObject(resp, "type", "error");
        cJSON_AddBoolToObject(resp, "ok", false);
        cJSON_AddStringToObject(resp, "error", msg);
        send_json_packet_to(src_port, resp);
        cJSON_Delete(resp);
    }
    cJSON_Delete(req);
}

// =====================================================================
// USB CDC & JTAG RX Callbacks / Polling
// =====================================================================
static void push_cmd_line(transport_kind_t src, const char *line)
{
    portENTER_CRITICAL(&s_cmd_spinlock);
    uint8_t next = (uint8_t)((s_cmd_head + 1) % CMD_QUEUE_SIZE);
    if (next != s_cmd_tail) {
        snprintf(s_cmd_ring[s_cmd_head], CMD_LINE_MAX, "%s", line);
        s_cmd_ring_src[s_cmd_head] = src;
        s_cmd_head = next;
    }
    portEXIT_CRITICAL(&s_cmd_spinlock);
}

static void cdc_rx_callback(int itf, cdcacm_event_t *event)
{
    (void)event;
    uint8_t buf[256];
    size_t rx_len = 0;
    while (tinyusb_cdcacm_read((tinyusb_cdcacm_itf_t)itf, buf, sizeof(buf), &rx_len) == ESP_OK && rx_len > 0) {
        for (size_t i = 0; i < rx_len; i++) {
            char c = (char)buf[i];
            if (c == '\r') continue;
            if (c == '\n') {
                s_hs_rx_line[s_hs_rx_len] = '\0';
                if (s_hs_rx_len > 0) {
                    push_cmd_line(TRANSPORT_USB_OTG_HS, s_hs_rx_line);
                }
                s_hs_rx_len = 0;
            } else if (s_hs_rx_len < CMD_LINE_MAX - 1) {
                s_hs_rx_line[s_hs_rx_len++] = c;
            }
        }
    }
}

static void cdc_line_state_callback(int itf, cdcacm_event_t *event)
{
    (void)itf;
    if (event->line_state_changed_data.dtr) {
        s_active_transport = TRANSPORT_USB_OTG_HS;
        s_jtag_binary_mode = false;
    } else {
        s_hs_boot_sent = false;
        s_hs_cmd_seen = false;
    }
}

static void poll_usb_jtag_rx(void)
{
    if (!usb_serial_jtag_is_driver_installed()) {
        return;
    }
    uint8_t buf[128];
    int n = usb_serial_jtag_read_bytes(buf, sizeof(buf), 0);
    while (n > 0) {
        for (int i = 0; i < n; i++) {
            char c = (char)buf[i];
            if (c == '\r') continue;
            if (c == '\n') {
                s_jtag_rx_line[s_jtag_rx_len] = '\0';
                if (s_jtag_rx_len > 0) {
                    push_cmd_line(TRANSPORT_USB_JTAG_FS, s_jtag_rx_line);
                }
                s_jtag_rx_len = 0;
            } else if (s_jtag_rx_len < CMD_LINE_MAX - 1) {
                s_jtag_rx_line[s_jtag_rx_len++] = c;
            }
        }
        n = usb_serial_jtag_read_bytes(buf, sizeof(buf), 0);
    }
}

static void drain_cmd_queue(void)
{
    static char line[CMD_LINE_MAX];
    while (true) {
        transport_kind_t src = TRANSPORT_NONE;
        bool has_item = false;

        portENTER_CRITICAL(&s_cmd_spinlock);
        if (s_cmd_tail != s_cmd_head) {
            memcpy(line, s_cmd_ring[s_cmd_tail], sizeof(line));
            src = s_cmd_ring_src[s_cmd_tail];
            s_cmd_tail = (uint8_t)((s_cmd_tail + 1) % CMD_QUEUE_SIZE);
            has_item = true;
        }
        portEXIT_CRITICAL(&s_cmd_spinlock);

        if (!has_item) break;
        handle_json_command(src, line);
    }
}

// =====================================================================
// Frame Capture + Auto AWB/AE + Hardware JPEG Encode
// =====================================================================
static void process_video_frame(void)
{
    if (!s_cam_ok || !s_streaming_started || s_fd_cam < 0) return;

    struct v4l2_buffer buf = {0};
    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buf.memory = V4L2_MEMORY_MMAP;
    if (ioctl(s_fd_cam, VIDIOC_DQBUF, &buf) != 0) {
        return;
    }

    uint32_t idx = buf.index;
    if (idx >= s_cam_buf_count) {
        return;
    }

    s_frames_captured++;

    // Closed-loop Gray-World AWB + Gentle Sensor-First AE
    run_auto_awb_ae(s_cam_bufs[idx].ptr, buf.bytesused);

    uint32_t now_ms = millis_now();
    uint32_t interval_ms = (s_fps_limit > 0) ? (1000U / (uint32_t)s_fps_limit) : 0U;

    if (s_stream_enabled && (s_last_frame_sent_ms == 0 || (now_ms - s_last_frame_sent_ms) >= interval_ms)) {
        jpeg_enc_input_format_t src_fmt = JPEG_ENCODE_IN_FORMAT_RGB565;
        jpeg_down_sampling_type_t sub_sample = JPEG_DOWN_SAMPLING_YUV420;

        if (s_pix_fmt == V4L2_PIX_FMT_YUYV || s_pix_fmt == V4L2_PIX_FMT_UYVY) {
            src_fmt = JPEG_ENCODE_IN_FORMAT_YUV422;
            sub_sample = JPEG_DOWN_SAMPLING_YUV422;
        } else if (s_pix_fmt == V4L2_PIX_FMT_RGB24) {
            src_fmt = JPEG_ENCODE_IN_FORMAT_RGB888;
            sub_sample = JPEG_DOWN_SAMPLING_YUV420;
        } else if (s_pix_fmt == V4L2_PIX_FMT_GREY) {
            src_fmt = JPEG_ENCODE_IN_FORMAT_GRAY;
            sub_sample = JPEG_DOWN_SAMPLING_GRAY;
        }

        jpeg_encode_cfg_t enc_cfg = {
            .height = s_height,
            .width = s_width,
            .src_type = src_fmt,
            .sub_sample = sub_sample,
            .image_quality = (uint32_t)s_jpeg_quality,
            .pixel_reverse = s_pixel_reverse,
        };

        uint32_t out_size = 0;
        uint32_t t0 = micros_now();
        esp_err_t err = jpeg_encoder_process(
            s_jpeg_enc,
            &enc_cfg,
            s_cam_bufs[idx].ptr,
            buf.bytesused,
            s_jpeg_out_buf,
            (uint32_t)s_jpeg_out_cap,
            &out_size
        );
        uint32_t dt_us = micros_now() - t0;

        // Re-queue V4L2 buffer immediately before USB TX
        if (ioctl(s_fd_cam, VIDIOC_QBUF, &buf) != 0) {
            snprintf(s_cam_error, sizeof(s_cam_error), "VIDIOC_QBUF failed (errno=%d)", errno);
        }

        if (err == ESP_OK && out_size > 0) {
            s_last_encode_us = dt_us;
            s_last_jpeg_size = out_size;
            if (send_jpeg_packet(s_jpeg_out_buf, out_size, (uint16_t)s_width, (uint16_t)s_height, now_ms)) {
                s_last_frame_sent_ms = now_ms;
                s_frames_sent++;
            } else {
                s_frames_dropped++;
            }
        } else {
            s_frames_dropped++;
            snprintf(s_cam_error, sizeof(s_cam_error), "jpeg_encoder_process err=%s", esp_err_to_name(err));
        }
        return;
    }

    if (ioctl(s_fd_cam, VIDIOC_QBUF, &buf) != 0) {
        snprintf(s_cam_error, sizeof(s_cam_error), "VIDIOC_QBUF failed (errno=%d)", errno);
    }
}

// =====================================================================
// USB-Serial/JTAG + TinyUSB Initialization
// =====================================================================
static void init_usb_transports(void)
{
    s_tx_mutex = xSemaphoreCreateMutex();

    // Install interrupt-driven USB-Serial/JTAG driver so COM16 works for both
    // ESP_LOG debug output AND optional fallback binary streaming
    usb_serial_jtag_driver_config_t jtag_cfg = {
        .tx_buffer_size = 32768,
        .rx_buffer_size = 4096,
    };
    if (usb_serial_jtag_driver_install(&jtag_cfg) == ESP_OK) {
        usb_serial_jtag_vfs_use_driver();
    }

    s_prev_vprintf = esp_log_set_vprintf(captured_esp_log_vprintf);

    // Install TinyUSB High-Speed (480 Mbps on ESP32-P4 USB OTG 2.0 UTMI PHY)
    const tinyusb_config_t tusb_cfg = TINYUSB_DEFAULT_CONFIG();
    ESP_ERROR_CHECK(tinyusb_driver_install(&tusb_cfg));

    tinyusb_config_cdcacm_t acm_cfg = {
        .cdc_port = TINYUSB_CDC_ACM_0,
        .callback_rx = &cdc_rx_callback,
        .callback_rx_wanted_char = NULL,
        .callback_line_state_changed = &cdc_line_state_callback,
        .callback_line_coding_changed = NULL,
    };
    ESP_ERROR_CHECK(tinyusb_cdcacm_init(&acm_cfg));

    ESP_LOGI(TAG, "TinyUSB High-Speed CDC initialized (TX FIFO=%d B, RX=%d B)",
             CONFIG_TINYUSB_CDC_TX_BUFSIZE, CONFIG_TINYUSB_CDC_RX_BUFSIZE);
}

void app_main(void)
{
    init_usb_transports();

    ESP_LOGI(TAG, "Guition JC-ESP32P4-M3-DEV OV5647 Pro starting (PSRAM free: %u B)",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));

    init_camera();

    vTaskDelay(pdMS_TO_TICKS(150));
    if (is_usb_hs_ready()) {
        s_active_transport = TRANSPORT_USB_OTG_HS;
        send_info_to(TRANSPORT_USB_OTG_HS, "boot");
        s_hs_boot_sent = true;
    }

    while (1) {
        if (!s_hs_boot_sent && is_usb_hs_ready()) {
            s_hs_boot_sent = true;
            s_active_transport = TRANSPORT_USB_OTG_HS;
            s_jtag_binary_mode = false;
            send_info_to(TRANSPORT_USB_OTG_HS, "boot");
        }
        if (!s_jtag_boot_sent && is_usb_jtag_ready() && s_jtag_binary_mode) {
            s_jtag_boot_sent = true;
            send_info_to(TRANSPORT_USB_JTAG_FS, "boot");
        }

        poll_usb_jtag_rx();
        drain_cmd_queue();
        process_video_frame();

        if (!s_cam_ok) {
            vTaskDelay(pdMS_TO_TICKS(5));
        } else if (!s_stream_enabled) {
            vTaskDelay(pdMS_TO_TICKS(2));
        }
    }
}
