#include <Arduino.h>
#include <ArduinoJson.h>
#include <ESP_Video.h>
#include "HWCDC.h"
#if !ARDUINO_USB_MODE && ARDUINO_USB_CDC_ON_BOOT
#include "esp32-hal-tinyusb.h"
#endif
#include "driver/jpeg_encode.h"
#include "esp_video_ioctl.h"
#include "esp_video_isp_ioctl.h"
#include "esp_log.h"
#include <fcntl.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>
#include <errno.h>
#include <math.h>
#include <string.h>
#include <stdarg.h>
#include <vector>

extern "C" {
  bool esp_video_isp_pipeline_is_initialized(void);
}

// =====================================================================
// Guition JC-ESP32P4-M3-DEV MIPI-CSI Pinout (OV5647 5MP Auto-Detect)
// =====================================================================
#define CAM_I2C_PORT      I2C_NUM_0
#define CAM_I2C_SDA_PIN   7
#define CAM_I2C_SCL_PIN   8
#define CAM_I2C_FREQ_HZ   400000
#define CAM_RESET_PIN     -1
#define CAM_PWDN_PIN      -1
#define CAM_BUF_COUNT     3

// =====================================================================
// Binary + JSON Serial Framing Protocol
// =====================================================================
static const uint8_t MAGIC_JPEG[4] = {0xAA, 0x55, 0x4A, 0x50}; // \xAA\x55JP
static const uint8_t MAGIC_JSON[4] = {0xAA, 0x55, 0x4A, 0x53}; // \xAA\x55JS
static const uint8_t JPEG_FOOTER[2] = {0x0D, 0x0A};

// =====================================================================
// Dual-Port USB Transport (USB OTG High-Speed 480 Mbps + HWCDC JTAG)
// =====================================================================
#if !ARDUINO_USB_MODE && ARDUINO_USB_CDC_ON_BOOT
// USBMode=default, CDCOnBoot=cdc -> Serial == USBSerial (USB OTG HS PHY)
// Instantiate HWCDC on the independent internal USB-Serial/JTAG PHY (COM16)
#define HAS_DUAL_USB_PORT 1
static HWCDC hwSerial;
#define HS_SERIAL Serial
#else
#define HAS_DUAL_USB_PORT 0
#define HS_SERIAL Serial
#endif

enum TransportKind {
  TRANSPORT_NONE = 0,
  TRANSPORT_USB_OTG_HS = 1,
  TRANSPORT_USB_JTAG_FS = 2
};

static TransportKind g_active_transport = TRANSPORT_NONE;
static bool g_hs_boot_sent = false;
static bool g_jtag_boot_sent = false;

static bool is_usb_hs_ready() {
#if !ARDUINO_USB_MODE && ARDUINO_USB_CDC_ON_BOOT
  // Check TinyUSB mount + CDC DTR directly (lock-free, independent of RTS or 512B TX FIFO fill)
  return tud_mounted() && tud_cdc_n_connected(0);
#else
  return false;
#endif
}

static bool is_usb_jtag_ready() {
#if HAS_DUAL_USB_PORT
  return (bool)hwSerial || hwSerial.isPlugged();
#else
  return (bool)Serial;
#endif
}

static TransportKind get_effective_transport() {
#if HAS_DUAL_USB_PORT
  if (is_usb_hs_ready()) {
    return TRANSPORT_USB_OTG_HS;
  }
  if ((bool)hwSerial) {
    return TRANSPORT_USB_JTAG_FS;
  }
  return g_active_transport;
#else
  return (bool)Serial ? TRANSPORT_USB_JTAG_FS : TRANSPORT_NONE;
#endif
}

static const char *transport_name(TransportKind t) {
  switch (t) {
    case TRANSPORT_USB_OTG_HS:  return "usb_otg_hs";
    case TRANSPORT_USB_JTAG_FS: return "usb_jtag_fs";
    default:                    return "none";
  }
}

static Stream *transport_to_stream(TransportKind t) {
#if HAS_DUAL_USB_PORT
  if (t == TRANSPORT_USB_OTG_HS) return &HS_SERIAL;
  if (t == TRANSPORT_USB_JTAG_FS) return &hwSerial;
  return nullptr;
#else
  return (t != TRANSPORT_NONE) ? &Serial : nullptr;
#endif
}

static bool transport_is_writable(TransportKind t, int min_bytes) {
#if HAS_DUAL_USB_PORT
  if (t == TRANSPORT_USB_OTG_HS) {
    if (!is_usb_hs_ready()) return false;
    (void)min_bytes;
    return true;
  }
  if (t == TRANSPORT_USB_JTAG_FS) {
    return (bool)hwSerial && (hwSerial.availableForWrite() >= min_bytes);
  }
  return false;
#else
  return (bool)Serial && (Serial.availableForWrite() >= min_bytes);
#endif
}

// =====================================================================
// Log Capture (prevent raw ESP_LOG text from corrupting binary CDC)
// =====================================================================
static char g_last_log[512] = "";
static char g_ipa_log_summary[512] = "";
static bool g_capture_init_logs = false;
static vprintf_like_t g_prev_vprintf = nullptr;

static int captured_esp_log_vprintf(const char *fmt, va_list args) {
  char tmp[256];
  va_list args_copy;
  va_copy(args_copy, args);
  int n = vsnprintf(tmp, sizeof(tmp), fmt, args_copy);
  va_end(args_copy);

  if (n > 0) {
    Serial0.print(tmp);
    size_t len = strlen(tmp);
    while (len > 0 && (tmp[len - 1] == '\n' || tmp[len - 1] == '\r')) {
      tmp[--len] = '\0';
    }
    if (len > 0) {
      strncpy(g_last_log, tmp, sizeof(g_last_log) - 1);
      g_last_log[sizeof(g_last_log) - 1] = '\0';

      if (g_capture_init_logs &&
          (strstr(tmp, "ipa") != nullptr || strstr(tmp, "IPA") != nullptr ||
           strstr(tmp, "isp") != nullptr || strstr(tmp, "ISP") != nullptr ||
           strstr(tmp, "ov5647") != nullptr || strstr(tmp, "OV5647") != nullptr)) {
        size_t cur = strlen(g_ipa_log_summary);
        if (cur + 3 < sizeof(g_ipa_log_summary)) {
          if (cur > 0) {
            strncat(g_ipa_log_summary, " | ", sizeof(g_ipa_log_summary) - cur - 1);
            cur = strlen(g_ipa_log_summary);
          }
          strncat(g_ipa_log_summary, tmp, sizeof(g_ipa_log_summary) - cur - 1);
        }
      }
    }
  }
  return n;
}

// =====================================================================
// Camera & V4L2 State
// =====================================================================
static ESPVideoClass g_video;
static int g_fd_cam = -1;
static int g_fd_isp = -1;
static bool g_cam_ok = false;
static bool g_ipa_active = false;
static bool g_streaming_started = false;
static char g_cam_error[256] = "";
static char g_enum_fmts[128] = "";

struct MmapBuffer {
  uint8_t *ptr = nullptr;
  size_t len = 0;
};
static std::vector<MmapBuffer> g_cam_bufs;

static uint32_t g_width = 0;
static uint32_t g_height = 0;
static uint32_t g_pix_fmt = 0;
static char g_pix_fmt_str[8] = "NONE";
static char g_pix_fmt_friendly[16] = "NONE";
static char g_driver_name[32] = "";
static char g_card_name[32] = "";
static char g_bus_info[32] = "";
static char g_sensor_fmt_name[64] = "";
static uint8_t g_sensor_fps = 0;
static uint32_t g_mipi_clk = 0;
static uint32_t g_mipi_lanes = 0;

// Hardware JPEG Encoder
static jpeg_encoder_handle_t g_jpeg_enc = nullptr;
static uint8_t *g_jpeg_out_buf = nullptr;
static size_t g_jpeg_out_cap = 0;

// Runtime Stream & Encoder Settings
static bool g_stream_enabled = false; // Default false on boot
static int32_t g_jpeg_quality = 85;   // 10..95
static int32_t g_fps_limit = 50;      // 1..50 (default 50 on USB OTG HS)
static bool g_pixel_reverse = false;  // Optional byte-order toggle
static int32_t g_image_mode = 1;      // 0=Manual, 1=Auto Dep, 2=Vivid, 3=Low-Light

static uint32_t g_last_frame_sent_ms = 0;
static uint32_t g_frames_captured = 0;
static uint32_t g_frames_sent = 0;
static uint32_t g_frames_dropped = 0;
static uint32_t g_last_jpeg_size = 0;
static uint32_t g_last_encode_us = 0;

// ISP BF / Sharpen support flags
static bool g_isp_bf_supported = false;
static bool g_isp_sharpen_supported = false;
static esp_video_isp_bf_t g_isp_bf_default = {};
static esp_video_isp_sharpen_t g_isp_sharpen_default = {};

// Closed-loop Auto AWB + Auto AE/Brightness state (supplements ESP-IPA for OV5647)
static float g_auto_rb = 1380.0f;
static float g_auto_bb = 1480.0f;
static float g_auto_exp = 140.0f;
static float g_auto_br = 16.0f;
static uint32_t g_auto_tick = 0;

// =====================================================================
// V4L2 Control Descriptor Table
// =====================================================================
struct ControlEntry {
  const char *name;
  uint32_t cid;
  uint32_t fallback_cid;
  bool is_bool;
  bool supported;
  int target_fd; // 0 = cam, 1 = isp
  int32_t min_val;
  int32_t max_val;
  int32_t step;
  int32_t def_val;
  int32_t cur_val;
  uint32_t active_cid;
};

static ControlEntry g_controls[] = {
  {"gain",          V4L2_CID_GAIN,                 V4L2_CID_ANALOGUE_GAIN, false, false, 0, 0, 0, 1, 0, 0, 0},
  {"exposure",      V4L2_CID_EXPOSURE,             0,                      false, false, 0, 0, 0, 1, 0, 0, 0},
  {"exposure_time", V4L2_CID_EXPOSURE_ABSOLUTE,    0,                      false, false, 0, 0, 0, 1, 0, 0, 0},
  {"ae_target",     V4L2_CID_CAMERA_AE_LEVEL,      0,                      false, false, 0, 0, 0, 1, 0, 0, 0},
  {"ae_enable",     V4L2_CID_EXPOSURE_AUTO,        0,                      false, false, 0, 0, 0, 1, 0, 0, 0},
  {"vflip",         V4L2_CID_VFLIP,                0,                      true,  false, 0, 0, 1, 1, 0, 0, 0},
  {"hflip",         V4L2_CID_HFLIP,                0,                      true,  false, 0, 0, 1, 1, 0, 0, 0},
  {"test_pattern",  V4L2_CID_TEST_PATTERN,         0,                      false, false, 0, 0, 1, 1, 0, 0, 0},
  {"brightness",    V4L2_CID_BRIGHTNESS,           0,                      false, false, 0, 0, 0, 1, 0, 0, 0},
  {"contrast",      V4L2_CID_CONTRAST,             0,                      false, false, 0, 0, 0, 1, 0, 0, 0},
  {"saturation",    V4L2_CID_SATURATION,           0,                      false, false, 0, 0, 0, 1, 0, 0, 0},
  {"hue",           V4L2_CID_HUE,                  0,                      false, false, 0, 0, 0, 1, 0, 0, 0},
  {"awb",           V4L2_CID_AUTO_WHITE_BALANCE,   0,                      true,  false, 0, 0, 1, 1, 0, 0, 0},
  {"red_balance",   V4L2_CID_RED_BALANCE,          0,                      false, false, 0, 0, 0, 1, 0, 0, 0},
  {"blue_balance",  V4L2_CID_BLUE_BALANCE,         0,                      false, false, 0, 0, 0, 1, 0, 0, 0},
  {"sharpness",     V4L2_CID_SHARPNESS,            0,                      false, false, 0, 0, 0, 1, 0, 0, 0},
  {"gamma",         V4L2_CID_GAMMA,                0,                      false, false, 0, 0, 0, 1, 0, 0, 0},
};
static const size_t NUM_CONTROLS = sizeof(g_controls) / sizeof(g_controls[0]);

static struct ControlEntry *find_control(const char *name) {
  for (size_t i = 0; i < NUM_CONTROLS; i++) {
    if (strcmp(g_controls[i].name, name) == 0) {
      return &g_controls[i];
    }
  }
  return nullptr;
}

// =====================================================================
// Serial Safe Write Helpers (High-Speed OTG + HWCDC JTAG)
// =====================================================================
static bool transport_write_all(TransportKind t, const uint8_t *buf, size_t len, uint32_t timeout_ms, bool flush_end = true) {
#if !ARDUINO_USB_MODE && ARDUINO_USB_CDC_ON_BOOT
  if (t == TRANSPORT_USB_OTG_HS) {
    size_t sent = 0;
    uint32_t start_ms = millis();
    uint32_t idle_spins = 0;
    while (sent < len) {
      if (!is_usb_hs_ready()) {
        return false;
      }
      uint32_t space = tud_cdc_n_write_available(0);
      if (space == 0) {
        if ((uint32_t)(millis() - start_ms) >= timeout_ms) {
          return false;
        }
        // Yield to TinyUSB usbd task instead of tight-spinning on flush
        if (++idle_spins >= 8) {
          taskYIELD();
          idle_spins = 0;
        }
        continue;
      }
      idle_spins = 0;
      size_t chunk = len - sent;
      if (chunk > (size_t)space) {
        chunk = (size_t)space;
      }
      uint32_t w = tud_cdc_n_write(0, buf + sent, (uint32_t)chunk);
      if (w > 0) {
        sent += w;
        if (tud_cdc_n_write_available(0) == 0 || (flush_end && sent == len)) {
          tud_cdc_n_write_flush(0);
        }
      } else {
        if ((uint32_t)(millis() - start_ms) >= timeout_ms) {
          return false;
        }
        taskYIELD();
      }
    }
    return true;
  }
#endif

  Stream *s = transport_to_stream(t);
  if (s == nullptr) return false;

  const size_t max_chunk = 4096;
  size_t sent = 0;
  uint32_t start_ms = millis();

  while (sent < len) {
    if (t == TRANSPORT_USB_JTAG_FS && !is_usb_jtag_ready()) return false;

    size_t chunk = len - sent;
    if (chunk > max_chunk) chunk = max_chunk;
    size_t w = s->write(buf + sent, chunk);
    if (w > 0) {
      sent += w;
      continue;
    }
    if ((uint32_t)(millis() - start_ms) >= timeout_ms) {
      return false;
    }
    delay(1);
  }
  return true;
}

static void send_json_packet_to(TransportKind t, const JsonDocument &doc) {
  if (t == TRANSPORT_NONE) return;
  if (t == TRANSPORT_USB_OTG_HS && !is_usb_hs_ready()) return;
  if (t == TRANSPORT_USB_JTAG_FS && !is_usb_jtag_ready()) return;

  String payload;
  serializeJson(doc, payload);
  uint32_t len = (uint32_t)payload.length();

  uint8_t hdr[8];
  memcpy(hdr, MAGIC_JSON, 4);
  hdr[4] = (uint8_t)(len & 0xFF);
  hdr[5] = (uint8_t)((len >> 8) & 0xFF);
  hdr[6] = (uint8_t)((len >> 16) & 0xFF);
  hdr[7] = (uint8_t)((len >> 24) & 0xFF);

  if (transport_write_all(t, hdr, sizeof(hdr), 80, len == 0) && len > 0) {
    transport_write_all(t, (const uint8_t *)payload.c_str(), len, 150, true);
  }
}

static bool send_jpeg_packet(const uint8_t *jpeg_data, uint32_t len, uint16_t w, uint16_t h, uint32_t ts_ms) {
  if (len == 0) return false;
  TransportKind t = get_effective_transport();
  if (t == TRANSPORT_NONE) return false;

  // Non-blocking readiness check: drop cleanly BEFORE writing header if host isn't draining
  if (!transport_is_writable(t, 64)) {
    return false;
  }

#if !ARDUINO_USB_MODE && ARDUINO_USB_CDC_ON_BOOT
  if (t == TRANSPORT_USB_OTG_HS) {
    uint32_t wait_start = millis();
    while (tud_cdc_n_write_available(0) < 16) {
      if (!is_usb_hs_ready() || (uint32_t)(millis() - wait_start) >= 8) {
        return false;
      }
      taskYIELD();
    }
  }
#endif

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

  const uint32_t data_to_ms = (t == TRANSPORT_USB_OTG_HS) ? 250 : 400;
  if (!transport_write_all(t, hdr, sizeof(hdr), 60, false)) {
    return false;
  }
  if (!transport_write_all(t, jpeg_data, len, data_to_ms, false)) {
    if ((t == TRANSPORT_USB_OTG_HS && !is_usb_hs_ready()) ||
        (t == TRANSPORT_USB_JTAG_FS && !is_usb_jtag_ready())) {
      g_stream_enabled = false;
    }
    return false;
  }
  if (!transport_write_all(t, JPEG_FOOTER, sizeof(JPEG_FOOTER), 60, true)) {
    if ((t == TRANSPORT_USB_OTG_HS && !is_usb_hs_ready()) ||
        (t == TRANSPORT_USB_JTAG_FS && !is_usb_jtag_ready())) {
      g_stream_enabled = false;
    }
    return false;
  }
  return true;
}

// =====================================================================
// V4L2 Control Helpers
// =====================================================================
static bool v4l2_query_ctrl(int fd, uint32_t cid, int32_t &min_v, int32_t &max_v, int32_t &step_v, int32_t &def_v) {
  if (fd < 0) return false;
  struct v4l2_queryctrl qc = {};
  qc.id = cid;
  if (ioctl(fd, VIDIOC_QUERYCTRL, &qc) == 0) {
    if (qc.flags & V4L2_CTRL_FLAG_DISABLED) return false;
    min_v = qc.minimum;
    max_v = qc.maximum;
    step_v = qc.step > 0 ? qc.step : 1;
    def_v = qc.default_value;
    return true;
  }
  struct v4l2_query_ext_ctrl qec = {};
  qec.id = cid;
  if (ioctl(fd, VIDIOC_QUERY_EXT_CTRL, &qec) == 0) {
    if (qec.flags & V4L2_CTRL_FLAG_DISABLED) return false;
    min_v = (int32_t)qec.minimum;
    max_v = (int32_t)qec.maximum;
    step_v = qec.step > 0 ? (int32_t)qec.step : 1;
    def_v = (int32_t)qec.default_value;
    return true;
  }
  return false;
}

static bool v4l2_get_ctrl(int fd, uint32_t cid, int32_t &val) {
  if (fd < 0) return false;
  struct v4l2_ext_control ctrl = {};
  struct v4l2_ext_controls ctrls = {};
  ctrl.id = cid;
  ctrls.count = 1;
  ctrls.controls = &ctrl;
  if (ioctl(fd, VIDIOC_G_EXT_CTRLS, &ctrls) == 0) {
    val = ctrl.value;
    return true;
  }
  struct v4l2_control c = {};
  c.id = cid;
  if (ioctl(fd, VIDIOC_G_CTRL, &c) == 0) {
    val = c.value;
    return true;
  }
  return false;
}

static bool v4l2_set_ctrl(int fd, uint32_t cid, int32_t val) {
  if (fd < 0) return false;
  struct v4l2_ext_control ctrl = {};
  struct v4l2_ext_controls ctrls = {};
  ctrl.id = cid;
  ctrl.value = val;
  ctrls.count = 1;
  ctrls.controls = &ctrl;
  if (ioctl(fd, VIDIOC_S_EXT_CTRLS, &ctrls) == 0) {
    return true;
  }
  struct v4l2_control c = {};
  c.id = cid;
  c.value = val;
  return ioctl(fd, VIDIOC_S_CTRL, &c) == 0;
}

static bool v4l2_get_ext_ptr(int fd, uint32_t cid, void *ptr, size_t size) {
  if (fd < 0 || !ptr || size == 0) return false;
  struct v4l2_ext_control ctrl = {};
  struct v4l2_ext_controls ctrls = {};
  ctrl.id = cid;
  ctrl.size = (uint32_t)size;
  ctrl.ptr = ptr;
  ctrls.count = 1;
  ctrls.controls = &ctrl;
  return ioctl(fd, VIDIOC_G_EXT_CTRLS, &ctrls) == 0;
}

static bool v4l2_set_ext_ptr(int fd, uint32_t cid, void *ptr, size_t size) {
  if (fd < 0 || !ptr || size == 0) return false;
  struct v4l2_ext_control ctrl = {};
  struct v4l2_ext_controls ctrls = {};
  ctrl.id = cid;
  ctrl.size = (uint32_t)size;
  ctrl.ptr = ptr;
  ctrls.count = 1;
  ctrls.controls = &ctrl;
  return ioctl(fd, VIDIOC_S_EXT_CTRLS, &ctrls) == 0;
}

static bool set_control_if_supported(const char *name, int32_t value) {
  ControlEntry *e = find_control(name);
  if (!e || !e->supported) return false;
  if (e->max_val > e->min_val) {
    if (value < e->min_val) value = e->min_val;
    if (value > e->max_val) value = e->max_val;
  }
  int fd = (e->target_fd == 0) ? g_fd_cam : g_fd_isp;
  if (!v4l2_set_ctrl(fd, e->active_cid, value)) return false;
  int32_t rb = value;
  e->cur_val = v4l2_get_ctrl(fd, e->active_cid, rb) ? rb : value;
  return true;
}

static void refresh_control_values() {
  if (!g_cam_ok) return;
  for (size_t i = 0; i < NUM_CONTROLS; i++) {
    ControlEntry &e = g_controls[i];
    if (!e.supported) continue;
    int fd = (e.target_fd == 0) ? g_fd_cam : g_fd_isp;
    int32_t cur = e.cur_val;
    if (v4l2_get_ctrl(fd, e.active_cid, cur)) {
      e.cur_val = cur;
    }
  }
}

static void probe_controls() {
  for (size_t i = 0; i < NUM_CONTROLS; i++) {
    ControlEntry &e = g_controls[i];
    e.supported = false;
    e.active_cid = 0;
    e.target_fd = 0;

    uint32_t cids[2] = {e.cid, e.fallback_cid};
    int fds[2] = {g_fd_cam, g_fd_isp};

    for (int f = 0; f < 2 && !e.supported; f++) {
      if (fds[f] < 0) continue;
      for (int c = 0; c < 2 && !e.supported; c++) {
        if (cids[c] == 0) continue;
        int32_t mn = 0, mx = 0, st = 1, df = 0;
        if (v4l2_query_ctrl(fds[f], cids[c], mn, mx, st, df)) {
          e.supported = true;
          e.target_fd = f;
          e.active_cid = cids[c];
          e.min_val = mn;
          e.max_val = mx;
          e.step = st;
          e.def_val = df;
          int32_t cur = df;
          e.cur_val = v4l2_get_ctrl(fds[f], cids[c], cur) ? cur : df;
        }
      }
    }

    if (!e.supported && g_fd_cam >= 0) {
      int32_t cur = 0;
      if (v4l2_get_ctrl(g_fd_cam, e.cid, cur)) {
        e.supported = true;
        e.target_fd = 0;
        e.active_cid = e.cid;
        e.cur_val = cur;
        e.def_val = cur;
      }
    }
  }

  g_isp_bf_supported = false;
  g_isp_sharpen_supported = false;
  if (g_fd_isp >= 0) {
    memset(&g_isp_bf_default, 0, sizeof(g_isp_bf_default));
    if (v4l2_get_ext_ptr(g_fd_isp, V4L2_CID_USER_ESP_ISP_BF, &g_isp_bf_default, sizeof(g_isp_bf_default))) {
      g_isp_bf_supported = true;
    }
    memset(&g_isp_sharpen_default, 0, sizeof(g_isp_sharpen_default));
    if (v4l2_get_ext_ptr(g_fd_isp, V4L2_CID_USER_ESP_ISP_SHARPEN, &g_isp_sharpen_default, sizeof(g_isp_sharpen_default))) {
      g_isp_sharpen_supported = true;
    }
  }
}

// =====================================================================
// Smart Image Modes (0=Manual, 1=Auto Dep, 2=Vivid, 3=Low-Light)
// =====================================================================
static void apply_image_mode(int32_t mode) {
  if (mode < 0) mode = 0;
  if (mode > 3) mode = 3;
  g_image_mode = mode;

  if (!g_cam_ok || mode == 0) {
    return;
  }

  // Sync Auto loop seed from current controls if reasonable
  ControlEntry *rb_c = find_control("red_balance");
  ControlEntry *bb_c = find_control("blue_balance");
  ControlEntry *ex_c = find_control("exposure");
  ControlEntry *br_c = find_control("brightness");
  if (rb_c && rb_c->supported && rb_c->cur_val > 700 && rb_c->cur_val < 2500) {
    g_auto_rb = (float)rb_c->cur_val;
  }
  if (bb_c && bb_c->supported && bb_c->cur_val > 700 && bb_c->cur_val < 2500) {
    g_auto_bb = (float)bb_c->cur_val;
  }
  if (ex_c && ex_c->supported) {
    g_auto_exp = (float)ex_c->cur_val;
  }
  if (br_c && br_c->supported) {
    g_auto_br = (float)br_c->cur_val;
  }

  set_control_if_supported("awb", 1);
  ControlEntry *ae_en = find_control("ae_enable");
  if (ae_en && ae_en->supported) {
    set_control_if_supported("ae_enable", ae_en->def_val);
  }

  ControlEntry *cn = find_control("contrast");
  ControlEntry *st = find_control("saturation");
  ControlEntry *hu = find_control("hue");
  ControlEntry *sh = find_control("sharpness");

  if (mode == 1) {
    // Auto Đẹp: ESP-IPA (CCM + Gamma + BF + Sharpen) + Closed-loop AWB & Tone
    if (cn && cn->supported) set_control_if_supported("contrast", cn->def_val + 8);
    if (st && st->supported) set_control_if_supported("saturation", st->def_val + 10);
    if (hu && hu->supported) set_control_if_supported("hue", hu->def_val);
    if (sh && sh->supported) set_control_if_supported("sharpness", sh->def_val);
    if (g_isp_bf_supported) {
      esp_video_isp_bf_t bf = g_isp_bf_default;
      bf.enable = true;
      if (bf.level < 5) bf.level = 5;
      v4l2_set_ext_ptr(g_fd_isp, V4L2_CID_USER_ESP_ISP_BF, &bf, sizeof(bf));
    }
    if (g_isp_sharpen_supported) {
      v4l2_set_ext_ptr(g_fd_isp, V4L2_CID_USER_ESP_ISP_SHARPEN, &g_isp_sharpen_default, sizeof(g_isp_sharpen_default));
    }
  } else if (mode == 2) {
    // Sống động (Vivid): richer contrast, saturation & sharpen
    if (cn && cn->supported) set_control_if_supported("contrast", cn->def_val + 26);
    if (st && st->supported) set_control_if_supported("saturation", st->def_val + 42);
    if (hu && hu->supported) set_control_if_supported("hue", hu->def_val);
    if (sh && sh->supported) set_control_if_supported("sharpness", sh->def_val + 20);
    if (g_isp_bf_supported) {
      esp_video_isp_bf_t bf = g_isp_bf_default;
      bf.enable = true;
      if (bf.level < 4) bf.level = 4;
      v4l2_set_ext_ptr(g_fd_isp, V4L2_CID_USER_ESP_ISP_BF, &bf, sizeof(bf));
    }
    if (g_isp_sharpen_supported) {
      esp_video_isp_sharpen_t sp = g_isp_sharpen_default;
      sp.enable = true;
      sp.h_coeff = min(7.9f, (sp.h_coeff > 0.1f ? sp.h_coeff * 1.35f : 2.5f));
      sp.m_coeff = min(7.9f, (sp.m_coeff > 0.1f ? sp.m_coeff * 1.25f : 1.5f));
      v4l2_set_ext_ptr(g_fd_isp, V4L2_CID_USER_ESP_ISP_SHARPEN, &sp, sizeof(sp));
    }
  } else if (mode == 3) {
    // Ánh sáng yếu (Low-Light): higher target luma + stronger BF denoise
    if (cn && cn->supported) set_control_if_supported("contrast", cn->def_val + 4);
    if (st && st->supported) set_control_if_supported("saturation", st->def_val + 6);
    if (hu && hu->supported) set_control_if_supported("hue", hu->def_val);
    if (g_isp_bf_supported) {
      esp_video_isp_bf_t bf = g_isp_bf_default;
      bf.enable = true;
      bf.level = 14;
      v4l2_set_ext_ptr(g_fd_isp, V4L2_CID_USER_ESP_ISP_BF, &bf, sizeof(bf));
    }
    if (g_isp_sharpen_supported) {
      esp_video_isp_sharpen_t sp = g_isp_sharpen_default;
      sp.enable = true;
      sp.h_coeff = max(0.5f, sp.h_coeff * 0.7f);
      v4l2_set_ext_ptr(g_fd_isp, V4L2_CID_USER_ESP_ISP_SHARPEN, &sp, sizeof(sp));
    }
  }
}

// Fast (<0.1ms) closed-loop Gray-World AWB + Auto Tone/Exposure on top of ESP-IPA
// Note: Espressif's prebuilt OV5647 IPA config leaves awb=NULL, so this prevents green cast.
static void run_auto_awb_ae(const uint8_t *frame, uint32_t frame_bytes) {
  if (g_image_mode == 0 || !g_cam_ok || frame == nullptr || g_width < 64 || g_height < 64) {
    return;
  }

  // Run every 3rd captured frame for smooth, flicker-free convergence
  g_auto_tick++;
  if ((g_auto_tick % 3) != 1) {
    return;
  }

  const uint32_t grid = 28;
  const uint32_t x0 = g_width / 10;
  const uint32_t x1 = (g_width * 9) / 10;
  const uint32_t y0 = g_height / 10;
  const uint32_t y1 = (g_height * 9) / 10;
  const uint32_t dx = max((uint32_t)2, (x1 - x0) / grid);
  const uint32_t dy = max((uint32_t)2, (y1 - y0) / grid);

  double sum_y = 0.0, sum_u = 0.0, sum_v = 0.0;
  double all_y = 0.0, all_u = 0.0, all_v = 0.0;
  uint32_t valid_cnt = 0, all_cnt = 0;

  if (g_pix_fmt == V4L2_PIX_FMT_UYVY) {
    const uint32_t stride = g_width * 2;
    if (frame_bytes < stride * g_height) return;
    for (uint32_t y = y0; y < y1; y += dy) {
      const uint8_t *row = frame + y * stride;
      for (uint32_t x = (x0 & ~1U); x < x1; x += (dx & ~1U) ? (dx & ~1U) : 2) {
        size_t off = (size_t)x * 2;
        uint8_t u = row[off + 0];
        uint8_t yv = row[off + 1];
        uint8_t v = row[off + 2];
        all_y += yv;
        all_u += u;
        all_v += v;
        all_cnt++;
        if (yv >= 12 && yv <= 242) {
          sum_y += yv;
          sum_u += u;
          sum_v += v;
          valid_cnt++;
        }
      }
    }
  } else if (g_pix_fmt == V4L2_PIX_FMT_RGB24) {
    const uint32_t stride = g_width * 3;
    if (frame_bytes < stride * g_height) return;
    for (uint32_t y = y0; y < y1; y += dy) {
      const uint8_t *row = frame + y * stride;
      for (uint32_t x = x0; x < x1; x += dx) {
        size_t off = (size_t)x * 3;
        float r = (float)row[off + 0];
        float g = (float)row[off + 1];
        float b = (float)row[off + 2];
        float yv = 0.299f * r + 0.587f * g + 0.114f * b;
        float u = 128.0f + 0.564f * (b - yv);
        float v = 128.0f + 0.713f * (r - yv);
        all_y += yv;
        all_u += u;
        all_v += v;
        all_cnt++;
        if (yv >= 12.0f && yv <= 242.0f) {
          sum_y += yv;
          sum_u += u;
          sum_v += v;
          valid_cnt++;
        }
      }
    }
  } else {
    return;
  }

  if (all_cnt == 0) return;
  float mean_y = (float)(all_y / all_cnt);
  float mean_u = (valid_cnt >= 64) ? (float)(sum_u / valid_cnt) : (float)(all_u / all_cnt);
  float mean_v = (valid_cnt >= 64) ? (float)(sum_v / valid_cnt) : (float)(all_v / all_cnt);

  // 1) Closed-loop AWB on ISP red_balance / blue_balance (neutral target: U=128, V=128)
  float err_v = 128.0f - mean_v;
  float err_u = 128.0f - mean_u;

  if (fabsf(err_v) > 2.0f) {
    g_auto_rb += err_v * 7.5f;
    if (g_auto_rb < 750.0f) g_auto_rb = 750.0f;
    if (g_auto_rb > 2350.0f) g_auto_rb = 2350.0f;
  }
  if (fabsf(err_u) > 2.0f) {
    g_auto_bb += err_u * 7.5f;
    if (g_auto_bb < 750.0f) g_auto_bb = 750.0f;
    if (g_auto_bb > 2350.0f) g_auto_bb = 2350.0f;
  }

  ControlEntry *rb_c = find_control("red_balance");
  ControlEntry *bb_c = find_control("blue_balance");
  if (rb_c && rb_c->supported) {
    int32_t new_rb = (int32_t)lroundf(g_auto_rb);
    if (abs(new_rb - rb_c->cur_val) >= 12) {
      set_control_if_supported("red_balance", new_rb);
    }
  }
  if (bb_c && bb_c->supported) {
    int32_t new_bb = (int32_t)lroundf(g_auto_bb);
    if (abs(new_bb - bb_c->cur_val) >= 12) {
      set_control_if_supported("blue_balance", new_bb);
    }
  }

  // 2) Closed-loop Auto Exposure + Brightness Tone Lift
  float target_y = (g_image_mode == 3) ? 128.0f : (g_image_mode == 2 ? 112.0f : 108.0f);
  float max_br = (g_image_mode == 3) ? 60.0f : 40.0f;
  float err_y = target_y - mean_y;

  if (fabsf(err_y) > 5.0f) {
    if (err_y > 0.0f) {
      // Too dark: first push sensor AEC target up, then lift ISP brightness gently
      if (g_auto_exp < 220.0f) {
        g_auto_exp = min(225.0f, g_auto_exp + err_y * 0.45f);
      }
      if (g_auto_exp >= 170.0f && g_auto_br < max_br) {
        g_auto_br = min(max_br, g_auto_br + err_y * 0.16f);
      }
    } else {
      // Too bright: reduce brightness lift back toward 0 first, then reduce AEC target
      if (g_auto_br > 0.0f) {
        g_auto_br = max(0.0f, g_auto_br + err_y * 0.20f);
      } else {
        g_auto_exp = max(35.0f, g_auto_exp + err_y * 0.35f);
      }
    }
  }

  ControlEntry *ex_c = find_control("exposure");
  ControlEntry *br_c = find_control("brightness");
  if (ex_c && ex_c->supported) {
    int32_t new_exp = (int32_t)lroundf(g_auto_exp);
    if (abs(new_exp - ex_c->cur_val) >= 4) {
      set_control_if_supported("exposure", new_exp);
    }
  }
  if (br_c && br_c->supported) {
    int32_t new_br = (int32_t)lroundf(g_auto_br);
    if (abs(new_br - br_c->cur_val) >= 2) {
      set_control_if_supported("brightness", new_br);
    }
  }
}

// =====================================================================
// Hardware JPEG Encoder Init / Deinit
// =====================================================================
static bool init_hw_jpeg() {
  if (g_jpeg_enc == nullptr) {
    jpeg_encode_engine_cfg_t eng_cfg = {
      .intr_priority = 0,
      .timeout_ms = 200,
    };
    esp_err_t err = jpeg_new_encoder_engine(&eng_cfg, &g_jpeg_enc);
    if (err != ESP_OK) {
      snprintf(g_cam_error, sizeof(g_cam_error), "jpeg_new_encoder_engine failed: %s", esp_err_to_name(err));
      return false;
    }
  }

  if (g_jpeg_out_buf == nullptr) {
    jpeg_encode_memory_alloc_cfg_t mem_cfg = {
      .buffer_direction = JPEG_ENC_ALLOC_OUTPUT_BUFFER,
    };
    const size_t try_sizes[] = {512 * 1024, 384 * 1024, 256 * 1024};
    for (size_t sz : try_sizes) {
      size_t alloc_sz = 0;
      void *ptr = jpeg_alloc_encoder_mem(sz, &mem_cfg, &alloc_sz);
      if (ptr != nullptr) {
        g_jpeg_out_buf = (uint8_t *)ptr;
        g_jpeg_out_cap = alloc_sz;
        break;
      }
    }
    if (g_jpeg_out_buf == nullptr) {
      snprintf(g_cam_error, sizeof(g_cam_error), "jpeg_alloc_encoder_mem failed");
      return false;
    }
  }
  return true;
}

// =====================================================================
// Camera Init & Cleanup
// =====================================================================
static void release_cam_buffers() {
  for (auto &b : g_cam_bufs) {
    if (b.ptr != nullptr && b.ptr != MAP_FAILED) {
      munmap(b.ptr, b.len);
    }
  }
  g_cam_bufs.clear();

  if (g_fd_cam >= 0) {
    struct v4l2_requestbuffers req = {};
    req.count = 0;
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    req.memory = V4L2_MEMORY_MMAP;
    ioctl(g_fd_cam, VIDIOC_REQBUFS, &req);
  }
}

static void deinit_camera() {
  g_stream_enabled = false;
  if (g_streaming_started && g_fd_cam >= 0) {
    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    ioctl(g_fd_cam, VIDIOC_STREAMOFF, &type);
  }
  g_streaming_started = false;
  release_cam_buffers();

  if (g_fd_cam >= 0) {
    close(g_fd_cam);
    g_fd_cam = -1;
  }
  if (g_fd_isp >= 0) {
    close(g_fd_isp);
    g_fd_isp = -1;
  }
  if (g_video.isActive()) {
    g_video.end();
  }
  g_cam_ok = false;
  g_ipa_active = false;
}

static void update_friendly_pix_fmt(uint32_t pf) {
  g_pix_fmt_str[0] = (char)(pf & 0xFF);
  g_pix_fmt_str[1] = (char)((pf >> 8) & 0xFF);
  g_pix_fmt_str[2] = (char)((pf >> 16) & 0xFF);
  g_pix_fmt_str[3] = (char)((pf >> 24) & 0xFF);
  g_pix_fmt_str[4] = '\0';

  if (pf == V4L2_PIX_FMT_YUYV || pf == V4L2_PIX_FMT_UYVY) {
    strcpy(g_pix_fmt_friendly, "YUV422");
  } else if (pf == V4L2_PIX_FMT_RGB24) {
    strcpy(g_pix_fmt_friendly, "RGB888");
  } else if (pf == V4L2_PIX_FMT_RGB565) {
    strcpy(g_pix_fmt_friendly, "RGB565");
  } else if (pf == V4L2_PIX_FMT_GREY) {
    strcpy(g_pix_fmt_friendly, "GRAY8");
  } else {
    strncpy(g_pix_fmt_friendly, g_pix_fmt_str, sizeof(g_pix_fmt_friendly) - 1);
    g_pix_fmt_friendly[sizeof(g_pix_fmt_friendly) - 1] = '\0';
  }
}

static bool set_camera_pixel_format(uint32_t requested_pf) {
  if (g_fd_cam < 0) return false;
  bool was_streaming = g_streaming_started;
  bool was_stream_enabled = g_stream_enabled;
  g_stream_enabled = false;

  if (was_streaming) {
    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    ioctl(g_fd_cam, VIDIOC_STREAMOFF, &type);
    g_streaming_started = false;
  }
  release_cam_buffers();

  struct v4l2_format fmt = {};
  fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  if (ioctl(g_fd_cam, VIDIOC_G_FMT, &fmt) != 0) {
    return false;
  }
  fmt.fmt.pix.pixelformat = requested_pf;
  if (ioctl(g_fd_cam, VIDIOC_S_FMT, &fmt) != 0) {
    return false;
  }
  ioctl(g_fd_cam, VIDIOC_G_FMT, &fmt);
  g_width = fmt.fmt.pix.width;
  g_height = fmt.fmt.pix.height;
  g_pix_fmt = fmt.fmt.pix.pixelformat;
  update_friendly_pix_fmt(g_pix_fmt);

  struct v4l2_requestbuffers req = {};
  req.count = CAM_BUF_COUNT;
  req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  req.memory = V4L2_MEMORY_MMAP;
  if (ioctl(g_fd_cam, VIDIOC_REQBUFS, &req) != 0 || req.count == 0) {
    return false;
  }
  g_cam_bufs.resize(req.count);
  for (uint32_t i = 0; i < req.count; i++) {
    struct v4l2_buffer buf = {};
    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buf.memory = V4L2_MEMORY_MMAP;
    buf.index = i;
    if (ioctl(g_fd_cam, VIDIOC_QUERYBUF, &buf) != 0) return false;
    void *ptr = mmap(nullptr, buf.length, PROT_READ | PROT_WRITE, MAP_SHARED, g_fd_cam, buf.m.offset);
    if (ptr == MAP_FAILED) return false;
    g_cam_bufs[i].ptr = (uint8_t *)ptr;
    g_cam_bufs[i].len = buf.length;
  }
  for (uint32_t i = 0; i < req.count; i++) {
    struct v4l2_buffer buf = {};
    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buf.memory = V4L2_MEMORY_MMAP;
    buf.index = i;
    if (ioctl(g_fd_cam, VIDIOC_QBUF, &buf) != 0) return false;
  }
  struct timeval dq_to = { .tv_sec = 0, .tv_usec = 25000 };
  ioctl(g_fd_cam, VIDIOC_S_DQBUF_TIMEOUT, &dq_to);

  int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  if (ioctl(g_fd_cam, VIDIOC_STREAMON, &type) != 0) return false;
  g_streaming_started = true;
  g_stream_enabled = was_stream_enabled;
  return true;
}

static bool init_camera() {
  deinit_camera();
  g_cam_error[0] = '\0';
  g_last_log[0] = '\0';
  g_ipa_log_summary[0] = '\0';
  g_enum_fmts[0] = '\0';

  if (!init_hw_jpeg()) {
    return false;
  }

  ESPVideoCamConfigClass cam_cfg;
  cam_cfg.begin(CAM_I2C_PORT, CAM_I2C_SCL_PIN, CAM_I2C_SDA_PIN, CAM_I2C_FREQ_HZ, CAM_RESET_PIN, CAM_PWDN_PIN);

  ESPVideoCSIConfigClass csi_cfg;
  csi_cfg.begin(cam_cfg, false);

  esp_log_level_set("esp_ipa", ESP_LOG_INFO);
  esp_log_level_set("esp_video", ESP_LOG_INFO);
  esp_log_level_set("ov5647", ESP_LOG_INFO);

  g_capture_init_logs = true;
  bool video_ok = g_video.begin(csi_cfg);
  g_capture_init_logs = false;

  if (!video_ok) {
    snprintf(g_cam_error, sizeof(g_cam_error), "MIPI-CSI init failed (sensor not detected or I2C/FPC error). Last log: %s",
             g_last_log[0] ? g_last_log : "none");
    return false;
  }

  g_ipa_active = esp_video_isp_pipeline_is_initialized();

  g_fd_cam = ::open(ESP_VIDEO_MIPI_CSI_DEVICE_NAME, O_RDWR);
  if (g_fd_cam < 0) {
    snprintf(g_cam_error, sizeof(g_cam_error), "Failed to open %s (errno=%d)", ESP_VIDEO_MIPI_CSI_DEVICE_NAME, errno);
    deinit_camera();
    return false;
  }

  g_fd_isp = ::open(ESP_VIDEO_ISP1_DEVICE_NAME, O_RDWR);

  struct v4l2_capability cap = {};
  if (ioctl(g_fd_cam, VIDIOC_QUERYCAP, &cap) == 0) {
    strncpy(g_driver_name, (const char *)cap.driver, sizeof(g_driver_name) - 1);
    strncpy(g_card_name, (const char *)cap.card, sizeof(g_card_name) - 1);
    strncpy(g_bus_info, (const char *)cap.bus_info, sizeof(g_bus_info) - 1);
  }

  for (uint32_t idx = 0; idx < 16; idx++) {
    struct v4l2_fmtdesc fdesc = {};
    fdesc.index = idx;
    fdesc.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (ioctl(g_fd_cam, VIDIOC_ENUM_FMT, &fdesc) != 0) {
      break;
    }
    char fourcc[5] = {
      (char)(fdesc.pixelformat & 0xFF),
      (char)((fdesc.pixelformat >> 8) & 0xFF),
      (char)((fdesc.pixelformat >> 16) & 0xFF),
      (char)((fdesc.pixelformat >> 24) & 0xFF),
      '\0'
    };
    if (g_enum_fmts[0] != '\0') {
      strncat(g_enum_fmts, ",", sizeof(g_enum_fmts) - strlen(g_enum_fmts) - 1);
    }
    strncat(g_enum_fmts, fourcc, sizeof(g_enum_fmts) - strlen(g_enum_fmts) - 1);
  }

  esp_cam_sensor_format_t sfmt = {};
  if (ioctl(g_fd_cam, VIDIOC_G_SENSOR_FMT, &sfmt) == 0) {
    if (sfmt.name) {
      strncpy(g_sensor_fmt_name, sfmt.name, sizeof(g_sensor_fmt_name) - 1);
    }
    g_sensor_fps = sfmt.fps;
    g_mipi_clk = sfmt.mipi_info.mipi_clk;
    g_mipi_lanes = sfmt.mipi_info.lane_num;
  }

  // Prefer YUV422 (UYVY/YUYV - native JPEG 8-bit luma+chroma, fastest HW encode, 1.28MB/buf)
  // then RGB888 (RGB24 - 24-bit full color), then RGB565 fallback
  struct v4l2_format fmt = {};
  fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  if (ioctl(g_fd_cam, VIDIOC_G_FMT, &fmt) != 0) {
    snprintf(g_cam_error, sizeof(g_cam_error), "VIDIOC_G_FMT failed (errno=%d)", errno);
    deinit_camera();
    return false;
  }

  const uint32_t try_fmts[] = {
    V4L2_PIX_FMT_UYVY,
    V4L2_PIX_FMT_YUYV,
    V4L2_PIX_FMT_RGB24,
    V4L2_PIX_FMT_RGB565,
    fmt.fmt.pix.pixelformat
  };
  bool fmt_ok = false;
  for (uint32_t pf : try_fmts) {
    fmt.fmt.pix.pixelformat = pf;
    if (ioctl(g_fd_cam, VIDIOC_S_FMT, &fmt) == 0) {
      fmt_ok = true;
      break;
    }
  }
  if (!fmt_ok) {
    snprintf(g_cam_error, sizeof(g_cam_error), "VIDIOC_S_FMT failed (errno=%d)", errno);
    deinit_camera();
    return false;
  }

  ioctl(g_fd_cam, VIDIOC_G_FMT, &fmt);
  g_width = fmt.fmt.pix.width;
  g_height = fmt.fmt.pix.height;
  g_pix_fmt = fmt.fmt.pix.pixelformat;
  update_friendly_pix_fmt(g_pix_fmt);

  struct v4l2_requestbuffers req = {};
  req.count = CAM_BUF_COUNT;
  req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  req.memory = V4L2_MEMORY_MMAP;
  if (ioctl(g_fd_cam, VIDIOC_REQBUFS, &req) != 0 || req.count == 0) {
    snprintf(g_cam_error, sizeof(g_cam_error), "VIDIOC_REQBUFS failed (errno=%d)", errno);
    deinit_camera();
    return false;
  }

  g_cam_bufs.resize(req.count);
  for (uint32_t i = 0; i < req.count; i++) {
    struct v4l2_buffer buf = {};
    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buf.memory = V4L2_MEMORY_MMAP;
    buf.index = i;
    if (ioctl(g_fd_cam, VIDIOC_QUERYBUF, &buf) != 0) {
      snprintf(g_cam_error, sizeof(g_cam_error), "VIDIOC_QUERYBUF[%u] failed", (unsigned)i);
      deinit_camera();
      return false;
    }
    void *ptr = mmap(nullptr, buf.length, PROT_READ | PROT_WRITE, MAP_SHARED, g_fd_cam, buf.m.offset);
    if (ptr == MAP_FAILED) {
      snprintf(g_cam_error, sizeof(g_cam_error), "mmap[%u] failed", (unsigned)i);
      deinit_camera();
      return false;
    }
    g_cam_bufs[i].ptr = (uint8_t *)ptr;
    g_cam_bufs[i].len = buf.length;
  }

  for (uint32_t i = 0; i < req.count; i++) {
    struct v4l2_buffer buf = {};
    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buf.memory = V4L2_MEMORY_MMAP;
    buf.index = i;
    if (ioctl(g_fd_cam, VIDIOC_QBUF, &buf) != 0) {
      snprintf(g_cam_error, sizeof(g_cam_error), "VIDIOC_QBUF[%u] failed", (unsigned)i);
      deinit_camera();
      return false;
    }
  }

  struct timeval dq_to = { .tv_sec = 0, .tv_usec = 25000 };
  ioctl(g_fd_cam, VIDIOC_S_DQBUF_TIMEOUT, &dq_to);

  int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  if (ioctl(g_fd_cam, VIDIOC_STREAMON, &type) != 0) {
    snprintf(g_cam_error, sizeof(g_cam_error), "VIDIOC_STREAMON failed (errno=%d)", errno);
    deinit_camera();
    return false;
  }
  g_streaming_started = true;

  // Silence expected ENOTSUP messages while probing unsupported V4L2 CIDs
  esp_log_level_set("esp_video", ESP_LOG_NONE);
  probe_controls();
  esp_log_level_set("esp_video", ESP_LOG_WARN);
  g_last_log[0] = '\0';

  g_cam_ok = true;

  // Seed initial balanced AWB/Exposure and apply Auto mode
  g_auto_rb = 1380.0f;
  g_auto_bb = 1480.0f;
  g_auto_exp = 140.0f;
  g_auto_br = 12.0f;
  set_control_if_supported("red_balance", (int32_t)g_auto_rb);
  set_control_if_supported("blue_balance", (int32_t)g_auto_bb);
  set_control_if_supported("exposure", (int32_t)g_auto_exp);
  set_control_if_supported("brightness", (int32_t)g_auto_br);
  apply_image_mode(g_image_mode);

  return true;
}

// =====================================================================
// Build JSON Info / State Response
// =====================================================================
static void append_state_fields(JsonDocument &doc) {
  refresh_control_values();
  g_ipa_active = g_cam_ok ? esp_video_isp_pipeline_is_initialized() : false;

  TransportKind eff = get_effective_transport();

  doc["cam_ok"] = g_cam_ok;
  doc["stream"] = g_stream_enabled;
  doc["error"] = g_cam_ok ? "" : g_cam_error;
  doc["last_log"] = g_last_log;
  doc["ipa_active"] = g_ipa_active;
  doc["ipa_logs"] = g_ipa_log_summary;
  doc["pixel_format"] = g_pix_fmt_friendly;
  doc["enum_formats"] = g_enum_fmts;
  doc["image_mode"] = g_image_mode;
  doc["auto_enhance"] = (g_image_mode > 0) ? 1 : 0;

  // Transport status fields for PC Web UI
  doc["transport"] = transport_name(eff);
  doc["usb_hs_ready"] = is_usb_hs_ready();
  doc["usb_jtag_ready"] = is_usb_jtag_ready();
  doc["dual_port"] = (bool)HAS_DUAL_USB_PORT;

  JsonObject sensor = doc["sensor"].to<JsonObject>();
  sensor["driver"] = g_driver_name;
  sensor["card"] = g_card_name;
  sensor["bus_info"] = g_bus_info;
  sensor["format_name"] = g_sensor_fmt_name;
  sensor["sensor_fps"] = g_sensor_fps;
  sensor["mipi_clk"] = g_mipi_clk;
  sensor["mipi_lanes"] = g_mipi_lanes;
  sensor["i2c_port"] = (int)CAM_I2C_PORT;
  sensor["sda_pin"] = CAM_I2C_SDA_PIN;
  sensor["scl_pin"] = CAM_I2C_SCL_PIN;
  sensor["i2c_freq"] = CAM_I2C_FREQ_HZ;

  JsonObject res = doc["resolution"].to<JsonObject>();
  res["width"] = g_width;
  res["height"] = g_height;
  res["pix_fmt"] = g_pix_fmt_str;
  res["pixel_format"] = g_pix_fmt_friendly;

  JsonObject stats = doc["stats"].to<JsonObject>();
  stats["frames_captured"] = g_frames_captured;
  stats["frames_sent"] = g_frames_sent;
  stats["frames_dropped"] = g_frames_dropped;
  stats["last_jpeg_bytes"] = g_last_jpeg_size;
  stats["last_encode_us"] = g_last_encode_us;
  stats["free_psram"] = (uint32_t)ESP.getFreePsram();
  stats["free_heap"] = (uint32_t)ESP.getFreeHeap();

  JsonObject cfg = doc["config"].to<JsonObject>();
  cfg["jpeg_quality"] = g_jpeg_quality;
  cfg["fps_limit"] = g_fps_limit;
  cfg["pixel_reverse"] = g_pixel_reverse ? 1 : 0;
  cfg["image_mode"] = g_image_mode;
  cfg["auto_enhance"] = (g_image_mode > 0) ? 1 : 0;

  JsonObject params = doc["params"].to<JsonObject>();

  {
    JsonObject p = params["image_mode"].to<JsonObject>();
    p["supported"] = true;
    p["type"] = "int";
    p["min"] = 0;
    p["max"] = 3;
    p["step"] = 1;
    p["default"] = 1;
    p["value"] = g_image_mode;
  }
  {
    JsonObject p = params["jpeg_quality"].to<JsonObject>();
    p["supported"] = true;
    p["type"] = "int";
    p["min"] = 10;
    p["max"] = 95;
    p["step"] = 1;
    p["default"] = 85;
    p["value"] = g_jpeg_quality;
  }
  {
    JsonObject p = params["fps_limit"].to<JsonObject>();
    p["supported"] = true;
    p["type"] = "int";
    p["min"] = 1;
    p["max"] = 50;
    p["step"] = 1;
    p["default"] = 50;
    p["value"] = g_fps_limit;
  }
  {
    JsonObject p = params["pixel_reverse"].to<JsonObject>();
    p["supported"] = true;
    p["type"] = "bool";
    p["min"] = 0;
    p["max"] = 1;
    p["step"] = 1;
    p["default"] = 0;
    p["value"] = g_pixel_reverse ? 1 : 0;
  }

  for (size_t i = 0; i < NUM_CONTROLS; i++) {
    const ControlEntry &e = g_controls[i];
    JsonObject p = params[e.name].to<JsonObject>();
    p["supported"] = e.supported;
    if (e.supported) {
      p["type"] = e.is_bool ? "bool" : "int";
      p["min"] = e.min_val;
      p["max"] = e.max_val;
      p["step"] = e.step;
      p["default"] = e.def_val;
      p["value"] = e.cur_val;
      p["dev"] = (e.target_fd == 0) ? "cam" : "isp";
      cfg[e.name] = e.cur_val;
    }
  }
}

static void send_info_to(TransportKind t, const char *type_str = "info") {
  JsonDocument doc;
  doc["type"] = type_str;
  doc["ok"] = true;
  append_state_fields(doc);
  send_json_packet_to(t, doc);
}

// =====================================================================
// Command Handlers
// =====================================================================
static bool apply_param(const char *param, int32_t value, char *err_msg, size_t err_cap) {
  if (strcmp(param, "jpeg_quality") == 0) {
    if (value < 10) value = 10;
    if (value > 95) value = 95;
    g_jpeg_quality = value;
    return true;
  }
  if (strcmp(param, "fps_limit") == 0) {
    if (value < 1) value = 1;
    if (value > 50) value = 50;
    g_fps_limit = value;
    return true;
  }
  if (strcmp(param, "pixel_reverse") == 0) {
    g_pixel_reverse = (value != 0);
    return true;
  }
  if (strcmp(param, "image_mode") == 0 || strcmp(param, "auto_enhance") == 0) {
    if (value < 0) value = 0;
    if (value > 3) value = 3;
    apply_image_mode(value);
    return true;
  }

  if (!g_cam_ok) {
    snprintf(err_msg, err_cap, "camera not initialized");
    return false;
  }

  ControlEntry *e = find_control(param);
  if (e == nullptr) {
    snprintf(err_msg, err_cap, "unknown param: %s", param);
    return false;
  }
  if (!e->supported) {
    snprintf(err_msg, err_cap, "param not supported by sensor/ISP: %s", param);
    return false;
  }

  // Switch to Manual mode (0) when user explicitly adjusts AE/AWB/Brightness sliders
  if (strcmp(param, "red_balance") == 0 || strcmp(param, "blue_balance") == 0 ||
      strcmp(param, "exposure") == 0 || strcmp(param, "exposure_time") == 0 ||
      strcmp(param, "gain") == 0 || strcmp(param, "brightness") == 0) {
    g_image_mode = 0;
  }

  if (e->max_val > e->min_val) {
    if (value < e->min_val) value = e->min_val;
    if (value > e->max_val) value = e->max_val;
  }
  int fd = (e->target_fd == 0) ? g_fd_cam : g_fd_isp;
  if (!v4l2_set_ctrl(fd, e->active_cid, value)) {
    snprintf(err_msg, err_cap, "ioctl failed for %s (errno=%d)", param, errno);
    return false;
  }
  int32_t readback = value;
  e->cur_val = v4l2_get_ctrl(fd, e->active_cid, readback) ? readback : value;
  return true;
}

static void handle_json_command(TransportKind src_port, const char *line) {
  if (src_port == TRANSPORT_USB_OTG_HS || is_usb_hs_ready()) {
    g_active_transport = TRANSPORT_USB_OTG_HS;
  } else {
    g_active_transport = src_port;
  }

  JsonDocument req;
  DeserializationError err = deserializeJson(req, line);
  if (err) {
    JsonDocument resp;
    resp["type"] = "error";
    resp["ok"] = false;
    resp["error"] = String("json_parse_error: ") + err.c_str();
    send_json_packet_to(src_port, resp);
    return;
  }

  const char *cmd = req["cmd"] | "";

  if (strcmp(cmd, "get_info") == 0) {
    send_info_to(src_port, "info");
    return;
  }

  if (strcmp(cmd, "stream") == 0) {
    bool enable = req["enable"] | false;
    if (enable && !g_cam_ok) {
      g_stream_enabled = false;
      JsonDocument resp;
      resp["type"] = "ack";
      resp["cmd"] = "stream";
      resp["ok"] = false;
      resp["error"] = g_cam_error[0] ? g_cam_error : "camera not initialized";
      append_state_fields(resp);
      send_json_packet_to(src_port, resp);
      return;
    }
    g_stream_enabled = enable;
    g_last_frame_sent_ms = 0;
    JsonDocument resp;
    resp["type"] = "ack";
    resp["cmd"] = "stream";
    resp["ok"] = true;
    append_state_fields(resp);
    send_json_packet_to(src_port, resp);
    return;
  }

  if (strcmp(cmd, "set") == 0) {
    const char *param = req["param"] | "";
    int32_t val = 0;
    if (req["value"].is<bool>()) {
      val = req["value"].as<bool>() ? 1 : 0;
    } else {
      val = req["value"] | 0;
    }

    char err_msg[128] = "";
    bool ok = apply_param(param, val, err_msg, sizeof(err_msg));

    JsonDocument resp;
    resp["type"] = "ack";
    resp["cmd"] = "set";
    resp["param"] = param;
    resp["ok"] = ok;
    if (!ok) {
      resp["error"] = err_msg;
    }
    append_state_fields(resp);
    send_json_packet_to(src_port, resp);
    return;
  }

  if (strcmp(cmd, "set_format") == 0) {
    const char *fmt_req = req["format"] | "UYVY";
    bool ok = false;
    if (g_cam_ok) {
      if (strcmp(fmt_req, "RGB888") == 0 || strcmp(fmt_req, "RGB24") == 0 || strcmp(fmt_req, "RGB3") == 0) {
        ok = set_camera_pixel_format(V4L2_PIX_FMT_RGB24);
      } else if (strcmp(fmt_req, "RGB565") == 0 || strcmp(fmt_req, "RGBP") == 0) {
        ok = set_camera_pixel_format(V4L2_PIX_FMT_RGB565);
      } else {
        ok = set_camera_pixel_format(V4L2_PIX_FMT_UYVY) || set_camera_pixel_format(V4L2_PIX_FMT_YUYV);
      }
      if (ok) {
        apply_image_mode(g_image_mode);
      }
    }
    JsonDocument resp;
    resp["type"] = "ack";
    resp["cmd"] = "set_format";
    resp["ok"] = ok;
    if (!ok) {
      resp["error"] = "set_format failed";
    }
    append_state_fields(resp);
    send_json_packet_to(src_port, resp);
    return;
  }

  if (strcmp(cmd, "reset_defaults") == 0) {
    g_jpeg_quality = 85;
    g_fps_limit = 50;
    g_pixel_reverse = false;
    g_image_mode = 1;
    if (g_cam_ok) {
      for (size_t i = 0; i < NUM_CONTROLS; i++) {
        ControlEntry &e = g_controls[i];
        if (!e.supported) continue;
        if (strcmp(e.name, "red_balance") == 0 || strcmp(e.name, "blue_balance") == 0 ||
            strcmp(e.name, "exposure") == 0 || strcmp(e.name, "exposure_time") == 0 ||
            strcmp(e.name, "gain") == 0 || strcmp(e.name, "brightness") == 0) {
          continue;
        }
        int fd = (e.target_fd == 0) ? g_fd_cam : g_fd_isp;
        if (v4l2_set_ctrl(fd, e.active_cid, e.def_val)) {
          int32_t rb = e.def_val;
          e.cur_val = v4l2_get_ctrl(fd, e.active_cid, rb) ? rb : e.def_val;
        }
      }
      g_auto_rb = 1380.0f;
      g_auto_bb = 1480.0f;
      g_auto_exp = 140.0f;
      g_auto_br = 12.0f;
      apply_image_mode(1);
    }
    JsonDocument resp;
    resp["type"] = "ack";
    resp["cmd"] = "reset_defaults";
    resp["ok"] = true;
    append_state_fields(resp);
    send_json_packet_to(src_port, resp);
    return;
  }

  if (strcmp(cmd, "reinit_cam") == 0) {
    bool ok = init_camera();
    JsonDocument resp;
    resp["type"] = "ack";
    resp["cmd"] = "reinit_cam";
    resp["ok"] = ok;
    if (!ok) {
      resp["error"] = g_cam_error;
    }
    append_state_fields(resp);
    send_json_packet_to(src_port, resp);
    return;
  }

  JsonDocument resp;
  resp["type"] = "error";
  resp["ok"] = false;
  resp["error"] = String("unknown cmd: ") + cmd;
  send_json_packet_to(src_port, resp);
}

static String g_rx_line_hs;
static String g_rx_line_jtag;

static void poll_stream_lines(Stream &s, TransportKind port_kind, String &rx_line) {
  while (s.available() > 0) {
    int ch = s.read();
    if (ch < 0) break;
    char c = (char)ch;
    if (c == '\r') continue;
    if (c == '\n') {
      rx_line.trim();
      if (rx_line.length() > 0) {
        handle_json_command(port_kind, rx_line.c_str());
      }
      rx_line = "";
    } else if (rx_line.length() < 1024) {
      rx_line += c;
    }
  }
}

static void poll_serial_commands() {
#if HAS_DUAL_USB_PORT
  poll_stream_lines(HS_SERIAL, TRANSPORT_USB_OTG_HS, g_rx_line_hs);
  poll_stream_lines(hwSerial, TRANSPORT_USB_JTAG_FS, g_rx_line_jtag);
#else
  poll_stream_lines(Serial, TRANSPORT_USB_JTAG_FS, g_rx_line_jtag);
#endif
}

// =====================================================================
// Frame Capture + Auto AWB/AE + Hardware JPEG Encode
// =====================================================================
static void process_video_frame() {
  if (!g_cam_ok || !g_streaming_started || g_fd_cam < 0) return;

  struct v4l2_buffer buf = {};
  buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  buf.memory = V4L2_MEMORY_MMAP;
  if (ioctl(g_fd_cam, VIDIOC_DQBUF, &buf) != 0) {
    return;
  }

  uint32_t idx = buf.index;
  if (idx >= g_cam_bufs.size()) {
    return;
  }

  g_frames_captured++;

  // Continuously run lightweight closed-loop AWB & AE when Auto mode (1..3) is active
  run_auto_awb_ae(g_cam_bufs[idx].ptr, buf.bytesused);

  uint32_t now_ms = millis();
  uint32_t interval_ms = (g_fps_limit > 0) ? (1000U / (uint32_t)g_fps_limit) : 0U;

  if (g_stream_enabled && (g_last_frame_sent_ms == 0 || (now_ms - g_last_frame_sent_ms) >= interval_ms)) {
    jpeg_enc_input_format_t src_fmt = JPEG_ENCODE_IN_FORMAT_RGB565;
    jpeg_down_sampling_type_t sub_sample = JPEG_DOWN_SAMPLING_YUV420;

    if (g_pix_fmt == V4L2_PIX_FMT_YUYV || g_pix_fmt == V4L2_PIX_FMT_UYVY) {
      src_fmt = JPEG_ENCODE_IN_FORMAT_YUV422;
      sub_sample = JPEG_DOWN_SAMPLING_YUV422;
    } else if (g_pix_fmt == V4L2_PIX_FMT_RGB24) {
      src_fmt = JPEG_ENCODE_IN_FORMAT_RGB888;
      sub_sample = JPEG_DOWN_SAMPLING_YUV420;
    } else if (g_pix_fmt == V4L2_PIX_FMT_GREY) {
      src_fmt = JPEG_ENCODE_IN_FORMAT_GRAY;
      sub_sample = JPEG_DOWN_SAMPLING_GRAY;
    }

    jpeg_encode_cfg_t enc_cfg = {
      .height = g_height,
      .width = g_width,
      .src_type = src_fmt,
      .sub_sample = sub_sample,
      .image_quality = (uint32_t)g_jpeg_quality,
      .pixel_reverse = g_pixel_reverse,
    };

    uint32_t out_size = 0;
    uint32_t t0 = micros();
    esp_err_t err = jpeg_encoder_process(
      g_jpeg_enc,
      &enc_cfg,
      g_cam_bufs[idx].ptr,
      buf.bytesused,
      g_jpeg_out_buf,
      (uint32_t)g_jpeg_out_cap,
      &out_size
    );
    uint32_t dt_us = micros() - t0;

    // Return V4L2 buffer immediately after HW JPEG encode so CSI/ISP captures next frame during USB TX
    if (ioctl(g_fd_cam, VIDIOC_QBUF, &buf) != 0) {
      snprintf(g_cam_error, sizeof(g_cam_error), "VIDIOC_QBUF failed (errno=%d)", errno);
    }

    if (err == ESP_OK && out_size > 0) {
      g_last_encode_us = dt_us;
      g_last_jpeg_size = out_size;
      if (send_jpeg_packet(g_jpeg_out_buf, out_size, (uint16_t)g_width, (uint16_t)g_height, now_ms)) {
        g_last_frame_sent_ms = now_ms;
        g_frames_sent++;
      } else {
        g_frames_dropped++;
      }
    } else {
      g_frames_dropped++;
      snprintf(g_cam_error, sizeof(g_cam_error), "jpeg_encoder_process err=%s", esp_err_to_name(err));
    }
    return;
  }

  if (ioctl(g_fd_cam, VIDIOC_QBUF, &buf) != 0) {
    snprintf(g_cam_error, sizeof(g_cam_error), "VIDIOC_QBUF failed (errno=%d)", errno);
  }
}

// =====================================================================
// Setup & Loop
// =====================================================================
void setup() {
  Serial0.begin(115200);

#if HAS_DUAL_USB_PORT
  // USB OTG High-Speed (480 Mbps) on USBSerial (Serial)
  HS_SERIAL.enableReboot(false);
  HS_SERIAL.setRxBufferSize(4096);
  HS_SERIAL.begin(115200);
  HS_SERIAL.setTxTimeoutMs(80);

  // USB-Serial/JTAG Full-Speed (12 Mbps) on hwSerial (COM16)
  hwSerial.setTxBufferSize(32768);
  hwSerial.setRxBufferSize(4096);
  hwSerial.begin(115200);
  hwSerial.setTxTimeoutMs(30);
#else
  Serial.setTxBufferSize(32768);
  Serial.setRxBufferSize(4096);
  Serial.begin(115200);
  Serial.setTxTimeoutMs(50);
#endif

  g_prev_vprintf = esp_log_set_vprintf(captured_esp_log_vprintf);

  g_rx_line_hs.reserve(256);
  g_rx_line_jtag.reserve(256);

  init_camera();

  delay(200);
  if (is_usb_hs_ready()) {
    g_active_transport = TRANSPORT_USB_OTG_HS;
    send_info_to(TRANSPORT_USB_OTG_HS, "boot");
    g_hs_boot_sent = true;
  }
  if (is_usb_jtag_ready() && (bool)hwSerial) {
    if (g_active_transport == TRANSPORT_NONE) {
      g_active_transport = TRANSPORT_USB_JTAG_FS;
    }
    send_info_to(TRANSPORT_USB_JTAG_FS, "boot");
    g_jtag_boot_sent = true;
  }
}

void loop() {
#if HAS_DUAL_USB_PORT
  if (!g_hs_boot_sent && is_usb_hs_ready()) {
    g_hs_boot_sent = true;
    g_active_transport = TRANSPORT_USB_OTG_HS;
    send_info_to(TRANSPORT_USB_OTG_HS, "boot");
  }
  if (!g_jtag_boot_sent && (bool)hwSerial) {
    g_jtag_boot_sent = true;
    if (g_active_transport == TRANSPORT_NONE) {
      g_active_transport = TRANSPORT_USB_JTAG_FS;
    }
    send_info_to(TRANSPORT_USB_JTAG_FS, "boot");
  }
#endif

  poll_serial_commands();
  process_video_frame();
  if (!g_cam_ok) {
    delay(5);
  }
}
