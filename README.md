# ESP32-P4 OV5647 CSI Studio

Hệ thống streaming video và tinh chỉnh toàn diện camera **OV5647 5MP (MIPI-CSI)** trên bo mạch **Guition JC-ESP32P4-M3-DEV** truyền tải qua **USB 2.0 OTG High-Speed (480 Mbps)**, tích hợp **Hardware ISP/IPA** và **Hardware JPEG Encoder**, đi kèm giao diện **PC Web Dashboard** điều khiển thời gian thực.

---

## Cấu trúc thư mục

```text
esp32p4-ov5647-csi-studio/
├── firmware_idf/              # Firmware chính thức ESP-IDF v5.5.7 (Pro v2, đa độ phân giải runtime)
│   ├── main/
│   │   ├── main.c             # MIPI-CSI + Hardware ISP/IPA + Hardware JPEG + TinyUSB OTG HS + Binary/JSON protocol
│   │   ├── ov5647_pro_ipa.json# Cấu hình IPA tùy biến (CCM, Gamma WDR, AWB, AE, Denoise, Sharpen)
│   │   ├── idf_component.yml  # Khai báo component ESP-IDF
│   │   └── CMakeLists.txt
│   ├── CMakeLists.txt
│   ├── dependencies.lock
│   └── sdkconfig.defaults     # Cấu hình chuẩn ESP32-P4 400MHz, 32MB PSRAM, TinyUSB HS 32KB TX FIFO
├── pc_viewer/                 # PC Web Dashboard (Python Serial Bridge + Web UI)
│   ├── pc_viewer.py           # Cầu nối USB CDC <-> WebSocket/HTTP Server
│   ├── start_viewer.bat       # Script khởi chạy nhanh trên Windows
│   └── web/index.html         # Giao diện điều khiển live stream, ISP/IPA, chụp ảnh, preset
└── firmware_arduino_legacy/   # Bản Arduino Core 3.3.11 (cố định 800x800, giữ lại để tham khảo)
    └── esp32p4_ov5647_csi_stream.ino
```

---

## Sơ đồ chân & Phần cứng (Guition JC-ESP32P4-M3-DEV)

| Thành phần | Kết nối / Cấu hình |
|---|---|
| **Cảm biến Camera** | OV5647 5MP qua cáp FPC 15-pin (`J3`), **2-lane MIPI-CSI** |
| **Giao tiếp I2C (SCCB)** | `SDA = GPIO7`, `SCL = GPIO8`, `I2C0 @ 400 kHz` |
| **Chân điều khiển** | `RESET = -1`, `PWDN = -1` (không nối GPIO, cấp nguồn trực tiếp) |
| **SoC & Bộ nhớ** | ESP32-P4 (rev v3.2) @ 400 MHz, Flash 16 MB, HEX PSRAM 32 MB @ 200 MHz |

### Lưu ý 3 cổng USB-C trên bo mạch
1. **UART0**: Cổng UART truyền thống qua chip chuyển đổi.
2. **USB-Serial/JTAG (Full-Speed 12 Mbps)**: Dùng để **nạp firmware (`idf.py flash`) và xem log/debug console** (ví dụ `COM16`).
3. **USB 2.0 OTG High-Speed (480 Mbps)**: Cổng **TinyUSB CDC** chuyên dụng cho **stream JPEG tốc độ cao** và nhận lệnh JSON từ `pc_viewer.py` (ví dụ `COM6`).

---

## Các tối ưu nổi bật (ESP-IDF Pro v2)

- **Chuyển đổi độ phân giải & định dạng ngay tại runtime (không cần nạp lại firmware):**
  - `1280x960 @ 45fps (RAW10)` — Mặc định (4:3 binning sắc nét, trường nhìn rộng).
  - `1920x1080 @ 30fps (RAW10)` — Full HD 1080p.
  - `800x800 @ 50fps (RAW8)` — Tốc độ khung hình cao, băng thông nhẹ.
- **Tinh chỉnh hình ảnh Pro v2 (`firmware_idf/main/ov5647_pro_ipa.json` + `main.c`):**
  - **CCM cân bằng màu**: Giảm >2× nhiễu màu (chroma noise) và triệt hiện tượng ám tím.
  - **Loại bỏ `acc.blc` chồng lấn**: Tránh hiệu chỉnh mức đen (Black Level) bị lặp giữa cảm biến và ISP.
  - **OV5647 Hardware Night Mode quang học**: Tự động hạ frame rate / kéo dài tích phân quang học khi thiếu sáng.
  - **Adaptive WDR Gamma 16 điểm**: Nâng sáng vùng tối/khuôn mặt khi ngược sáng mà không làm cháy nền.
  - **Neutral-Gray AWB**: Cân bằng trắng trung tính với dải `red_balance` (`880..1380`) và `blue_balance` (`880..1280`).
  - **Center-Weighted + Highlight-Protected AE**: Đo sáng ưu tiên vùng trung tâm kết hợp bảo vệ vùng sáng gắt (`highlight_protect`).
  - **Khử nhiễu & tăng nét thông minh**: Tích hợp DPC (Dead Pixel Correction), Demosaic, Bayer Denoise và Sharpen ngưỡng cao tránh khuếch đại nhiễu hạt.
  - **Cache control chỉ-ghi**: Loại bỏ lỗi log `get_ext_ctrl=106` khi đồng bộ tham số điều khiển.
- **TinyUSB High-Speed FIFO Fix (`sdkconfig.defaults`):**
  - Thiết lập `CONFIG_TINYUSB_CDC_TX_BUFSIZE=32768` nhằm tránh lỗi tràn biến `uint16_t` bên trong `tu_fifo_t` của TinyUSB khi đặt `65536`.

---

## Hướng dẫn nhanh

### 1. Build & nạp firmware ESP-IDF (`v5.5.7`)
Mở môi trường ESP-IDF (`v5.5.7`) và chạy trong thư mục `firmware_idf/`:

```bash
cd firmware_idf
idf.py set-target esp32p4
idf.py build
idf.py -p COM16 flash
```
*(Thay `COM16` bằng cổng **USB-Serial/JTAG** thực tế trên máy của bạn.)*

### 2. Chạy PC Web Dashboard
Cài đặt thư viện `pyserial` và khởi chạy dashboard:

```bash
pip install pyserial
python pc_viewer/pc_viewer.py --http-port 8765
```
Hoặc chạy trực tiếp file `pc_viewer/start_viewer.bat` trên Windows, sau đó mở trình duyệt tại:
- `http://127.0.0.1:8765`

> **Lưu ý trên Windows (Driver USB OTG High-Speed):**
> Nếu cổng **USB 2.0 OTG HS** bị Windows nhận nhầm thành `Android ADB Interface` do xung đột driver `oem143.inf` (ChimeraTool), hãy mở Command Prompt/PowerShell với quyền **Administrator** và gỡ driver xung đột:
> ```cmd
> pnputil /delete-driver oem143.inf /uninstall
> ```
> Hoặc mở **Device Manager**, chọn thiết bị và cập nhật thủ công sang **`USB Serial Device`**.

---

## Giao thức truyền thông (Binary + JSON)

### Giao thức Binary (USB CDC Stream)
Mỗi gói tin truyền từ ESP32-P4 lên PC bắt đầu bằng 4-byte Magic Header:
- `\xAA\x55JP` — Khung hình **JPEG** (theo sau là độ dài payload, metadata khung hình & dữ liệu ảnh JPEG phần cứng).
- `\xAA\x55JS` — Gói phản hồi **JSON** (trạng thái hệ thống, thông số camera, danh sách độ phân giải).

### Các lệnh JSON (PC -> ESP32-P4)
| Lệnh (`cmd`) | Mô tả |
|---|---|
| `get_info` | Lấy thông tin phần cứng, độ phân giải hiện tại và toàn bộ giá trị thông số camera |
| `stream` | Bật / tắt luồng truyền video JPEG |
| `set` | Cập nhật một hoặc nhiều tham số hình ảnh / ISP / cảm biến |
| `set_resolution` | Chuyển đổi độ phân giải runtime (`1280x960`, `1920x1080`, `800x800`) |
| `set_format` | Đổi định dạng màu / luồng đầu ra |
| `reset_defaults` | Khôi phục toàn bộ thông số ISP/IPA và cảm biến về mặc định Pro v2 |
| `reinit_cam` | Khởi tạo lại pipeline MIPI-CSI + ISP |

### Danh sách tham số điều khiển (`set`)
- **Chế độ & xử lý ISP:** `image_mode`, `denoise`, `sharpen`, `wdr`, `highlight_protect`
- **Luồng JPEG & FPS:** `jpeg_quality`, `fps_limit`
- **Phơi sáng & Màu sắc:** `exposure`, `brightness`, `contrast`, `saturation`, `hue`, `red_balance`, `blue_balance`
- **Hình học & Kiểm thử:** `vflip`, `hflip`, `test_pattern`

---

## Ghi chú về `firmware_arduino_legacy/`

Thư mục `firmware_arduino_legacy/` chứa file `esp32p4_ov5647_csi_stream.ino` viết trên **Arduino Core 3.3.11** (cố định độ phân giải `800x800`), được giữ lại để đối chiếu và tham khảo. Đối với mọi nhu cầu sử dụng thực tế, hãy sử dụng `firmware_idf/` (ESP-IDF Pro v2).
