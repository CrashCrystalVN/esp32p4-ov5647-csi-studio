#!/usr/bin/env python3
"""
PC Web Dashboard & Serial Bridge for OV5647 on Guition ESP32-P4.
Uses Python standard library + pyserial only.
"""

import argparse
import collections
import datetime
import json
import os
import socketserver
import struct
import sys
import threading
import time
import urllib.parse
import webbrowser
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, HTTPServer
from typing import Any, Dict, List, Optional, Tuple

import serial
import serial.tools.list_ports

MAGIC_JPEG = b"\xAA\x55JP"
MAGIC_JSON = b"\xAA\x55JS"
JPEG_FOOTER = b"\r\n"
MAX_FRAME_LEN = 4 * 1024 * 1024  # 4 MB buffer for Full HD 1920x1080 JPEG frames

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
WEB_DIR = os.path.join(BASE_DIR, "web")
PRESETS_PATH = os.path.join(BASE_DIR, "presets.json")


class ThreadingHTTPServer(socketserver.ThreadingMixIn, HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def find_esp32_ports() -> List[Dict[str, Any]]:
    ports = []
    for p in serial.tools.list_ports.comports():
        vid = p.vid
        pid = p.pid
        hwid = p.hwid or ""
        hwid_up = hwid.upper()
        is_espressif = (vid == 0x303A) or ("VID_303A" in hwid_up)
        is_jtag = is_espressif and ((pid == 0x1001) or ("PID_1001" in hwid_up))
        is_usb_hs = is_espressif and not is_jtag

        if is_usb_hs:
            port_kind = "usb_otg_hs"
            transport_label = "USB OTG HS (480 Mbps)"
            priority = 0
        elif is_jtag:
            port_kind = "usb_jtag_fs"
            transport_label = "USB JTAG/Serial (12 Mbps)"
            priority = 1
        else:
            port_kind = "other"
            transport_label = ""
            priority = 2

        ports.append({
            "device": p.device,
            "description": p.description or "",
            "hwid": hwid,
            "vid": f"0x{vid:04X}" if vid is not None else None,
            "pid": f"0x{pid:04X}" if pid is not None else None,
            "is_esp32p4": is_espressif,
            "is_usb_hs": is_usb_hs,
            "port_kind": port_kind,
            "transport_label": transport_label,
            "_priority": priority,
        })
    ports.sort(key=lambda x: (x["_priority"], x["device"]))
    for item in ports:
        item.pop("_priority", None)
    return ports


def auto_select_port() -> str:
    ports = find_esp32_ports()
    for p in ports:
        if p["is_usb_hs"]:
            return p["device"]
    for p in ports:
        if p["is_esp32p4"]:
            return p["device"]
    for p in ports:
        if p["device"].upper() == "COM16":
            return p["device"]
    return "COM16"


def resolve_default_port(requested: Optional[str]) -> str:
    if requested and requested.lower() != "auto":
        return requested
    return auto_select_port()


class CameraBridge:
    def __init__(self, initial_port: str):
        self._lock = threading.Lock()
        self._frame_cond = threading.Condition()
        self._ack_cond = threading.Condition()

        self._target_port: str = initial_port
        self._user_disconnected: bool = False
        self._reconnect_event = threading.Event()
        self._stop_event = threading.Event()

        self._ser: Optional[serial.Serial] = None
        self._write_lock = threading.Lock()
        self._connected: bool = False
        self._connect_error: str = ""

        # Latest parsed JSON info from ESP32-P4
        self._latest_info: Dict[str, Any] = {}
        self._last_ack: Optional[Dict[str, Any]] = None
        self._ack_seq: int = 0

        # Latest JPEG frame & stream stats
        self._latest_jpeg: Optional[bytes] = None
        self._frame_seq: int = 0
        self._frame_width: int = 0
        self._frame_height: int = 0
        self._frame_ts_ms: int = 0
        self._total_frames: int = 0
        self._dropped_sync: int = 0
        self._frame_history: collections.deque = collections.deque()  # (mono_ts, byte_len)
        self._last_frame_mono: float = 0.0

        # Logs ring buffer
        self._logs: collections.deque = collections.deque(maxlen=120)
        self._log_seq: int = 0

        self._rx_buf = bytearray()
        self._last_info_poll: float = 0.0

        self._thread = threading.Thread(target=self._worker_loop, name="SerialBridge", daemon=True)

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        self._reconnect_event.set()
        with self._frame_cond:
            self._frame_cond.notify_all()
        with self._ack_cond:
            self._ack_cond.notify_all()
        self._close_serial()
        if self._thread.is_alive():
            self._thread.join(timeout=2.0)

    def add_log(self, level: str, message: str) -> None:
        ts = datetime.datetime.now().strftime("%H:%M:%S")
        with self._lock:
            self._log_seq += 1
            self._logs.append({
                "seq": self._log_seq,
                "time": ts,
                "level": level,
                "message": message,
            })

    def _close_serial(self) -> None:
        ser = None
        with self._lock:
            ser = self._ser
            self._ser = None
            was_connected = self._connected
            self._connected = False
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass
            if was_connected:
                self.add_log("warn", f"Đã ngắt kết nối cổng {self._target_port}")

    def connect(self, port: str, wait_info_timeout: float = 2.5) -> Dict[str, Any]:
        resolved = resolve_default_port(port)
        with self._lock:
            self._target_port = resolved
            self._user_disconnected = False
            self._connect_error = ""
            old_ack_seq = self._ack_seq
        self.add_log("info", f"Đang kết nối tới {resolved}...")
        self._close_serial()
        self._reconnect_event.set()

        deadline = time.monotonic() + wait_info_timeout
        with self._ack_cond:
            while time.monotonic() < deadline:
                with self._lock:
                    if self._connected and self._ack_seq > old_ack_seq and self._latest_info:
                        break
                    if self._connect_error and not self._connected:
                        # Give one quick retry window if port is settling
                        pass
                rem = deadline - time.monotonic()
                if rem <= 0:
                    break
                self._ack_cond.wait(timeout=min(0.15, rem))

        return self.get_status()

    def disconnect(self) -> Dict[str, Any]:
        with self._lock:
            self._user_disconnected = True
            self._connect_error = ""
        # Politely turn off stream before closing so firmware stops encoding
        if self._connected:
            try:
                self._send_raw_json({"cmd": "stream", "enable": False})
                time.sleep(0.05)
            except Exception:
                pass
        self._close_serial()
        self._reconnect_event.set()
        return self.get_status()

    def _open_serial(self, port: str) -> Optional[serial.Serial]:
        is_usb_hs = any(
            p["device"].upper() == port.upper() and p.get("is_usb_hs")
            for p in find_esp32_ports()
        )
        # TinyUSB USBCDC::operator bool() requires BOTH DTR=True and RTS=True;
        # leave DTR/RTS untouched before open() on USB OTG HS, and keep RTS=False on HWCDC JTAG (PID_1001).
        ser = serial.Serial()
        ser.port = port
        ser.baudrate = 115200
        ser.timeout = 0.01
        ser.write_timeout = 0.5
        if not is_usb_hs:
            ser.dtr = True
            ser.rts = False
        ser.open()
        try:
            ser.set_buffer_size(rx_size=262144, tx_size=32768)
        except Exception:
            pass
        try:
            if is_usb_hs:
                # Guarantee USBCDC::connected == true on TinyUSB CDC
                ser.rts = False
                ser.dtr = False
                time.sleep(0.03)
                ser.rts = True
                ser.dtr = True
                time.sleep(0.05)
            else:
                ser.dtr = True
                ser.rts = False
        except Exception:
            pass
        return ser

    def _send_raw_json(self, payload: Dict[str, Any]) -> bool:
        line = (json.dumps(payload, separators=(",", ":")) + "\n").encode("utf-8")
        with self._write_lock:
            with self._lock:
                ser = self._ser
                connected = self._connected
            if not connected or ser is None:
                return False
            try:
                ser.write(line)
                ser.flush()
                return True
            except Exception as exc:
                self.add_log("error", f"Lỗi ghi Serial: {exc}")
                return False

    def send_command(
        self,
        payload: Dict[str, Any],
        expect_cmd: Optional[str] = None,
        expect_param: Optional[str] = None,
        timeout: float = 2.5,
    ) -> Tuple[bool, Dict[str, Any]]:
        with self._lock:
            if not self._connected:
                return False, {"ok": False, "error": "Chưa kết nối cổng Serial"}
            start_seq = self._ack_seq

        if not self._send_raw_json(payload):
            return False, {"ok": False, "error": "Gửi lệnh xuống ESP32-P4 thất bại"}

        deadline = time.monotonic() + timeout
        with self._ack_cond:
            while True:
                with self._lock:
                    if self._ack_seq > start_seq and self._last_ack is not None:
                        ack = self._last_ack
                        atype = ack.get("type", "")
                        acmd = ack.get("cmd", "")
                        aparam = ack.get("param", "")
                        if expect_cmd == "get_info" and atype == "info":
                            return bool(ack.get("ok", True)), ack
                        if expect_cmd and atype == "ack" and acmd == expect_cmd:
                            if expect_param is None or aparam == expect_param:
                                return bool(ack.get("ok", False)), ack
                        if atype == "error":
                            return False, ack
                        start_seq = self._ack_seq
                rem = deadline - time.monotonic()
                if rem <= 0:
                    return False, {"ok": False, "error": f"Hết thời gian chờ phản hồi ({payload.get('cmd')})"}
                self._ack_cond.wait(timeout=min(0.2, rem))

    def _worker_loop(self) -> None:
        while not self._stop_event.is_set():
            with self._lock:
                user_disc = self._user_disconnected
                target_port = self._target_port

            if user_disc:
                self._close_serial()
                self._reconnect_event.wait(timeout=0.3)
                self._reconnect_event.clear()
                continue

            if not self._connected:
                try:
                    ser = self._open_serial(target_port)
                    with self._lock:
                        self._ser = ser
                        self._connected = True
                        self._connect_error = ""
                        self._rx_buf.clear()
                        self._last_info_poll = time.monotonic()
                    self.add_log("ok", f"Đã kết nối {target_port}")
                    # Brief settle then request full info
                    time.sleep(0.12)
                    self._send_raw_json({"cmd": "get_info"})
                except Exception as exc:
                    with self._lock:
                        self._connect_error = str(exc)
                        self._connected = False
                        self._ser = None
                    self._reconnect_event.wait(timeout=1.2)
                    self._reconnect_event.clear()
                    continue

            # Connected: read incoming framed packets in large chunks (32-64 KB) for 50 FPS HS USB
            try:
                ser = self._ser
                if ser is None:
                    continue
                waiting = ser.in_waiting
                if waiting > 0:
                    chunk = ser.read(min(waiting, 65536))
                else:
                    chunk = ser.read(1)
                    if chunk:
                        w2 = ser.in_waiting
                        if w2 > 0:
                            chunk += ser.read(min(w2, 65536))
                if chunk:
                    self._rx_buf.extend(chunk)
                    self._parse_rx_buffer()
                else:
                    # Periodic gentle stats refresh (every 1.5s)
                    now = time.monotonic()
                    if now - self._last_info_poll >= 1.5:
                        self._last_info_poll = now
                        self._send_raw_json({"cmd": "get_info"})
            except (serial.SerialException, OSError, ValueError) as exc:
                self.add_log("error", f"Mất kết nối {target_port}: {exc}")
                with self._lock:
                    self._connect_error = str(exc)
                self._close_serial()
                time.sleep(0.6)
            except Exception as exc:
                self.add_log("error", f"Lỗi đọc Serial: {exc}")
                time.sleep(0.1)

    def _parse_rx_buffer(self) -> None:
        buf = self._rx_buf
        while len(buf) >= 4:
            idx_jp = buf.find(MAGIC_JPEG)
            idx_js = buf.find(MAGIC_JSON)

            if idx_jp == -1 and idx_js == -1:
                # Keep trailing 3 bytes in case magic spans across read chunks
                if len(buf) > 3:
                    dropped = len(buf) - 3
                    del buf[:dropped]
                    with self._lock:
                        self._dropped_sync += dropped
                return

            if idx_jp != -1 and (idx_js == -1 or idx_jp < idx_js):
                idx = idx_jp
                is_jpeg = True
            else:
                idx = idx_js
                is_jpeg = False

            if idx > 0:
                del buf[:idx]
                with self._lock:
                    self._dropped_sync += idx

            if is_jpeg:
                # Header: 4 magic + 4 len + 2 w + 2 h + 4 ts_ms = 16 bytes
                if len(buf) < 16:
                    return
                length, width, height, ts_ms = struct.unpack_from("<IHHI", buf, 4)
                if length == 0 or length > MAX_FRAME_LEN:
                    # Invalid length -> skip past magic and resync
                    del buf[:4]
                    with self._lock:
                        self._dropped_sync += 4
                    continue
                total_needed = 16 + length + 2
                if len(buf) < total_needed:
                    return
                jpeg_bytes = bytes(buf[16 : 16 + length])
                footer = bytes(buf[16 + length : total_needed])
                if footer != JPEG_FOOTER:
                    # Resync carefully: if valid JPEG EOI found, still keep or resync past magic
                    if jpeg_bytes.startswith(b"\xFF\xD8") and jpeg_bytes.endswith(b"\xFF\xD9"):
                        del buf[: 16 + length]
                        self._on_jpeg_frame(jpeg_bytes, width, height, ts_ms)
                    else:
                        del buf[:4]
                        with self._lock:
                            self._dropped_sync += 4
                    continue

                del buf[:total_needed]
                self._on_jpeg_frame(jpeg_bytes, width, height, ts_ms)
            else:
                # Header: 4 magic + 4 len = 8 bytes
                if len(buf) < 8:
                    return
                (length,) = struct.unpack_from("<I", buf, 4)
                if length == 0 or length > 128 * 1024:
                    del buf[:4]
                    with self._lock:
                        self._dropped_sync += 4
                    continue
                total_needed = 8 + length
                if len(buf) < total_needed:
                    return
                raw_json = bytes(buf[8:total_needed])
                del buf[:total_needed]
                self._on_json_packet(raw_json)

    def _on_jpeg_frame(self, jpeg_bytes: bytes, width: int, height: int, ts_ms: int) -> None:
        now = time.monotonic()
        with self._frame_cond:
            self._latest_jpeg = jpeg_bytes
            self._frame_seq += 1
            self._frame_width = width
            self._frame_height = height
            self._frame_ts_ms = ts_ms
            self._total_frames += 1
            self._last_frame_mono = now
            self._frame_history.append((now, len(jpeg_bytes)))
            cutoff = now - 2.0
            while self._frame_history and self._frame_history[0][0] < cutoff:
                self._frame_history.popleft()
            self._frame_cond.notify_all()

    def _on_json_packet(self, raw_json: bytes) -> None:
        try:
            text = raw_json.decode("utf-8", errors="replace")
            obj = json.loads(text)
        except Exception as exc:
            self.add_log("error", f"JSON lỗi từ ESP32-P4: {exc}")
            return

        ptype = obj.get("type", "")
        with self._ack_cond:
            with self._lock:
                # Update state fields if packet carries sensor/config/params
                if "params" in obj or "cam_ok" in obj:
                    self._latest_info = obj
                self._last_ack = obj
                self._ack_seq += 1
            self._ack_cond.notify_all()

        # Log meaningful events (skip noisy periodic get_info unless error)
        if ptype == "boot":
            cam_ok = obj.get("cam_ok", False)
            if cam_ok:
                res = obj.get("resolution", {})
                self.add_log("ok", f"ESP32-P4 boot: Camera OK ({res.get('width', 0)}x{res.get('height', 0)})")
            else:
                self.add_log("error", f"ESP32-P4 boot: Camera lỗi - {obj.get('error', '')}")
        elif ptype == "ack":
            cmd = obj.get("cmd", "")
            ok = obj.get("ok", False)
            if cmd == "set":
                param = obj.get("param", "")
                val = obj.get("config", {}).get(param, "")
                if ok:
                    self.add_log("info", f"Đã đặt {param} = {val}")
                else:
                    self.add_log("error", f"Lỗi đặt {param}: {obj.get('error', '')}")
            elif cmd == "stream":
                st = obj.get("stream", False)
                if ok:
                    self.add_log("ok", f"Stream: {'Đang chạy' if st else 'Đã dừng'}")
                else:
                    self.add_log("error", f"Stream lỗi: {obj.get('error', '')}")
            elif cmd == "set_format":
                pf = obj.get("pixel_format", "")
                self.add_log("ok" if ok else "error", f"Định dạng màu: {pf}" if ok else f"Đổi định dạng lỗi: {obj.get('error', '')}")
            elif cmd == "set_resolution":
                r_obj = obj.get("resolution", {})
                r_str = r_obj.get("name") or f"{r_obj.get('width', 0)}x{r_obj.get('height', 0)}"
                self.add_log("ok" if ok else "error", f"Độ phân giải: {r_str}" if ok else f"Đổi độ phân giải lỗi: {obj.get('error', '')}")
            elif cmd == "reset_defaults":
                self.add_log("ok" if ok else "error", "Đã khôi phục mặc định" if ok else f"Reset lỗi: {obj.get('error', '')}")
            elif cmd == "reinit_cam":
                self.add_log("ok" if ok else "error", "Khởi tạo lại camera thành công" if ok else f"Re-init lỗi: {obj.get('error', '')}")
        elif ptype == "error":
            self.add_log("error", f"ESP32-P4 báo lỗi: {obj.get('error', '')}")

    def wait_next_frame(self, last_seq: int, timeout: float = 0.5) -> Tuple[int, Optional[bytes]]:
        with self._frame_cond:
            if self._frame_seq == last_seq and not self._stop_event.is_set():
                self._frame_cond.wait(timeout=timeout)
            if self._frame_seq != last_seq and self._latest_jpeg is not None:
                return self._frame_seq, self._latest_jpeg
            return last_seq, None

    def get_latest_jpeg(self) -> Tuple[Optional[bytes], int, int]:
        with self._frame_cond:
            return self._latest_jpeg, self._frame_width, self._frame_height

    def get_status(self) -> Dict[str, Any]:
        now = time.monotonic()
        with self._frame_cond:
            # Prune stale history
            cutoff = now - 2.0
            while self._frame_history and self._frame_history[0][0] < cutoff:
                self._frame_history.popleft()
            hist = list(self._frame_history)
            last_frame_mono = self._last_frame_mono
            frame_bytes = len(self._latest_jpeg) if self._latest_jpeg else 0
            total_frames = self._total_frames
            fw = self._frame_width
            fh = self._frame_height
            fts = self._frame_ts_ms

        fps = 0.0
        kbps = 0.0
        if len(hist) >= 2 and (now - last_frame_mono) < 1.5:
            span = hist[-1][0] - hist[0][0]
            if span > 0.05:
                fps = (len(hist) - 1) / span
                total_b = sum(item[1] for item in hist[1:])
                kbps = (total_b / 1024.0) / span
        elif len(hist) == 1 and (now - last_frame_mono) < 1.2:
            fps = 1.0
            kbps = hist[0][1] / 1024.0

        with self._lock:
            connected = self._connected
            port = self._target_port
            user_disc = self._user_disconnected
            err = self._connect_error
            info = dict(self._latest_info) if self._latest_info else {}
            dropped_sync = self._dropped_sync
            logs = list(self._logs)

        transport = info.get("transport") if connected else "none"
        if connected and not transport:
            transport = "none"

        res_obj = info.get("resolution", {}) if isinstance(info.get("resolution"), dict) else {}
        cfg_obj = info.get("config", {}) if isinstance(info.get("config"), dict) else {}
        res_name = cfg_obj.get("resolution") or res_obj.get("name") or ""
        if not res_name and res_obj.get("width") and res_obj.get("height"):
            res_name = f"{res_obj.get('width')}x{res_obj.get('height')}"

        return {
            "connected": connected,
            "port": port,
            "user_disconnected": user_disc,
            "connect_error": err,
            "cam_ok": bool(info.get("cam_ok", False)) if connected else False,
            "stream": bool(info.get("stream", False)) if connected else False,
            "transport": transport,
            "usb_hs_ready": bool(info.get("usb_hs_ready", False)) if connected else False,
            "usb_jtag_ready": bool(info.get("usb_jtag_ready", False)) if connected else False,
            "dual_port": bool(info.get("dual_port", False)) if connected else False,
            "ipa_active": bool(info.get("ipa_active", False)) if connected else False,
            "pixel_format": info.get("pixel_format", "") if connected else "",
            "image_mode": info.get("image_mode", cfg_obj.get("image_mode", 1)) if connected else 1,
            "resolution_name": res_name if connected else "",
            "supported_resolutions": info.get("supported_resolutions", []) if connected else [],
            "info": info,
            "pc_stats": {
                "fps": round(fps, 1),
                "kbps": round(kbps, 1),
                "frame_bytes": frame_bytes,
                "total_frames": total_frames,
                "width": fw,
                "height": fh,
                "timestamp_ms": fts,
                "dropped_sync": dropped_sync,
            },
            "logs": logs[-50:],
        }


def load_presets() -> Dict[str, Any]:
    if not os.path.exists(PRESETS_PATH):
        return {}
    try:
        with open(PRESETS_PATH, "r", encoding="utf-8") as f:
            data = json.load(f)
            return data if isinstance(data, dict) else {}
    except Exception:
        return {}


def save_presets(presets: Dict[str, Any]) -> None:
    with open(PRESETS_PATH, "w", encoding="utf-8") as f:
        json.dump(presets, f, ensure_ascii=False, indent=2)


def make_handler(bridge: CameraBridge):
    class DashboardHandler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, format: str, *args: Any) -> None:
            # Suppress noisy HTTP access logs in console
            pass

        def _send_json(self, data: Any, status: int = 200) -> None:
            body = json.dumps(data, ensure_ascii=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _read_json_body(self) -> Dict[str, Any]:
            length = int(self.headers.get("Content-Length", "0") or 0)
            if length <= 0:
                return {}
            raw = self.rfile.read(min(length, 1024 * 1024))
            return json.loads(raw.decode("utf-8"))

        def do_GET(self) -> None:
            parsed = urllib.parse.urlparse(self.path)
            path = parsed.path

            if path == "/" or path == "/index.html":
                html_path = os.path.join(WEB_DIR, "index.html")
                if not os.path.exists(html_path):
                    self.send_error(HTTPStatus.NOT_FOUND, "web/index.html not found")
                    return
                with open(html_path, "rb") as f:
                    content = f.read()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(content)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(content)
                return

            if path == "/api/ports":
                self._send_json({"ok": True, "ports": find_esp32_ports()})
                return

            if path == "/api/status":
                qs = urllib.parse.parse_qs(parsed.query)
                if qs.get("refresh") == ["1"]:
                    bridge.send_command({"cmd": "get_info"}, expect_cmd="get_info", timeout=1.5)
                self._send_json(bridge.get_status())
                return

            if path == "/api/presets":
                self._send_json({"ok": True, "presets": load_presets()})
                return

            if path == "/snapshot.jpg":
                jpeg_bytes, _, _ = bridge.get_latest_jpeg()
                if not jpeg_bytes:
                    self._send_json({"ok": False, "error": "Chưa có frame JPEG nào để chụp"}, status=503)
                    return
                ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
                fname = f"ov5647_{ts}.jpg"
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(jpeg_bytes)))
                self.send_header("Content-Disposition", f'attachment; filename="{fname}"')
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(jpeg_bytes)
                return

            if path == "/stream.mjpg":
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0")
                self.send_header("Pragma", "no-cache")
                self.send_header("Connection", "close")
                self.end_headers()

                last_seq = 0
                # Push existing frame immediately if available
                jpeg_now, _, _ = bridge.get_latest_jpeg()
                if jpeg_now is not None:
                    with bridge._frame_cond:
                        last_seq = bridge._frame_seq
                        jpeg_now = bridge._latest_jpeg
                    if jpeg_now:
                        try:
                            hdr = (
                                b"--frame\r\n"
                                b"Content-Type: image/jpeg\r\n"
                                + f"Content-Length: {len(jpeg_now)}\r\n\r\n".encode("ascii")
                            )
                            self.wfile.write(hdr + jpeg_now + b"\r\n")
                            self.wfile.flush()
                        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
                            return

                while not bridge._stop_event.is_set():
                    new_seq, frame = bridge.wait_next_frame(last_seq, timeout=0.5)
                    if frame is None:
                        continue
                    last_seq = new_seq
                    try:
                        hdr = (
                            b"--frame\r\n"
                            b"Content-Type: image/jpeg\r\n"
                            + f"Content-Length: {len(frame)}\r\n\r\n".encode("ascii")
                        )
                        self.wfile.write(hdr + frame + b"\r\n")
                        self.wfile.flush()
                    except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
                        break
                return

            self.send_error(HTTPStatus.NOT_FOUND, "Not Found")

        def do_POST(self) -> None:
            path = urllib.parse.urlparse(self.path).path
            try:
                body = self._read_json_body()
            except Exception as exc:
                self._send_json({"ok": False, "error": f"JSON body không hợp lệ: {exc}"}, status=400)
                return

            if path == "/api/connect":
                port = str(body.get("port") or "auto")
                st = bridge.connect(port)
                self._send_json({"ok": st["connected"], **st})
                return

            if path == "/api/disconnect":
                st = bridge.disconnect()
                self._send_json({"ok": True, **st})
                return

            if path == "/api/stream":
                enable = bool(body.get("enable", False))
                ok, ack = bridge.send_command({"cmd": "stream", "enable": enable}, expect_cmd="stream", timeout=2.5)
                self._send_json({"ok": ok, **ack})
                return

            if path == "/api/set":
                param = str(body.get("param") or "")
                value = body.get("value")
                if not param:
                    self._send_json({"ok": False, "error": "Thiếu tham số 'param'"}, status=400)
                    return
                if isinstance(value, bool):
                    value = 1 if value else 0
                ok, ack = bridge.send_command(
                    {"cmd": "set", "param": param, "value": value},
                    expect_cmd="set",
                    expect_param=param,
                    timeout=2.5,
                )
                self._send_json({"ok": ok, **ack})
                return

            if path == "/api/set_format":
                fmt = str(body.get("format") or "").strip().upper()
                if fmt == "YUV422":
                    fmt = "UYVY"
                if fmt not in ("UYVY", "RGB888", "RGB565"):
                    self._send_json({"ok": False, "error": f"Định dạng không hợp lệ: {fmt}"}, status=400)
                    return
                ok, ack = bridge.send_command(
                    {"cmd": "set_format", "format": fmt},
                    expect_cmd="set_format",
                    timeout=4.0,
                )
                self._send_json({"ok": ok, **ack})
                return

            if path == "/api/set_resolution":
                res_val = str(body.get("resolution") or "").strip().lower()
                if res_val not in ("1280x960", "1920x1080", "800x800"):
                    self._send_json({"ok": False, "error": f"Độ phân giải không hợp lệ: {res_val}"}, status=400)
                    return
                ok, ack = bridge.send_command(
                    {"cmd": "set_resolution", "resolution": res_val},
                    expect_cmd="set_resolution",
                    timeout=4.5,
                )
                self._send_json({"ok": ok, **ack})
                return

            if path == "/api/reset_defaults":
                ok, ack = bridge.send_command({"cmd": "reset_defaults"}, expect_cmd="reset_defaults", timeout=3.0)
                self._send_json({"ok": ok, **ack})
                return

            if path == "/api/reinit_cam":
                ok, ack = bridge.send_command({"cmd": "reinit_cam"}, expect_cmd="reinit_cam", timeout=6.0)
                self._send_json({"ok": ok, **ack})
                return

            if path == "/api/save_preset":
                action = body.get("action", "save")
                name = str(body.get("name") or "").strip()
                if not name:
                    self._send_json({"ok": False, "error": "Tên preset không được để trống"}, status=400)
                    return
                presets = load_presets()
                if action == "delete":
                    if name in presets:
                        del presets[name]
                        save_presets(presets)
                        bridge.add_log("info", f"Đã xóa preset '{name}'")
                    self._send_json({"ok": True, "presets": presets})
                    return

                cfg = body.get("config")
                if not isinstance(cfg, dict):
                    cfg = bridge.get_status().get("info", {}).get("config", {})
                presets[name] = {
                    "updated_at": datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
                    "config": cfg,
                }
                save_presets(presets)
                bridge.add_log("ok", f"Đã lưu preset '{name}'")
                self._send_json({"ok": True, "presets": presets})
                return

            self.send_error(HTTPStatus.NOT_FOUND, "Not Found")

    return DashboardHandler


def main() -> None:
    parser = argparse.ArgumentParser(description="OV5647 ESP32-P4 PC Web Dashboard")
    parser.add_argument("--port", default="auto", help="Serial COM port (mặc định tự tìm VID_303A&PID_1001 hoặc COM16)")
    parser.add_argument("--host", default="127.0.0.1", help="HTTP bind host (mặc định 127.0.0.1)")
    parser.add_argument("--http-port", type=int, default=8765, help="HTTP server port (mặc định 8765)")
    parser.add_argument("--no-open", action="store_true", help="Không tự mở trình duyệt")
    args = parser.parse_args()

    initial_port = resolve_default_port(args.port)
    bridge = CameraBridge(initial_port)
    bridge.start()

    server = ThreadingHTTPServer((args.host, args.http_port), make_handler(bridge))
    url = f"http://{args.host}:{args.http_port}"
    print(f"[OV5647 Dashboard] Serial target: {initial_port}")
    print(f"[OV5647 Dashboard] Web UI: {url}")

    if not args.no_open:
        threading.Timer(0.6, lambda: webbrowser.open(url)).start()

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n[OV5647 Dashboard] Đang dừng...")
    finally:
        server.shutdown()
        server.server_close()
        bridge.stop()


if __name__ == "__main__":
    main()
