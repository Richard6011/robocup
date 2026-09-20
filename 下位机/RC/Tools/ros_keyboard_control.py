"""Small Windows keyboard controller for the car's ROS binary UART protocol.

Keys:
  W: forward until released
  S: backward until released
  A: left 90 degrees
  D: right 90 degrees
  Space: stop
  R: reconnect and ARM
  Esc/Q: stop, DISARM, and quit

The program reuses COM9 -> Link -> USART2 (PD5/PD6) with the same
55 AA / TYPE / LENGTH / CRC8 protocol used by the ROS upper computer.
Requires firmware with the ROS transport moved to UART2, not the ASCII tuner.
"""

from __future__ import annotations

import argparse
import queue
import struct
import threading
import time
import tkinter as tk
from tkinter import ttk

try:
    import serial
    from serial.tools import list_ports
    from serial import SerialException
except ImportError as exc:  # pragma: no cover - shown in the GUI
    serial = None
    list_ports = None
    SerialException = Exception
    _SERIAL_IMPORT_ERROR = exc


SYNC = b"\x55\xAA"
PROTOCOL_VERSION = 1
BAUDRATE = 921600
MAX_PAYLOAD = 128

MSG_HELLO_REQ = 0x01
MSG_ARM_REQUEST = 0x10
MSG_DISARM = 0x11
MSG_MOTION_ACTION = 0x13
MSG_ACK = 0x80
MSG_HELLO_INFO = 0x81
MSG_ODOM_STATE = 0x90
MSG_IMU_STATE = 0x91
MSG_SYSTEM_STATUS = 0x93

ACTION_STOP = 0
ACTION_FORWARD = 1
ACTION_BACKWARD = 2
ACTION_TURN_LEFT = 3
ACTION_TURN_RIGHT = 4

ACK_NAMES = {
    0: "ACK_OK",
    1: "ACK_DENIED_STATE",
    2: "ACK_DENIED_CONFIG",
    3: "ACK_BAD_PAYLOAD",
    4: "ACK_UNSUPPORTED",
    5: "ACK_BUSY",
    6: "ACK_VERSION_MISMATCH",
}


def crc8(data: bytes) -> int:
    value = 0
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = ((value << 1) ^ 0x07) & 0xFF if value & 0x80 else (value << 1) & 0xFF
    return value


def encode_frame(message_type: int, payload: bytes = b"") -> bytes:
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload is too large")
    body = bytes((message_type, len(payload))) + payload
    return SYNC + body + bytes((crc8(body),))


def motion_payload(action: int, quarters: int = 0, speed_mmps: int = 0,
                   distance_mm: int = 0) -> bytes:
    return struct.pack("<BBHI", action, quarters, speed_mmps, distance_mm)


class RosSerial:
    """Threaded serial transport with a small binary frame decoder."""

    def __init__(self, port: str, on_frame, on_error):
        self.port_name = port
        self.on_frame = on_frame
        self.on_error = on_error
        self.serial_port = None
        self.thread = None
        self.running = False
        self.tx_lock = threading.Lock()
        self.rx_buffer = bytearray()

    @property
    def connected(self) -> bool:
        return self.serial_port is not None and self.serial_port.is_open

    def open(self) -> None:
        if serial is None:
            raise RuntimeError(f"pyserial is required: {_SERIAL_IMPORT_ERROR}")
        self.serial_port = serial.Serial(
            self.port_name, BAUDRATE, timeout=0.05, write_timeout=0.5
        )
        self.running = True
        self.thread = threading.Thread(target=self._reader, daemon=True)
        self.thread.start()

    def close(self) -> None:
        self.running = False
        port = self.serial_port
        self.serial_port = None
        if port is not None:
            try:
                port.close()
            except Exception:
                pass

    def send(self, message_type: int, payload: bytes = b"") -> None:
        if not self.connected:
            raise RuntimeError("serial port is not connected")
        frame = encode_frame(message_type, payload)
        with self.tx_lock:
            self.serial_port.write(frame)
            self.serial_port.flush()

    def _reader(self) -> None:
        try:
            while self.running and self.connected:
                data = self.serial_port.read(256)
                if data:
                    self.rx_buffer.extend(data)
                    self._decode_frames()
        except Exception as exc:
            if self.running:
                self.on_error(str(exc))

    def _decode_frames(self) -> None:
        while True:
            if len(self.rx_buffer) < 5:
                return
            if self.rx_buffer[:2] != SYNC:
                del self.rx_buffer[0]
                continue
            payload_length = self.rx_buffer[3]
            if payload_length > MAX_PAYLOAD:
                del self.rx_buffer[0]
                continue
            frame_length = payload_length + 5
            if len(self.rx_buffer) < frame_length:
                return
            frame = bytes(self.rx_buffer[:frame_length])
            del self.rx_buffer[:frame_length]
            if crc8(frame[2:-1]) != frame[-1]:
                self.on_error("收到 CRC 错误帧")
                continue
            self.on_frame(frame[2], frame[4:-1])


class KeyboardController:
    def __init__(self, root: tk.Tk, port_name: str):
        self.root = root
        self.port_var = tk.StringVar(value=port_name or "COM9")
        self.status_var = tk.StringVar(value="未连接")
        self.detail_var = tk.StringVar(value="W/S前进后退，A/D转90°，空格停车")
        self.odom_var = tk.StringVar(value="里程计：--")
        self.imu_var = tk.StringVar(value="IMU：--")
        self.events = queue.Queue()
        self.transport = None
        self.boot_id = None
        self.pressed = set()
        self.closing = False
        self.ready = False
        self.connecting = False
        self._build_ui()
        self.root.after(50, self._poll_events)
        self.root.protocol("WM_DELETE_WINDOW", self.close)

    def _build_ui(self) -> None:
        self.root.title("小车 ROS 键盘控制")
        self.root.geometry("620x320")
        self.root.minsize(620, 320)

        top = ttk.Frame(self.root, padding=10)
        top.pack(fill=tk.X)
        ttk.Label(top, text="Link串口 / UART2").pack(side=tk.LEFT)
        self.port_box = ttk.Combobox(top, textvariable=self.port_var, width=16)
        self.port_box.pack(side=tk.LEFT, padx=6)
        ttk.Button(top, text="刷新", command=self.refresh_ports).pack(side=tk.LEFT)
        ttk.Button(top, text="连接/重连", command=self.connect).pack(side=tk.LEFT)
        ttk.Button(top, text="STOP", command=self.stop).pack(side=tk.LEFT, padx=6)
        ttk.Button(top, text="DISARM", command=self.disarm).pack(side=tk.LEFT)

        status = ttk.LabelFrame(self.root, text="状态", padding=10)
        status.pack(fill=tk.X, padx=10, pady=(0, 8))
        ttk.Label(status, textvariable=self.status_var).pack(anchor=tk.W)
        ttk.Label(status, textvariable=self.detail_var).pack(anchor=tk.W)
        ttk.Label(status, textvariable=self.odom_var).pack(anchor=tk.W)
        ttk.Label(status, textvariable=self.imu_var).pack(anchor=tk.W)

        keys = ttk.LabelFrame(self.root, text="控制键", padding=10)
        keys.pack(fill=tk.BOTH, expand=True, padx=10, pady=(0, 10))
        ttk.Label(
            keys,
            text="W 前进（按住）    S 后退（按住）    A 左转90°    D 右转90°\n"
                 "空格：停车    R：重连并使能    Esc/Q：停车、解除使能并退出",
            justify=tk.LEFT,
        ).pack(anchor=tk.W)
        self.root.bind("<KeyPress>", self._key_down)
        self.root.bind("<KeyRelease>", self._key_up)
        self.root.bind("<FocusOut>", self._focus_out)
        self.root.focus_force()
        self.refresh_ports()

    def refresh_ports(self) -> None:
        if list_ports is None:
            self.port_box["values"] = (self.port_var.get(),)
            return
        devices = [info.device for info in list_ports.comports()]
        self.port_box["values"] = tuple(sorted(devices, key=lambda name: (name != "COM9", name)))

    def connect(self) -> None:
        if self.connecting or self.closing:
            return
        if self.transport is not None:
            self.disarm()
            self.transport.close()
        self.transport = None
        self.ready = False
        self.boot_id = None
        self.pressed.clear()
        self.connecting = True
        port_name = self.port_var.get().strip()
        self.status_var.set(f"正在连接 {self.port_var.get()}...")
        self.root.focus_set()
        threading.Thread(target=self._connect_worker, args=(port_name,), daemon=True).start()

    def _connect_worker(self, port_name: str) -> None:
        transport = None
        try:
            transport = RosSerial(port_name, self._frame_received,
                                  self._transport_error)
            transport.open()
            if self.closing:
                transport.close()
                return
            self.transport = transport
            transport.send(MSG_HELLO_REQ, bytes((PROTOCOL_VERSION,)))
            self.events.put(("status", "已发送 HELLO，等待设备"))
        except Exception as exc:
            self.events.put(("status", f"连接失败：{exc}"))
            if transport is not None:
                transport.close()
            self.transport = None
        finally:
            self.connecting = False

    def _frame_received(self, message_type: int, payload: bytes) -> None:
        self.events.put(("frame", message_type, payload))

    def _transport_error(self, message: str) -> None:
        self.events.put(("status", f"通信错误：{message}"))

    def _poll_events(self) -> None:
        try:
            while True:
                event = self.events.get_nowait()
                self._handle_event(event)
        except queue.Empty:
            pass
        if not self.closing:
            self.root.after(50, self._poll_events)

    def _handle_event(self, event) -> None:
        if event[0] == "status":
            self.status_var.set(event[1])
            return
        _, message_type, payload = event
        if message_type == MSG_HELLO_INFO and len(payload) == 7:
            protocol_id, capabilities = payload[:2]
            if protocol_id != PROTOCOL_VERSION:
                self.ready = False
                self.status_var.set("协议版本不匹配，禁止运动")
                return
            self.boot_id = struct.unpack_from("<I", payload, 2)[0]
            state = payload[6]
            self.status_var.set(
                f"HELLO成功：协议{protocol_id}，能力0x{capabilities:02X}，状态{state}"
            )
            try:
                self.transport.send(MSG_ARM_REQUEST, struct.pack("<I", self.boot_id))
            except Exception as exc:
                self.ready = False
                self.status_var.set(f"ARM发送失败：{exc}")
        elif message_type == MSG_ACK and len(payload) == 2:
            request_type, result = payload
            if request_type == MSG_ARM_REQUEST:
                self.ready = result == 0
            elif request_type == MSG_DISARM:
                self.ready = False
            name = ACK_NAMES.get(result, f"ACK_{result}")
            self.status_var.set(f"ACK 0x{request_type:02X}: {name}")
        elif message_type == MSG_ODOM_STATE and len(payload) == 21:
            x, y, yaw, linear, angular = struct.unpack_from("<5f", payload)
            self.odom_var.set(
                f"里程计：x={x:.3f}m y={y:.3f}m yaw={yaw:.3f}rad "
                f"v={linear:.3f}m/s w={angular:.3f}rad/s"
            )
        elif message_type == MSG_IMU_STATE and len(payload) == 29:
            gx, gy, gz, yaw = struct.unpack_from("<fff f", payload, 12)
            flags = payload[28]
            self.imu_var.set(
                f"IMU：gyro=({gx:.2f},{gy:.2f},{gz:.2f})rad/s "
                f"yaw={yaw:.3f}rad flags=0x{flags:02X}"
            )
        elif message_type == MSG_SYSTEM_STATUS and len(payload) == 7:
            state, saturated, fault = payload[:3]
            errors = struct.unpack_from("<I", payload, 3)[0]
            self.detail_var.set(
                f"系统：state={state} saturated={saturated} fault={fault} errors={errors}"
            )

    def _send_motion(self, action: int) -> None:
        if self.transport is None or not self.transport.connected:
            self.status_var.set("未连接，按 R 或点击连接")
            return
        if action != ACTION_STOP and not self.ready:
            self.status_var.set("尚未收到 ARM 成功应答，禁止运动")
            return
        try:
            self.transport.send(
                MSG_MOTION_ACTION,
                motion_payload(action, 1 if action in (ACTION_TURN_LEFT, ACTION_TURN_RIGHT) else 0)
            )
            self.status_var.set({
                ACTION_FORWARD: "前进中（150 mm/s）",
                ACTION_BACKWARD: "后退中（150 mm/s）",
                ACTION_TURN_LEFT: "左转90°",
                ACTION_TURN_RIGHT: "右转90°",
                ACTION_STOP: "停车",
            }[action])
        except Exception as exc:
            self.status_var.set(f"发送失败：{exc}")

    def stop(self) -> None:
        self.pressed.discard("w")
        self.pressed.discard("s")
        self._send_motion(ACTION_STOP)

    def disarm(self) -> None:
        self.ready = False
        self.stop()
        if self.transport is not None and self.transport.connected:
            try:
                self.transport.send(MSG_DISARM)
                self.status_var.set("已发送 DISARM")
            except Exception as exc:
                self.status_var.set(f"DISARM失败：{exc}")

    def _key_down(self, event) -> None:
        key = event.keysym.lower()
        if event.widget == self.port_box and key not in ("escape", "space"):
            return
        if key in self.pressed:
            return
        self.pressed.add(key)
        if key == "w":
            self._send_motion(ACTION_FORWARD)
        elif key == "s":
            self._send_motion(ACTION_BACKWARD)
        elif key == "a":
            self._send_motion(ACTION_TURN_LEFT)
        elif key == "d":
            self._send_motion(ACTION_TURN_RIGHT)
        elif key == "space":
            self.stop()
        elif key == "r":
            self.connect()
        elif key in ("q", "escape"):
            self.disarm()
            self.close()

    def _key_up(self, event) -> None:
        key = event.keysym.lower()
        self.pressed.discard(key)
        if key in ("w", "s"):
            self.stop()

    def _focus_out(self, event) -> None:
        # Give focus time to move between our widgets before checking the window.
        self.root.after(30, self._check_focus)

    def _check_focus(self) -> None:
        if not self.closing and self.root.focus_displayof() is None:
            self.pressed.clear()
            if self.transport is not None and self.transport.connected:
                self.stop()

    def close(self) -> None:
        if self.closing:
            return
        self.closing = True
        try:
            self.disarm()
        finally:
            if self.transport is not None:
                self.transport.close()
            self.root.destroy()


def main() -> None:
    parser = argparse.ArgumentParser(description="复用Link串口，经UART2发送ROS协议的小车键盘控制")
    parser.add_argument(
        "--port", default="COM9", help="现有Link串口，默认COM9；小车侧为UART2 PD5/PD6"
    )
    parser.add_argument("--self-test", action="store_true", help="只检查协议封包")
    args = parser.parse_args()
    if args.self_test:
        expected = bytes.fromhex("55 AA 01 01 01 79")
        actual = encode_frame(MSG_HELLO_REQ, bytes((PROTOCOL_VERSION,)))
        if actual != expected:
            raise SystemExit(f"HELLO帧校验失败: {actual.hex(' ')}")
        print("protocol self-test passed")
        return
    root = tk.Tk()
    KeyboardController(root, args.port)
    root.mainloop()


if __name__ == "__main__":
    main()
