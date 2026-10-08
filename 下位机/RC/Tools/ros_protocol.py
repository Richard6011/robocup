"""Headless UART2 ROS transport for Orange Pi and the desktop test tool."""
from __future__ import annotations

import struct
import threading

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
MSG_SPEAK_AUDIO = 0x14
MSG_ACK = 0x80
MSG_HELLO_INFO = 0x81
MSG_ODOM_STATE = 0x90
MSG_IMU_STATE = 0x91
MSG_SYSTEM_STATUS = 0x93
MSG_MOTION_RESULT = 0x94

ACTION_STOP = 0
ACTION_FORWARD = 1
ACTION_BACKWARD = 2
ACTION_TURN_LEFT = 3
ACTION_TURN_RIGHT = 4
ACTION_ROTATE_LEFT = 5
ACTION_ROTATE_RIGHT = 6
CONTINUOUS_REFRESH_SECONDS = 0.05  # Optional; never required to keep moving.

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


def speech_payload(audio_id: int) -> bytes:
    """Build the one-byte SPEAK_AUDIO payload for a pre-recorded clip."""
    if not 1 <= audio_id <= 32:
        raise ValueError("audio_id must be between 1 and 32")
    return bytes((audio_id,))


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



def decode_motion_result(payload: bytes) -> dict:
    """0x94 terminal event. ACK_OK means accepted, not finished."""
    if len(payload) != 11:
        raise ValueError("MOTION_RESULT must contain 11 bytes")
    action, quarters, result, final_yaw, target_yaw = struct.unpack("<BBBff", payload)
    return dict(action=action, quarter_turns=quarters, result=result,
                final_yaw_rad=final_yaw, target_yaw_rad=target_yaw)
