"""Small Windows keyboard controller for the car's ROS binary UART protocol.

Keys:
  W/S: latch forward/backward until STOP or another action
  A/D: latch continuous left/right until STOP or another action
  J/L: one-shot left/right 90 degrees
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

if __package__:
    from .ros_protocol import *
else:
    from ros_protocol import *

ROTATION_SPEED_MMPS = 75  # A/D: half the previous nominal 150 mm/s wheel speed.

class KeyboardController:
    def __init__(self, root: tk.Tk, port_name: str):
        self.root = root
        self.port_var = tk.StringVar(value=port_name or "COM9")
        self.status_var = tk.StringVar(value="未连接")
        self.detail_var = tk.StringVar(value="W/S前进后退，A/D持续转向，J/L转90°")
        self.result_var = tk.StringVar(value="动作结果：--（ACK仅表示命令已接受）")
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
        self.root.title("小车 ROS 键盘控制 — 香橙派模拟")
        self.root.geometry("720x360")
        self.root.minsize(720, 360)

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
        ttk.Label(status, textvariable=self.result_var).pack(anchor=tk.W)

        keys = ttk.LabelFrame(self.root, text="控制键", padding=10)
        keys.pack(fill=tk.BOTH, expand=True, padx=10, pady=(0, 10))
        ttk.Label(
            keys,
            text="W/S 前进后退    A/D 半速持续左右转（按一下生效，松键不停）\n"
                 "J/L 单次左/右转90°，等待动作结果；切换W/S可中断转向\n"
                 "空格：停车    R：重连并使能    Esc/Q：停车并退出\n"
                 "电脑测试保护：切出窗口主动STOP；断线/强杀进程不能保证停车",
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
            if state != 2 or fault:
                self.ready = False
        elif message_type == MSG_MOTION_RESULT and len(payload) == 11:
            result = decode_motion_result(payload)
            name = {0: "完成", 1: "被打断", 2: "IMU不可用"}.get(result["result"], "未知")
            self.result_var.set(
                f"动作结果：action={result['action']}，{name}；"
                f"实际yaw={result['final_yaw_rad']:.3f}，目标={result['target_yaw_rad']:.3f} rad"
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
                motion_payload(
                    action,
                    1 if action in (ACTION_TURN_LEFT, ACTION_TURN_RIGHT) else 0,
                    ROTATION_SPEED_MMPS if action in (ACTION_ROTATE_LEFT, ACTION_ROTATE_RIGHT) else 0,
                )
            )
            self.status_var.set({
                ACTION_FORWARD: "已发持续前进（150 mm/s，松键不停）",
                ACTION_BACKWARD: "已发持续后退（150 mm/s，松键不停）",
                ACTION_TURN_LEFT: "左转90°",
                ACTION_TURN_RIGHT: "右转90°",
                ACTION_ROTATE_LEFT: "已发半速持续左转（75 mm/s，空格STOP）",
                ACTION_ROTATE_RIGHT: "已发半速持续右转（75 mm/s，空格STOP）",
                ACTION_STOP: "停车",
            }[action])
        except Exception as exc:
            self.status_var.set(f"发送失败：{exc}")

    def stop(self) -> None:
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
            self._send_motion(ACTION_ROTATE_LEFT)
        elif key == "d":
            self._send_motion(ACTION_ROTATE_RIGHT)
        elif key == "j":
            self._send_motion(ACTION_TURN_LEFT)
        elif key == "l":
            self._send_motion(ACTION_TURN_RIGHT)
        elif key == "space":
            self.stop()
        elif key == "r":
            self.connect()
        elif key in ("q", "escape"):
            self.disarm()
            self.close()

    def _key_up(self, event) -> None:
        # Same state-setting semantics as Orange Pi: release never sends STOP.
        key = event.keysym.lower()
        self.pressed.discard(key)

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
