"""Temporary UART4 playback loop through DAPLink; leaves the MCU running."""
import queue
import threading
import time
import tkinter as tk
from tkinter import ttk

from pyocd.core.helpers import ConnectHelper
from pyocd.core.target import Target


def play_loop(stop, events):
    try:
        with ConnectHelper.session_with_chosen_probe(
            unique_id="ffa84b16", target_override="stm32h743xx",
            connect_mode="attach", options={"resume_on_disconnect": False},
        ) as session:
            target = session.target
            if target.get_state() != Target.State.RUNNING:
                raise RuntimeError("MCU没有运行，取消播放")
            if target.read32(0x40004C00) != 9:
                raise RuntimeError("UART4发送配置不符合预期")
            count = 0
            while not stop.is_set():
                for value in bytes.fromhex("AA 07 02 00 01 B4"):
                    deadline = time.monotonic() + 0.2
                    while not target.read32(0x40004C1C) & 0x80:
                        if time.monotonic() > deadline:
                            raise RuntimeError("UART4 TXE超时")
                    target.write32(0x40004C28, value)
                    target.flush()
                deadline = time.monotonic() + 0.2
                while not target.read32(0x40004C1C) & 0x40:
                    if time.monotonic() > deadline:
                        raise RuntimeError("UART4发送完成超时")
                count += 1
                events.put(f"1号语音已发送 {count} 次，每5秒循环")
                print(f"PLAY {count} track=1 TC=1", flush=True)
                stop.wait(5)
        events.put("循环已停止")
    except Exception as exc:
        events.put(f"播放已停止：{exc}")
        print(f"ERROR: {exc}", flush=True)


def main():
    root = tk.Tk()
    root.title("语音循环测试")
    root.geometry("480x150")
    events = queue.Queue()
    stop = threading.Event()
    status = tk.StringVar(value="正在连接DAPLink…")
    ttk.Label(root, textvariable=status, padding=12).pack()
    ttk.Label(root, text="此窗口只控制语音；小车停车请使用控制窗口的空格/STOP。").pack()
    ttk.Button(root, text="停止语音循环", command=stop.set).pack(pady=10)
    worker = threading.Thread(target=play_loop, args=(stop, events), daemon=True)

    def poll():
        try:
            while True:
                status.set(events.get_nowait())
        except queue.Empty:
            pass
        root.after(100, poll)

    def close():
        stop.set()
        if worker.is_alive():
            root.after(100, close)
        else:
            root.destroy()

    root.protocol("WM_DELETE_WINDOW", close)
    worker.start()
    poll()
    root.mainloop()


if __name__ == "__main__":
    main()
