"""Offline protocol/keyboard tests; no serial port is opened."""
import struct
import sys
import tkinter as tk
import unittest
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from Tools import ros_protocol as p
from Tools.ros_keyboard_control import KeyboardController


class ProtocolTests(unittest.TestCase):
    def test_speech_payload(self):
        for audio_id in range(1, 33):
            with self.subTest(audio_id=audio_id):
                self.assertEqual(p.speech_payload(audio_id), bytes((audio_id,)))
        for audio_id in (-1, 0, 33, 255):
            with self.subTest(audio_id=audio_id):
                with self.assertRaises(ValueError):
                    p.speech_payload(audio_id)

    def test_vectors_and_stream(self):
        self.assertEqual(p.encode_frame(p.MSG_HELLO_REQ, b"\x01"),
                         bytes.fromhex("55 aa 01 01 01 79"))
        got, errors = [], []
        decoder = p.RosSerial("unused", lambda t, b: got.append((t, b)), errors.append)
        frames = [p.encode_frame(p.MSG_MOTION_ACTION, p.motion_payload(a))
                  for a in range(7)]
        stream = b"noise" + b"".join(frames)
        for byte in stream:
            decoder.rx_buffer.append(byte)
            decoder._decode_frames()
        self.assertEqual(len(got), 7)
        self.assertEqual(errors, [])
        for action, (_, payload) in enumerate(got):
            self.assertEqual(struct.unpack("<BBHI", payload), (action, 0, 0, 0))

    def test_result(self):
        payload = struct.pack("<BBBff", 3, 1, 0, 1.56, 1.57)
        result = p.decode_motion_result(payload)
        self.assertEqual(result["result"], 0)
        self.assertAlmostEqual(result["final_yaw_rad"], 1.56, places=5)
        with self.assertRaises(ValueError):
            p.decode_motion_result(payload[:-1])

    def test_crc_rejection(self):
        got, errors = [], []
        decoder = p.RosSerial("unused", lambda *x: got.append(x), errors.append)
        frame = bytearray(p.encode_frame(p.MSG_MOTION_ACTION, p.motion_payload(5)))
        frame[-1] ^= 1
        decoder.rx_buffer.extend(frame)
        decoder._decode_frames()
        self.assertEqual(got, [])
        self.assertEqual(len(errors), 1)


class KeyboardTests(unittest.TestCase):
    def setUp(self):
        self.root = tk.Tk()
        self.root.withdraw()
        self.app = KeyboardController(self.root, "COM9")
        self.sent = []
        self.app.transport = SimpleNamespace(
            connected=True, send=lambda t, b=b"": self.sent.append((t, b)))
        self.app.ready = True

    def tearDown(self):
        self.app.closing = True
        for job in self.root.tk.call("after", "info"):
            self.root.after_cancel(job)
        self.root.destroy()

    def key(self, key, down=True):
        event = SimpleNamespace(keysym=key, widget=self.root)
        (self.app._key_down if down else self.app._key_up)(event)

    def test_switch_d_to_w_release_d_does_not_stop_w(self):
        self.key("d")
        self.key("w")
        self.key("d", False)
        self.assertEqual([b[0] for _, b in self.sent], [6, 1])
        self.key("w", False)
        self.assertEqual([b[0] for _, b in self.sent], [6, 1])
        self.key("space")
        self.assertEqual(self.sent[-1][1][0], 0)

    def test_latched_wasd_release_and_repeat(self):
        for key, action in (("w", 1), ("s", 2), ("a", 5), ("d", 6)):
            self.key(key)
            self.key(key)  # Holding a key must not depend on OS repeat rate.
            self.key(key, False)
            self.assertEqual(self.sent[-1][1][0], action)
        self.assertEqual([b[0] for _, b in self.sent], [1, 2, 5, 6])
        self.key("d")  # A new press can refresh the exact same command.
        self.key("d", False)
        self.assertEqual([b[0] for _, b in self.sent], [1, 2, 5, 6, 6])

    def test_focus_loss_still_sends_stop(self):
        self.key("w")
        self.key("w", False)
        self.root.focus_displayof = lambda: None
        self.app._check_focus()
        self.assertEqual([b[0] for _, b in self.sent], [1, 0])

    def test_turn_once_release_and_terminal_event(self):
        self.key("j")
        self.key("j")  # OS auto-repeat must not restart a finite turn.
        self.key("j", False)
        self.assertEqual(len(self.sent), 1)
        self.assertEqual(struct.unpack("<BBHI", self.sent[0][1]), (3, 1, 0, 0))
        self.app._handle_event(("frame", p.MSG_MOTION_RESULT,
                                struct.pack("<BBBff", 3, 1, 0, 1.57, 1.57)))
        self.assertIn("完成", self.app.result_var.get())

    def test_only_continuous_rotation_speed_is_halved(self):
        for key, action, quarters, speed in (
            ("a", 5, 0, 75), ("d", 6, 0, 75),
            ("w", 1, 0, 0), ("s", 2, 0, 0),
            ("j", 3, 1, 0), ("l", 4, 1, 0),
        ):
            self.key(key)
            self.key(key, False)
            self.assertEqual(struct.unpack("<BBHI", self.sent[-1][1]),
                             (action, quarters, speed, 0))

    def test_disarmed_and_stop_autorepeat(self):
        self.app.ready = False
        self.key("a")
        self.assertEqual(self.sent, [])
        self.app.ready = True
        self.key("a", False)
        self.key("a")
        self.key("space")
        count = len(self.sent)
        self.key("a")  # still held: must not resume after STOP
        self.assertEqual(len(self.sent), count)
        self.assertEqual(self.sent[-1][1][0], 0)


if __name__ == "__main__":
    unittest.main()
