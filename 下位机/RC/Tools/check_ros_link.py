"""Stationary UART2 verification: HELLO, ARM, STOP, telemetry, DISARM."""
import argparse
import collections
import queue
import struct
import time

from ros_keyboard_control import (
    RosSerial, PROTOCOL_VERSION, MSG_HELLO_REQ, MSG_HELLO_INFO,
    MSG_ARM_REQUEST, MSG_ACK, MSG_MOTION_ACTION, MSG_DISARM,
    MSG_ODOM_STATE, MSG_IMU_STATE, MSG_SYSTEM_STATUS, ACTION_STOP,
    motion_payload,
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="COM9")
    args = parser.parse_args()
    events = queue.Queue()
    counts = collections.Counter()
    latest = {}
    link = RosSerial(args.port, lambda t, p: events.put((t, p)),
                     lambda e: events.put(("error", e)))

    def wait_for(kind, predicate=lambda p: True, seconds=3):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            try:
                msg, payload = events.get(timeout=0.1)
            except queue.Empty:
                continue
            if msg == "error":
                raise RuntimeError(payload)
            counts[msg] += 1
            latest[msg] = payload
            if msg == kind and predicate(payload):
                return payload
        raise RuntimeError(f"Timeout waiting for 0x{kind:02X}")

    try:
        link.open()
        link.send(MSG_HELLO_REQ, bytes((PROTOCOL_VERSION,)))
        hello = wait_for(MSG_HELLO_INFO)
        assert len(hello) == 7 and hello[0] == PROTOCOL_VERSION
        print("HELLO", hello.hex(" "), flush=True)
        link.send(MSG_ARM_REQUEST, hello[2:6])
        assert wait_for(MSG_ACK, lambda p: p[0] == MSG_ARM_REQUEST) == bytes((MSG_ARM_REQUEST, 0))
        print("ARM ACK_OK", flush=True)
        link.send(MSG_MOTION_ACTION, motion_payload(ACTION_STOP))
        assert wait_for(MSG_ACK, lambda p: p[0] == MSG_MOTION_ACTION) == bytes((MSG_MOTION_ACTION, 0))
        print("STOP ACK_OK", flush=True)
        for _ in range(30):
            status = wait_for(MSG_SYSTEM_STATUS)
            assert status[2] == 0, f"MCU fault {status[2]}"
        odom = struct.unpack_from("<5f", latest[MSG_ODOM_STATE])
        imu = struct.unpack_from("<7fB", latest[MSG_IMU_STATE])
        assert abs(odom[3]) < 0.01, f"Nonzero stationary speed {odom[3]}"
        assert imu[-1] & 5 == 5, f"IMU not valid/calibrated: {imu[-1]}"
        errors = struct.unpack_from("<I", status, 3)[0]
        assert errors == 0, f"MCU communication errors: {errors}"
        print("TELEMETRY", dict(counts), "ODOM", odom, "IMU_FLAGS", imu[-1],
              "COMM_ERRORS", errors, flush=True)
        link.send(MSG_DISARM)
        assert wait_for(MSG_ACK, lambda p: p[0] == MSG_DISARM) == bytes((MSG_DISARM, 0))
        print("DISARM ACK_OK; stationary link check passed", flush=True)
    finally:
        if link.connected:
            try:
                link.send(MSG_MOTION_ACTION, motion_payload(ACTION_STOP))
                link.send(MSG_DISARM)
            finally:
                link.close()


if __name__ == "__main__":
    main()
