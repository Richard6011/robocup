"""Bounded forward/backward distance actions with the angle loop enabled."""
import argparse
import json
import time

import serial

parser = argparse.ArgumentParser()
parser.add_argument('--speed', type=int, default=150)
parser.add_argument('--distance', type=int, default=300)
parser.add_argument('--timeout', type=float, default=8.0)
parser.add_argument('--kd', type=int, default=50)
args = parser.parse_args()
if not 100 <= args.speed <= 250 or not 100 <= args.distance <= 500:
    parser.error('Use speed 100..250 mm/s and distance 100..500 mm')

port = serial.Serial('COM9', 921600, timeout=0.02, write_timeout=0.3)
pending = b''
last_tick = None
samples = []
phase = 'setup'


def send(command):
    print(f'TX,{phase},{command}', flush=True)
    port.write(('\n' + command + '\n').encode())
    port.flush()


def read_for(duration, expected_ack=None, stop_on_idle=False):
    global pending, last_tick
    end = time.monotonic() + duration
    ack = expected_ack is None
    saw_active = False
    while time.monotonic() < end:
        pending += port.read(4096)
        while b'\n' in pending:
            raw, pending = pending.split(b'\n', 1)
            line = raw.strip().decode('ascii', errors='replace')
            if not line:
                continue
            print(f'RAW,{phase},{time.monotonic():.6f},{line}', flush=True)
            if line.startswith('ERR'):
                raise RuntimeError(line)
            if expected_ack and line == expected_ack:
                ack = True
            if not line.startswith('PID2,'):
                continue
            try:
                row = [int(v) for v in line.split(',')[1:]]
            except ValueError:
                continue
            if len(row) != 22:
                continue
            if last_tick is not None and row[0] <= last_tick:
                raise RuntimeError('MCU time moved backwards')
            last_tick = row[0]
            samples.append((phase, row))
            if row[21] != 0:
                raise RuntimeError(f'MCU fault {row[21]}')
            if (row[19] & 5) != 5:
                continue
            if row[13] != 0:
                saw_active = True
            elif stop_on_idle and saw_active:
                return ack, True
        time.sleep(0.001)
    return ack, False


def stop():
    global phase
    phase = 'stop'
    for _ in range(3):
        send('M 0 0 0 0')
        ack, _ = read_for(0.7, 'ACK,M,0')
        if ack:
            rows = [r for p, r in samples if p == 'stop']
            if not rows or not any(r[i] for i in (1, 2, 3, 4, 5, 6) for r in rows[-3:]):
                return
    raise RuntimeError('STOP acknowledgement or zero output missing')


def run_action(action, label):
    global phase
    phase = label
    start = len(samples)
    send(f'M {action} 0 {args.speed} {args.distance}')
    ack, completed = read_for(args.timeout, 'ACK,M,0', stop_on_idle=True)
    if not ack:
        raise RuntimeError(f'{label}: acknowledgement missing')
    if not completed:
        stop()
        raise RuntimeError(f'{label}: distance action did not complete')
    rows = [r for p, r in samples[start:] if p == label and r[13] != 0]
    if len(rows) < 3:
        raise RuntimeError(f'{label}: too few active samples')
    result = {
        'phase': label,
        'samples': len(rows),
        'start_tick': rows[0][0],
        'end_tick': rows[-1][0],
        'elapsed_ms': rows[-1][0] - rows[0][0],
        'left_target_mean': sum(r[1] for r in rows) / len(rows),
        'right_target_mean': sum(r[2] for r in rows) / len(rows),
        'left_measured_mean': sum(r[3] for r in rows) / len(rows),
        'right_measured_mean': sum(r[4] for r in rows) / len(rows),
        'max_abs_heading_error_mrad': max(abs(r[16]) for r in rows),
        'final_heading_error_mrad': rows[-1][16],
        'yaw_change_mrad': rows[-1][15] - rows[0][15],
        'peak_angle_output_mradps': max(abs(r[17]) for r in rows),
        'fault': rows[-1][21],
    }
    print('RESULT,' + json.dumps(result), flush=True)
    stop()
    return result


try:
    drain_deadline = time.monotonic() + 1.0
    while time.monotonic() < drain_deadline:
        port.read(4096)
    port.reset_input_buffer()
    stop()
    phase = 'setup'
    send(f'O 3000 150 {args.kd}')
    ack, _ = read_for(0.5, f'OK,O,3000,150,{args.kd}')
    if not ack:
        raise RuntimeError('Angle gain acknowledgement missing')
    phase = 'calibration'
    deadline = time.monotonic() + 8.0
    while time.monotonic() < deadline:
        read_for(0.25)
        rows = [r for p, r in samples if p == 'calibration']
        if rows and (rows[-1][19] & 5) == 5:
            break
    else:
        raise RuntimeError('IMU did not become calibrated')
    forward = run_action(1, 'forward')
    backward = run_action(2, 'backward')
    stop()
    print('SUMMARY,' + json.dumps({
        'forward_yaw_change_mrad': forward['yaw_change_mrad'],
        'backward_yaw_change_mrad': backward['yaw_change_mrad'],
        'forward_error_mrad': forward['max_abs_heading_error_mrad'],
        'backward_error_mrad': backward['max_abs_heading_error_mrad'],
    }), flush=True)
finally:
    try:
        stop()
    except Exception as exc:
        print(f'FINAL_STOP_ERROR,{exc}', flush=True)
    port.close()
