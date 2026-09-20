"""Bounded UART2 90-degree angle-loop experiment."""
import argparse
import json
import time

import serial

parser = argparse.ArgumentParser()
parser.add_argument('--kp', type=int, default=3000)
parser.add_argument('--ki', type=int, default=150)
parser.add_argument('--kd', type=int, default=0)
parser.add_argument('--speed', type=int, default=150)
parser.add_argument('--timeout', type=float, default=8.0)
args = parser.parse_args()
if not 0 <= args.kp <= 10000 or not 0 <= args.ki <= 3000 or not 0 <= args.kd <= 3000:
    parser.error('Angle gains out of bounded range')
if not 100 <= args.speed <= 300 or not 4 <= args.timeout <= 12:
    parser.error('Use speed 100..300 mm/s and timeout 4..12 s')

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
    ack = False
    for _ in range(3):
        send('M 0 0 0 0')
        got_ack, _ = read_for(0.7, 'ACK,M,0')
        ack = ack or got_ack
        if ack:
            break
    if not ack:
        raise RuntimeError('STOP acknowledgement missing')
    rows = [r for p, r in samples if p == 'stop']
    if rows and any(r[i] for i in (1, 2, 3, 4, 5, 6) for r in rows[-3:]):
        raise RuntimeError('STOP output not zero')


def run_turn(action, label):
    global phase
    phase = label
    start = len(samples)
    send(f'M {action} 1 {args.speed} 0')
    ack, completed = read_for(args.timeout, 'ACK,M,0', stop_on_idle=True)
    if not ack:
        raise RuntimeError(f'{label}: action acknowledgement missing')
    if not completed:
        stop()
        raise RuntimeError(f'{label}: angle action did not settle before timeout')
    rows = [r for p, r in samples[start:] if p == label and r[13] != 0]
    if len(rows) < 3:
        raise RuntimeError(f'{label}: too few active telemetry samples')
    final = rows[-1]
    target = final[14]
    error_values = [r[16] for r in rows]
    result = {
        'phase': label,
        'target_mrad': target,
        'final_yaw_mrad': final[15],
        'final_error_mrad': final[16],
        'peak_abs_error_mrad': max(abs(v) for v in error_values),
        'min_abs_error_mrad': min(abs(v) for v in error_values),
        'overshoot_mrad': max(0, max(abs(r[15] - target) for r in rows)),
        'peak_output_mradps': max(abs(r[17]) for r in rows),
        'peak_gyro_mradps': max(abs(r[18]) for r in rows),
        'active_samples': len(rows),
        'start_tick': rows[0][0],
        'end_tick': rows[-1][0],
        'elapsed_ms': rows[-1][0] - rows[0][0],
        'fault': final[21],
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
    send(f'O {args.kp} {args.ki} {args.kd}')
    ack, _ = read_for(0.5, f'OK,O,{args.kp},{args.ki},{args.kd}')
    if not ack:
        raise RuntimeError('Angle gain acknowledgement missing')
    phase = 'calibration'
    end = time.monotonic() + 8.0
    while time.monotonic() < end:
        read_for(0.25)
        rows = [r for p, r in samples if p == 'calibration']
        if rows and (rows[-1][19] & 5) == 5:
            break
    else:
        raise RuntimeError('IMU did not become calibrated')
    left = run_turn(3, 'left90')
    right = run_turn(4, 'right90')
    stop()
    print('SUMMARY,' + json.dumps({
        'kp': args.kp, 'ki': args.ki, 'kd': args.kd,
        'left_final_error_mrad': left['final_error_mrad'],
        'right_final_error_mrad': right['final_error_mrad'],
        'left_elapsed_ms': left['elapsed_ms'],
        'right_elapsed_ms': right['elapsed_ms'],
    }), flush=True)
finally:
    try:
        stop()
    except Exception as exc:
        print(f'FINAL_STOP_ERROR,{exc}', flush=True)
    port.close()
