"""Bounded UART2 inner-loop experiment; raw stdout can be saved for analysis."""
import argparse
import json
import math
import statistics
import time

import serial

parser = argparse.ArgumentParser()
parser.add_argument('--speed', type=int, default=120)
parser.add_argument('--duration', type=float, default=1.0)
parser.add_argument('--p', nargs=3, type=int)
parser.add_argument('--d', nargs=3, type=int)
parser.add_argument('--angular', type=int, default=0,
                    help='mrad/s; reverse both v and w on return')
args = parser.parse_args()
if not 0 <= args.speed <= 200 or not 0 < args.duration <= 3:
    parser.error('Use speed 0..200 mm/s and duration 0..3 s')
if args.speed == 0 and args.angular == 0:
    parser.error('Specify a nonzero speed or angular velocity')
if abs(args.angular) > 1600 or abs(args.angular) * args.duration > 1200:
    parser.error('Angular excursion must stay below 1.2 rad per segment')

port = serial.Serial('COM9', 921600, timeout=0.02, write_timeout=0.3)
pending = b''
samples = []
phase = 'baseline'
last_rx = time.monotonic()
last_tick = None


def capture(duration, expected_ack=None):
    global pending, last_rx, last_tick
    end = time.monotonic() + duration
    ack = expected_ack is None
    while time.monotonic() < end:
        pending += port.read(4096)
        while b'\n' in pending:
            raw, pending = pending.split(b'\n', 1)
            line = raw.strip().decode('ascii', errors='replace')
            if not line:
                continue
            print(f'RAW,{phase},{time.monotonic():.6f},{line}', flush=True)
            if line.startswith('ERR'):
                raise RuntimeError(f'MCU rejected command or lost RX: {line}')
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
                raise RuntimeError('MCU time moved backwards; reset or stale telemetry')
            last_tick = row[0]
            last_rx = time.monotonic()
            samples.append((phase, row))
            if row[21] != 0:
                raise RuntimeError(f'MCU fault {row[21]}')
            if row[13] != 0:
                raise RuntimeError('Angle loop unexpectedly active')
            if phase in ('forward', 'backward') and (row[19] & 5) != 5:
                raise RuntimeError('IMU calibration/validity lost; yaw evidence invalid')
            if max(abs(row[3]), abs(row[4])) > 450:
                raise RuntimeError('Unexpected wheel speed > 450 mm/s')
        if phase in ('forward', 'backward') and time.monotonic() - last_rx > 0.5:
            raise RuntimeError('No fresh telemetry; send STOP')
    if not ack:
        raise RuntimeError(f'Missing acknowledgement: {expected_ack}')


def send(command):
    print(f'TX,{phase},{command}', flush=True)
    port.write(('\n' + command + '\n').encode())
    port.flush()


try:
    # Drain Bluetooth backlog before requiring fresh, increasing MCU timestamps.
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        port.read(4096)
    port.reset_input_buffer()
    send('M 0 0 0 0')
    capture(0.6, 'ACK,M,0')
    if not samples or any(r[5] or r[6] for _, r in samples[-5:]):
        raise RuntimeError('Cannot verify zero PWM before experiment')
    calibration_deadline = time.monotonic() + 8.0
    while (samples[-1][1][19] & 5) != 5:
        if time.monotonic() >= calibration_deadline:
            raise RuntimeError('IMU not calibrated while stationary')
        capture(0.25)
    for name, values in [('P', args.p), ('D', args.d)]:
        if values is not None:
            send(name + ' ' + ' '.join(map(str, values)))
            capture(0.3, 'OK,' + name + ',' + ','.join(map(str, values)))
    for direction, speed in [('forward', args.speed), ('backward', -args.speed)]:
        phase = direction
        angular = args.angular if direction == 'forward' else -args.angular
        send(f'C {speed} {angular}')
        capture(args.duration, 'ACK,C,0')
        phase = direction + '_stop'
        send('M 0 0 0 0')
        capture(1.0, 'ACK,M,0')
        if any(any(r[i] for i in (1, 2, 3, 4, 5, 6)) for _, r in samples[-3:]):
            raise RuntimeError('Stop not verified; do not start next segment')
finally:
    phase = 'final_stop'
    try:
        send('M 0 0 0 0')
        capture(0.5, 'ACK,M,0')
    finally:
        port.close()

for direction in ('forward', 'backward'):
    rows = [row for p, row in samples if p == direction and row[1] != 0]
    if not rows:
        continue
    t0 = rows[0][0]
    steady = [r for r in rows if r[0] - t0 >= 500] or rows[-5:]
    target = abs(rows[-1][7])
    t90 = next((r[0] - t0 for r in rows if target and abs(r[8]) >= target * 0.9), None)
    diff_target = abs(rows[-1][10])
    diff_t90 = next((r[0] - t0 for r in rows
                     if diff_target and abs(r[11]) >= diff_target * 0.9), None)
    result = {
        'phase': direction, 'samples': len(rows), 'target_mmps': rows[-1][1],
        'left_mean': statistics.mean(r[3] for r in steady),
        'right_mean': statistics.mean(r[4] for r in steady),
        'average_mean': statistics.mean(r[8] for r in steady),
        'average_min': min(r[8] for r in steady),
        'average_max': max(r[8] for r in steady),
        't90_ms': t90,
        'peak_average': max(abs(r[8]) for r in rows),
        'speed_rmse': math.sqrt(statistics.mean((r[7] - r[8]) ** 2 for r in steady)),
        'diff_mean': statistics.mean(r[11] for r in steady),
        'diff_target': statistics.mean(r[10] for r in steady),
        'diff_t90_ms': diff_t90,
        'diff_peak': max(abs(r[11]) for r in rows),
        'diff_rmse': math.sqrt(statistics.mean((r[10] - r[11]) ** 2 for r in steady)),
        'saturation_samples': sum(abs(r[5]) >= 1000 or abs(r[6]) >= 1000 for r in rows),
        'pwm_left_mean': statistics.mean(r[5] for r in steady),
        'pwm_right_mean': statistics.mean(r[6] for r in steady),
        'yaw_change_deg': (rows[-1][15] - rows[0][15]) * 0.0572957795,
        'tick_first': t0, 'tick_last': rows[-1][0],
    }
    print('RESULT,' + json.dumps(result), flush=True)
if not samples or any(any(r[i] for i in (1, 2, 3, 4, 5, 6)) for _, r in samples[-3:]):
    raise RuntimeError('Final stop not verified')
print('STOP_VERIFIED,' + str(samples[-1][1][5:7]))
