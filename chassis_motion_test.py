"""One supervised forward test at 0.01 m/s, up to 0.20 m nominal travel.

Run without --move to inspect the plan without opening a port.
"""
import argparse
import json
import math
from pathlib import Path
import sys
import time

import serial

from chassis_diagnostic import (TelemetryParser, encode_command, inventory,
                                select_port, windows_execution_context)


SPEED = 0.01
DEFAULT_DISTANCE = 0.005
MAX_DISTANCE = 0.20
PERIOD = 0.05
STOP_FRAMES = 20
EXPECTED_SERIAL = '5A37020565'


def motion_plan(distance_m):
    if not math.isfinite(distance_m) or not 0 < distance_m <= MAX_DISTANCE:
        raise ValueError('Nominal distance must be greater than 0 and at most 0.20 m.')
    duration = distance_m / SPEED
    max_frames = math.ceil(duration / PERIOD - 1e-9)
    return duration, max_frames


def run_motion_test(port, stop_only=False, distance_m=DEFAULT_DISTANCE):
    duration, max_frames = motion_plan(distance_m)
    result = {
        'port': port, 'baud': 115200, 'requested_vx_m_s': 0 if stop_only else SPEED,
        'requested_motion_seconds': 0 if stop_only else duration,
        'nominal_displacement_mm': 0 if stop_only else distance_m * 1000,
        'max_motion_frames': 0 if stop_only else max_frames,
        'port_opened': False, 'motion_frames_written': 0, 'stop_frames_written': 0,
        'tx_bytes': 0, 'rx_bytes': 0, 'rx_zero_bytes': 0, 'valid_frames': 0,
        'last_frames': [], 'motion_verified': False, 'stop_verified': False,
        'stop_errors': [], 'status': 'not_started',
        'forward_frame': encode_command(SPEED).hex(' '),
        'stop_frame': encode_command().hex(' '),
    }
    link = serial.Serial(port=None, baudrate=115200, timeout=0, write_timeout=0.1)
    link.dtr = False
    link.rts = False
    link.port = port
    parser = TelemetryParser()
    forward = encode_command(SPEED)
    stop = encode_command()

    def receive():
        waiting = link.in_waiting
        if waiting:
            chunk = link.read(min(waiting, 4096))
            result['rx_bytes'] += len(chunk)
            result['rx_zero_bytes'] += chunk.count(0)
            frames = parser.feed(chunk)
            result['valid_frames'] += len(frames)
            result['last_frames'] = (result['last_frames'] + frames)[-3:]

    def write(frame, counter):
        written = link.write(frame)
        result['tx_bytes'] += written
        if written != len(frame):
            raise IOError('Incomplete command write; motion aborted.')
        result[counter] += 1

    try:
        link.open()
        result['port_opened'] = True
        if not stop_only:
            # Establish receive activity and request zero before sending motion.
            for _ in range(5):
                write(stop, 'stop_frames_written')
                receive()
                time.sleep(PERIOD)
            if not result['rx_bytes']:
                raise IOError('No receive activity on the known chassis link; motion skipped.')
            started = time.monotonic()
            deadline = started + duration
            # Both time and frame count bound the nonzero command phase.
            while time.monotonic() < deadline and result['motion_frames_written'] < max_frames:
                write(forward, 'motion_frames_written')
                receive()
                remaining = deadline - time.monotonic()
                if remaining > 0:
                    time.sleep(min(PERIOD, remaining))
            result['motion_command_phase_seconds'] = time.monotonic() - started
        result['status'] = 'commands_sent_execution_unverified'
    except KeyboardInterrupt:
        result['status'] = 'interrupted_attempting_stop'
    except (serial.SerialException, OSError) as exc:
        result['status'] = 'error'
        result['error'] = str(exc)
        if not result['port_opened']:
            result['execution_context'] = windows_execution_context()
    finally:
        try:
            if result['port_opened']:
                # This is best-effort serial stopping, not a hardware emergency stop.
                # Keep retrying zero even if a previous write or receive failed.
                for _ in range(STOP_FRAMES):
                    try:
                        write(stop, 'stop_frames_written')
                        time.sleep(PERIOD)
                    except (serial.SerialException, OSError, KeyboardInterrupt) as exc:
                        result['stop_errors'].append(str(exc) or 'Interrupted during stop')
        finally:
            link.close()
    result['rx_nonzero_bytes'] = result['rx_bytes'] - result['rx_zero_bytes']
    if result['stop_errors']:
        result['status'] = 'stop_write_error_use_hardware_cutoff'
    return result


def verified_chassis_port(devices, requested):
    port = select_port(devices, requested)
    matching = [p for p in devices['ports'] if p['port'].upper() == port.upper()
                and (p['vid'], p['pid']) == (0x1A86, 0x55D4)
                and (p.get('serial_number') or '').upper() == EXPECTED_SERIAL]
    if len(matching) != 1:
        raise ValueError('Selected port is not the previously tested CH9102 chassis adapter.')
    return port


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    action = cli.add_mutually_exclusive_group()
    action.add_argument('--move', action='store_true', help='Send the fixed forward pulse, then zero')
    action.add_argument('--stop-only', action='store_true', help='Send zero only')
    cli.add_argument('--port', default='COM9')
    cli.add_argument('--distance-m', type=float, default=DEFAULT_DISTANCE,
                     help='Nominal distance in metres at 0.01 m/s; maximum 0.20 m')
    cli.add_argument('--output', type=Path)
    args = cli.parse_args()
    try:
        duration, max_frames = motion_plan(args.distance_m)
    except ValueError as exc:
        cli.error(str(exc))
    if not args.move and not args.stop_only:
        print(json.dumps({'dry_run': True, 'port': args.port, 'vx_m_s': SPEED,
                          'seconds': duration, 'nominal_displacement_mm': args.distance_m * 1000,
                          'max_motion_frames': max_frames,
                          'forward_frame': encode_command(SPEED).hex(' '),
                          'stop_frame': encode_command().hex(' '),
                          'note': 'No port opened. --move explicitly enables one forward pulse.'}, indent=2))
        return 0
    print('Keep physical power cutoff available. Firmware communication watchdog is disabled.', flush=True)
    if args.move:
        print(f'Forward command: {SPEED:.3f} m/s for {duration:g} seconds; '
              f'nominal travel {args.distance_m * 100:g} cm, then zero speed. '
              'Actual distance is not measured.', flush=True)
    try:
        devices = inventory()
        result = {'inventory': devices,
                  'measurement': run_motion_test(verified_chassis_port(devices, args.port),
                                                 args.stop_only, args.distance_m)}
    except (OSError, ValueError) as exc:
        result = {'error': str(exc)}
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    measurement = result.get('measurement', result)
    print(json.dumps(measurement, ensure_ascii=False, indent=2))
    failed = 'error' in result or measurement.get('status') in ('error', 'stop_write_error_use_hardware_cutoff')
    return 2 if failed else 0


if __name__ == '__main__':
    if hasattr(sys.stdout, 'reconfigure'):
        sys.stdout.reconfigure(encoding='utf-8')
    raise SystemExit(main())
