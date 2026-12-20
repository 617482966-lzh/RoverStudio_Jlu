"""Differential chassis protocol check. Default: listen only; never sends motion.

Run with the project's Python environment containing pyserial.
"""
import argparse
import ctypes
import json
import math
import os
import struct
import sys
import time
from collections import Counter
from functools import reduce
from pathlib import Path


def xor_checksum(data):
    return reduce(int.__xor__, data, 0)


def encode_command(vx=0.0, wz=0.0, vy=0.0):
    """Build an 11-byte command; SI units, signed big-endian, scale 1000.

    Only differential drive is supported. Both reserved bytes remain zero.
    Values must be exact multiples of 0.001 to avoid silent quantization.
    """
    if vy != 0:
        raise ValueError('Differential drive requires Vy = 0; no crab mode.')
    values = []
    for value in (vx, vy, wz):
        if not math.isfinite(value) or not -32.768 <= value <= 32.767:
            raise ValueError('Velocity is outside the signed int16 range.')
        scaled = round(value * 1000)
        if not math.isclose(value * 1000, scaled, abs_tol=1e-8, rel_tol=0):
            raise ValueError('Velocity resolution is 0.001.')
        values.append(scaled)
    body = bytes((0x7B, 0, 0)) + struct.pack('>hhh', *values)
    return body + bytes((xor_checksum(body), 0x7D))


class TelemetryParser:
    """Recover standard frames while atomically skipping motor extensions.

    A single bounded framer recognizes 24-byte/E1/E2/E3 packets, so an embedded
    0x7B inside SDO payloads cannot become false chassis feedback. The original
    feed() return value remains a list of standard decoded dictionaries.
    """

    def __init__(self):
        from can_sdo_feedback import SdoFeedbackParser
        self._framer = SdoFeedbackParser()
        self.sdo_frames = []
        self.latest_sdo_motors = None

    @property
    def buffer(self):
        return self._framer._buffer

    def feed(self, data):
        self.sdo_frames = self._framer.feed(data)
        for sdo_frame in self.sdo_frames:
            if sdo_frame.get('type') == 'sdo_dynamic':
                self.latest_sdo_motors = sdo_frame.get('motors')
        return [decode_telemetry(frame) for frame in self._framer.legacy_frames]

    def record_chunk(self, chunk, result):
        """Parse incoming bytes and update legacy + high-resolution SDO velocity fields."""
        from can_sdo_feedback import resolve_chassis_velocity
        frames = self.feed(chunk)
        result['valid_frames'] += len(frames)
        result['sdo_frames'] = result.get('sdo_frames', 0) + len(self.sdo_frames)
        result['last_frames'] = (result['last_frames'] + frames)[-3:]
        if frames or self.sdo_frames:
            result['last_chassis_velocity'] = resolve_chassis_velocity(
                result['last_frames'][-1] if result['last_frames'] else None,
                self.latest_sdo_motors,
            )
        return frames


def decode_telemetry(frame):
    if len(frame) != 24 or frame[0] != 0x7B or frame[-1] != 0x7D:
        raise ValueError('Invalid telemetry frame boundary/length.')
    if xor_checksum(frame[:22]) != frame[22]:
        raise ValueError('Invalid telemetry checksum.')
    values = struct.unpack('>10h', frame[2:22])
    return {
        'hex': frame.hex(' '), 'flag_stop': frame[1],
        'vx_m_s': values[0] / 1000, 'vy_m_s': values[1] / 1000,
        'wz_rad_s': values[2] / 1000,
        'accel_raw': values[3:6], 'gyro_raw': values[6:9],
        'voltage_v': values[9] / 1000,
    }


def windows_interfaces():
    """Enumerate enabled COM interfaces by unique path, even with duplicate COMs."""
    if os.name != 'nt':
        return []
    from ctypes import wintypes as w
    from serial.tools import list_ports_windows as api

    class Interface(ctypes.Structure):
        _fields_ = [('cbSize', w.DWORD), ('guid', api.GUID),
                    ('flags', w.DWORD), ('reserved', api.ULONG_PTR)]

    guid = api.GUID(0x86E0D1E0, 0x8089, 0x11D0,
                    (w.BYTE * 8)(0x9C, 0xE4, 0x08, 0x00, 0x3E, 0x30, 0x1F, 0x73))
    enum = api.setupapi.SetupDiEnumDeviceInterfaces
    enum.argtypes = [api.HDEVINFO, api.PSP_DEVINFO_DATA,
                     ctypes.POINTER(api.GUID), w.DWORD, ctypes.POINTER(Interface)]
    enum.restype = w.BOOL
    detail = api.setupapi.SetupDiGetDeviceInterfaceDetailW
    detail.argtypes = [api.HDEVINFO, ctypes.POINTER(Interface), ctypes.c_void_p,
                       w.DWORD, ctypes.POINTER(w.DWORD), api.PSP_DEVINFO_DATA]
    detail.restype = w.BOOL
    handle = api.SetupDiGetClassDevs(ctypes.byref(guid), None, 0, 18)
    rows = []
    try:
        index = 0
        while True:
            interface = Interface()
            interface.cbSize = ctypes.sizeof(interface)
            if not enum(handle, None, ctypes.byref(guid), index, ctypes.byref(interface)):
                error = ctypes.GetLastError()
                if error != 259:  # ERROR_NO_MORE_ITEMS
                    raise ctypes.WinError(error)
                break
            index += 1
            size = w.DWORD()
            detail(handle, ctypes.byref(interface), None, 0, ctypes.byref(size), None)
            if not size.value:
                raise ctypes.WinError()
            buffer = ctypes.create_string_buffer(size.value)
            ctypes.cast(buffer, ctypes.POINTER(w.DWORD))[0] = (
                8 if ctypes.sizeof(ctypes.c_void_p) == 8 else 6)
            device = api.SP_DEVINFO_DATA()
            device.cbSize = ctypes.sizeof(device)
            if not detail(handle, ctypes.byref(interface), buffer, size.value,
                          None, ctypes.byref(device)):
                raise ctypes.WinError()
            name = ctypes.create_unicode_buffer(2048)
            api.SetupDiGetDeviceRegistryProperty(handle, ctypes.byref(device),
                api.SPDRP_FRIENDLYNAME, None, ctypes.byref(name), ctypes.sizeof(name), None)
            rows.append({'description': name.value,
                         'path': ctypes.wstring_at(ctypes.addressof(buffer) + 4)})
    finally:
        api.SetupDiDestroyDeviceInfoList(handle)
    return rows


def inventory():
    from serial.tools.list_ports import comports
    rows = [{'port': p.device, 'description': p.description, 'hwid': p.hwid,
             'vid': p.vid, 'pid': p.pid, 'serial_number': p.serial_number}
            for p in comports()]
    counts = Counter(p['port'].upper() for p in rows)
    return {'ports': rows, 'duplicate_com_names': [p for p, n in counts.items() if n > 1],
            'interfaces': windows_interfaces()}


def select_port(devices, requested=None):
    if requested:
        if requested.upper() in devices['duplicate_com_names']:
            raise ValueError('Duplicate COM name: select the unique device path or use auto CH9102.')
        return requested
    candidates = [p['path'] for p in devices['interfaces']
                  if 'vid_1a86&pid_55d4#' in p['path'].lower()]
    if len(candidates) == 1:
        return candidates[0]
    if candidates:
        raise ValueError('Multiple CH9102 devices: specify --port with a unique interface path.')
    ports = [p['port'] for p in devices['ports'] if (p['vid'], p['pid']) == (0x1A86, 0x55D4)]
    if len(ports) == 1 and ports[0].upper() not in devices['duplicate_com_names']:
        return ports[0]
    raise ValueError('Cannot uniquely select CH9102. Inspect --list and specify --port.')


def windows_execution_context():
    """Inspect the current process token without changing any permissions."""
    if os.name != 'nt':
        return {}
    from ctypes import wintypes as w
    kernel = ctypes.WinDLL('kernel32', use_last_error=True)
    security = ctypes.WinDLL('advapi32', use_last_error=True)
    kernel.GetCurrentProcess.restype = w.HANDLE
    security.OpenProcessToken.argtypes = [w.HANDLE, w.DWORD, ctypes.POINTER(w.HANDLE)]
    security.OpenProcessToken.restype = w.BOOL
    security.GetTokenInformation.argtypes = [w.HANDLE, ctypes.c_int, ctypes.c_void_p,
                                             w.DWORD, ctypes.POINTER(w.DWORD)]
    security.GetTokenInformation.restype = w.BOOL
    kernel.CloseHandle.argtypes = [w.HANDLE]
    kernel.CloseHandle.restype = w.BOOL
    token = w.HANDLE()
    if not security.OpenProcessToken(kernel.GetCurrentProcess(), 8, ctypes.byref(token)):
        return {'token_query_error': ctypes.get_last_error()}
    context = {}
    try:
        size = w.DWORD()
        flag = w.DWORD()
        if security.GetTokenInformation(token, 29, ctypes.byref(flag),
                                       ctypes.sizeof(flag), ctypes.byref(size)):
            context['is_app_container'] = bool(flag.value)
        security.GetTokenInformation(token, 25, None, 0, ctypes.byref(size))
        if size.value:
            buffer = ctypes.create_string_buffer(size.value)
            if security.GetTokenInformation(token, 25, buffer, size.value, ctypes.byref(size)):
                sid = ctypes.cast(buffer, ctypes.POINTER(ctypes.c_void_p))[0]
                security.GetSidSubAuthorityCount.argtypes = [ctypes.c_void_p]
                security.GetSidSubAuthorityCount.restype = ctypes.POINTER(ctypes.c_ubyte)
                security.GetSidSubAuthority.argtypes = [ctypes.c_void_p, w.DWORD]
                security.GetSidSubAuthority.restype = ctypes.POINTER(w.DWORD)
                count = security.GetSidSubAuthorityCount(sid)[0]
                rid = security.GetSidSubAuthority(sid, count - 1)[0]
                context['integrity_level'] = {0x1000: 'Low', 0x2000: 'Medium',
                    0x3000: 'High', 0x4000: 'System'}.get(rid, hex(rid))
    finally:
        kernel.CloseHandle(token)
    return context


def listen(port, baud, seconds, send_stop=False, zero_probe=False):
    import serial
    result = {'port': port, 'baud': baud, 'rx_bytes': 0, 'tx_bytes': 0,
              'valid_frames': 0, 'sdo_frames': 0, 'motion_verified': False,
              'last_frames': [], 'last_chassis_velocity': None,
              'first_rx_hex': '', 'port_opened': False, 'rx_zero_bytes': 0,
              'command_acceptance': 'unverified'}
    link = serial.Serial(port=None, baudrate=baud, timeout=0.1, write_timeout=0.5)
    link.dtr = False
    link.rts = False
    link.port = port
    parser = TelemetryParser()
    first_rx = bytearray()
    def capture(duration):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            chunk = link.read(min(link.in_waiting or 1, 4096))
            first_rx.extend(chunk[:max(0, 120 - len(first_rx))])
            result['first_rx_hex'] = first_rx.hex(' ')
            result['rx_bytes'] += len(chunk)
            result['rx_zero_bytes'] += chunk.count(0)
            parser.record_chunk(chunk, result)
    try:
        link.open()
        result['port_opened'] = True
        capture(seconds)
        if send_stop or zero_probe:
            if not result['valid_frames'] and not zero_probe:
                raise ValueError('No valid chassis telemetry; zero-speed transmission skipped.')
            if zero_probe:
                result['rx_bytes_before_probe'] = result['rx_bytes']
                result['valid_frames_before_probe'] = result['valid_frames']
            stop = encode_command()
            result['stop_frame'] = stop.hex(' ')
            for _ in range(5):
                written = link.write(stop)
                result['tx_bytes'] += written
                if written != len(stop):
                    raise IOError('Incomplete zero-speed frame write.')
                time.sleep(0.05)
            if zero_probe:
                capture(1)
                result['rx_bytes_after_probe'] = result['rx_bytes'] - result['rx_bytes_before_probe']
                result['valid_frames_after_probe'] = result['valid_frames'] - result['valid_frames_before_probe']
                result['command_acceptance'] = 'unverified_no_command_ack_in_protocol'
        result['rx_nonzero_bytes'] = result['rx_bytes'] - result['rx_zero_bytes']
        result['status'] = ('telemetry_received_control_unverified' if result['valid_frames']
                            else 'no_valid_telemetry')
        if result['rx_bytes'] and not result['rx_nonzero_bytes']:
            result['status'] = 'all_zero_stream_no_valid_telemetry'
    except (serial.SerialException, OSError, ValueError) as exc:
        result['status'] = 'error'
        result['error'] = str(exc)
        if not result['port_opened']:
            try:
                context = windows_execution_context()
            except (OSError, AttributeError):
                context = {}
            result['execution_context'] = context
            if context.get('is_app_container'):
                result['error_hint'] = (
                    '当前进程位于 Windows AppContainer，设备访问可能受限。'
                    '请从文件资源管理器双击 run_chassis_test.cmd，'
                    '或在本机普通 PowerShell 中运行同一脚本。'
                    '脚本不会更改系统权限。')
    finally:
        link.close()
    return result


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--list', action='store_true', help='List ports without opening them')
    cli.add_argument('--examples', action='store_true', help='Print corrected frames offline')
    cli.add_argument('--port', help='COM name or unique Windows device interface path')
    cli.add_argument('--baud', type=int, choices=(115200, 9600), default=115200)
    cli.add_argument('--seconds', type=float, default=5)
    transmit = cli.add_mutually_exclusive_group()
    transmit.add_argument('--stop', action='store_true', help='Send only zero-speed frames after valid telemetry')
    transmit.add_argument('--zero-probe', action='store_true',
                          help='Explicitly send five zero-speed frames even when telemetry is invalid; then listen 1 second')
    cli.add_argument('--brief', action='store_true', help='Print only the measurement; JSON file keeps full inventory')
    cli.add_argument('--output', type=Path, help='Write JSON diagnostic evidence')
    args = cli.parse_args()
    if not math.isfinite(args.seconds) or not 0 < args.seconds <= 60:
        cli.error('--seconds must be greater than 0 and at most 60')
    if args.zero_probe and args.baud != 115200:
        cli.error('--zero-probe uses the chassis 115200-baud protocol')
    if args.examples:
        for vx, wz in ((0, 0), (.01, 0), (-.01, 0), (.01, .003), (-.01, .003), (0, .003)):
            print(f'Vx={vx:+.3f} m/s, Wz={wz:+.3f} rad/s: {encode_command(vx, wz).hex(" ").upper()}')
        return 0
    try:
        devices = inventory()
        result = {'inventory': devices}
        if not args.list:
            port = select_port(devices, args.port)
            if args.zero_probe:
                known_ch9102 = [p['port'].upper() for p in devices['ports']
                               if (p['vid'], p['pid']) == (0x1A86, 0x55D4)]
                known_paths = [p['path'].lower() for p in devices['interfaces']
                               if 'vid_1a86&pid_55d4#' in p['path'].lower()]
                if port.upper() not in known_ch9102 and port.lower() not in known_paths:
                    raise ValueError('--zero-probe requires an enumerated CH9102 chassis adapter')
            result['measurement'] = listen(port, args.baud, args.seconds, args.stop, args.zero_probe)
    except (OSError, ValueError, ImportError) as exc:
        result = {'error': str(exc)}
    content = json.dumps(result, ensure_ascii=False, indent=2)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(content + '\n', encoding='utf-8')
    print(json.dumps(result.get('measurement', result), ensure_ascii=False, indent=2)
          if args.brief else content)
    return 2 if 'error' in result or result.get('measurement', {}).get('status') == 'error' else 0


if __name__ == '__main__':
    if hasattr(sys.stdout, 'reconfigure'):
        sys.stdout.reconfigure(encoding='utf-8')
    raise SystemExit(main())
