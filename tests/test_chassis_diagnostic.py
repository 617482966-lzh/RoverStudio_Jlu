import math
import struct
import unittest
from unittest.mock import patch

from can_sdo_feedback import OBJECTS, crc16_ccitt
from chassis_diagnostic import (TelemetryParser, decode_telemetry, encode_command,
                                listen, select_port, xor_checksum)


class ProtocolTests(unittest.TestCase):
    def test_corrected_reference_frames(self):
        cases = [
            (0, 0, '7B 00 00 00 00 00 00 00 00 7B 7D'),
            (.01, 0, '7B 00 00 00 0A 00 00 00 00 71 7D'),
            (-.01, 0, '7B 00 00 FF F6 00 00 00 00 72 7D'),
            (.01, .003, '7B 00 00 00 0A 00 00 00 03 72 7D'),
            (-.01, .003, '7B 00 00 FF F6 00 00 00 03 71 7D'),
            (0, .003, '7B 00 00 00 00 00 00 00 03 78 7D'),
        ]
        for vx, wz, expected in cases:
            with self.subTest(vx=vx, wz=wz):
                self.assertEqual(encode_command(vx, wz), bytes.fromhex(expected))

    def test_original_examples_have_errors(self):
        examples = [
            ('7B 00 00 FF F5 00 00 00 00 71 7D', True),
            ('7B 00 00 00 0A 00 00 00 03 71 7D', False),
            ('7B 00 00 FF F5 00 00 00 03 71 7D', False),
            ('7B 00 03 00 00 00 0A 00 00 72 7D', True),
            ('7B 00 03 00 0A 00 0A 00 00 78 7D', True),
            ('7B 00 01 00 00 00 00 00 03 79 7D', True),
        ]
        for text, valid in examples:
            frame = bytes.fromhex(text)
            self.assertEqual(xor_checksum(frame[:9]) == frame[9], valid)
        self.assertEqual(struct.unpack('>h', bytes.fromhex('FF F5'))[0], -11)

    def test_reject_lateral_invalid_and_unrepresentable_speeds(self):
        for kwargs in ({'vy': .01}, {'vx': float('nan')}, {'wz': float('inf')},
                       {'vx': 32.768}, {'vx': -.0001}):
            with self.assertRaises(ValueError):
                encode_command(**kwargs)
        self.assertEqual(encode_command(-32.768)[3:5], b'\x80\x00')

    def test_parser_recovers_noise_corruption_and_split_frames(self):
        body = bytes((0x7B, 0)) + struct.pack('>10h', -10, 0, 3, 123, -45, 0, 1, 2, 3, 24500)
        frame = body + bytes((xor_checksum(body), 0x7D))
        corrupt = bytearray(frame)
        corrupt[5] ^= 0x01
        parser = TelemetryParser()
        self.assertEqual(parser.feed(b'noise' + bytes(corrupt) + frame[:8]), [])
        frames = parser.feed(frame[8:] + frame)
        self.assertEqual(len(frames), 2)
        self.assertEqual(frames[0]['vx_m_s'], -.01)
        self.assertEqual(frames[0]['voltage_v'], 24.5)
        with self.assertRaises(ValueError):
            decode_telemetry(bytes(corrupt))

    def test_port_selection_avoids_duplicate_com_names(self):
        devices = {'duplicate_com_names': ['COM5'], 'ports': [], 'interfaces': [
            {'path': r'\\?\usb#vid_1a86&pid_55d4#unique'}]}
        self.assertIn('unique', select_port(devices))
        with self.assertRaises(ValueError):
            select_port(devices, 'COM5')
        devices['interfaces'] *= 2
        with self.assertRaises(ValueError):
            select_port(devices)

    def test_listener_is_receive_only_and_blocks_stop_without_telemetry(self):
        for stop in (False, True):
            with patch('serial.Serial') as factory:
                link = factory.return_value
                link.in_waiting = 0
                link.read.return_value = b''
                with patch('chassis_diagnostic.time.monotonic', side_effect=[0, 2]):
                    result = listen('COM99', 115200, 1, stop)
                link.write.assert_not_called()
                link.close.assert_called_once()
                self.assertEqual(result['tx_bytes'], 0)
                self.assertFalse(result['motion_verified'])
                self.assertEqual(result['status'], 'error' if stop else 'no_valid_telemetry')

    def test_stop_sends_only_zero_after_valid_telemetry(self):
        body = bytes((0x7B, 0)) + struct.pack('>10h', *([0] * 10))
        frame = body + bytes((xor_checksum(body), 0x7D))
        with patch('serial.Serial') as factory:
            link = factory.return_value
            link.in_waiting = 24
            link.read.return_value = frame
            link.write.return_value = 11
            with patch('chassis_diagnostic.time.monotonic', side_effect=[0, 0, 2]), \
                    patch('chassis_diagnostic.time.sleep'):
                result = listen('COM99', 115200, 1, True)
            self.assertEqual(link.write.call_count, 5)
            for call in link.write.call_args_list:
                self.assertEqual(call.args, (encode_command(),))
            self.assertEqual(result['tx_bytes'], 55)
            self.assertEqual(result['valid_frames'], 1)
            self.assertFalse(result['motion_verified'])

    def test_explicit_zero_probe_writes_with_zero_stream_and_reports_no_ack(self):
        with patch('serial.Serial') as factory:
            link = factory.return_value
            link.in_waiting = 24
            link.read.return_value = bytes(24)
            link.write.return_value = 11
            with patch('chassis_diagnostic.time.monotonic', side_effect=[0, 0, 2, 3, 3, 5]), \
                    patch('chassis_diagnostic.time.sleep'):
                result = listen('COM9', 115200, 1, zero_probe=True)
            self.assertEqual(link.write.call_count, 5)
            for call in link.write.call_args_list:
                self.assertEqual(call.args, (bytes.fromhex('7B 00 00 00 00 00 00 00 00 7B 7D'),))
            self.assertEqual(result['tx_bytes'], 55)
            self.assertEqual(result['rx_bytes_before_probe'], 24)
            self.assertEqual(result['rx_bytes_after_probe'], 24)
            self.assertEqual(result['rx_zero_bytes'], 48)
            self.assertEqual(result['rx_nonzero_bytes'], 0)
            self.assertEqual(result['status'], 'all_zero_stream_no_valid_telemetry')
            self.assertIn('unverified', result['command_acceptance'])
            self.assertFalse(result['motion_verified'])
            link.close.assert_called_once()

    def test_open_error_never_sends_probe(self):
        with patch('serial.Serial') as factory, patch(
                'chassis_diagnostic.windows_execution_context',
                return_value={'is_app_container': True, 'integrity_level': 'Low'}):
            link = factory.return_value
            link.open.side_effect = PermissionError('Access denied')
            result = listen('COM9', 115200, 1, zero_probe=True)
            link.write.assert_not_called()
            link.close.assert_called_once()
            self.assertFalse(result['port_opened'])
            self.assertEqual(result['tx_bytes'], 0)
            self.assertEqual(result['status'], 'error')
            self.assertTrue(result['execution_context']['is_app_container'])
            self.assertIn('run_chassis_test.cmd', result['error_hint'])

    def test_listen_reports_high_res_sdo_chassis_velocity(self):
        body = bytes((0x7B, 0)) + struct.pack('>10h', 4, 0, 0, 0, 0, 0, 0, 0, 0, 24000)
        legacy = body + bytes((xor_checksum(body), 0x7D))
        e2 = bytearray(250)
        e2[:5] = b'\x7e\xe2\x01\xfa\x00'
        struct.pack_into('<II', e2, 5, 1, 100)
        e2[13:15] = bytes((12, 4))
        widths = sum((OBJECTS[i]['width'] - 1) << (i * 2) for i in range(12))
        for target, (node, raw_vel) in enumerate(((1, 50), (3, 50), (2, -50), (4, -50))):
            off = 15 + target * 58
            struct.pack_into('<BHHH', e2, off, node, 0xFFF, 0xFFF, 0)
            e2[off + 7 : off + 10] = widths.to_bytes(3, 'little')
            struct.pack_into('<I', e2, off + 14, raw_vel & 0xFFFFFFFF)
        struct.pack_into('<H', e2, len(e2) - 3, crc16_ccitt(e2[:-3]))
        e2[-1] = 0x7F
        pkt = legacy + bytes(e2)
        with patch('serial.Serial') as factory:
            link = factory.return_value
            link.in_waiting = len(pkt)
            link.read.return_value = pkt
            with patch('chassis_diagnostic.time.monotonic', side_effect=[0, 0, 2]):
                result = listen('COM99', 115200, 1, False)
        self.assertEqual(result['valid_frames'], 1)
        self.assertEqual(result['sdo_frames'], 1)
        self.assertEqual(result['last_chassis_velocity']['source'], 'sdo_velocity')
        self.assertAlmostEqual(
            result['last_chassis_velocity']['vx_m_s'],
            math.pi * 0.15 * 5.0 / (8.0 * 60.0),
            places=8,
        )


if __name__ == '__main__':
    unittest.main()
