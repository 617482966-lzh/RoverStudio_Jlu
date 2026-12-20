"""Passive SDO/GUI integration. Every serial device is a fake."""
import os
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')

import math
import struct
import time
import unittest
from unittest.mock import patch

from PySide6.QtWidgets import QApplication, QAbstractItemView
from PySide6.QtTest import QTest

from can_sdo_feedback import OBJECTS, crc16_ccitt
from chassis_control import ControlSession, LEASE_SECONDS, MONITOR_STALE_SECONDS
from chassis_control_gui import ControlWindow, SerialWorker
from chassis_diagnostic import TelemetryParser, encode_command, xor_checksum


def finish(frame):
    struct.pack_into('<H', frame, len(frame) - 3, crc16_ccitt(frame[:-3]))
    frame[-1] = 0x7F
    return bytes(frame)


def dynamic_frame(nodes=(1, 3, 2, 4), valid=0xFFF, fresh=0xFFF, unsupported=0,
                  zero_values=False, velocity_raws=None):
    frame = bytearray(250)
    frame[:5] = b'\x7e\xe2\x01\xfa\x00'
    struct.pack_into('<II', frame, 5, 9, 123456)
    frame[13:15] = bytes((12, 4))
    values = [-100, -123, 2000, 0x37, 0, 3270, 25, -100, 3, 3, 600, 5000]
    if zero_values:
        values = [0] * 12
    for target, node in enumerate(nodes):
        offset = 15 + target * 58
        struct.pack_into('<BHHH', frame, offset, node, valid, fresh, unsupported)
        widths = sum((OBJECTS[i]['width'] - 1) << (i * 2) for i in range(12))
        frame[offset + 7:offset + 10] = widths.to_bytes(3, 'little')
        for i, value in enumerate(values):
            if i == 0 and not zero_values:
                value -= target
            elif i == 1 and velocity_raws is not None:
                value = velocity_raws[target]
            struct.pack_into('<I', frame, offset + 10 + i * 4, value & 0xFFFFFFFF)
    return finish(frame)


def compact_frame(dynamic=None, single=None):
    """Actual E4 codec1 wire bytes; do not bypass the public streaming parser."""
    original = (dynamic if dynamic is not None else dynamic_frame()) + (
        single if single is not None else object_frame())
    encoded = bytearray()
    offset = 0
    while offset < len(original):
        run = 1
        while (offset + run < len(original) and run < 130 and
               original[offset + run] == original[offset]):
            run += 1
        if run >= 3:
            encoded.extend((128 + run - 3, original[offset]))
            offset += run
            continue
        start = offset
        offset += run
        while offset < len(original) and offset - start < 128:
            if (offset + 2 < len(original) and
                    original[offset] == original[offset + 1] == original[offset + 2]):
                break
            offset += 1
        encoded.append(offset - start - 1)
        encoded.extend(original[start:offset])
    frame = bytearray(8 + len(encoded) + 3)
    frame[:3] = b'\x7e\xe4\x01'
    struct.pack_into('<H', frame, 3, len(frame))
    frame[5] = 1
    struct.pack_into('<H', frame, 6, len(original))
    frame[8:-3] = encoded
    return finish(frame)


def object_frame(field=12, raw=0x20192, nodes=(1, 3, 2, 4), flags=3):
    frame = bytearray(82)
    frame[:5] = b'\x7e\xe3\x01\x52\x00'
    struct.pack_into('<II', frame, 5, 10, 123456)
    meta = OBJECTS[field]
    frame[13] = field
    struct.pack_into('<H', frame, 14, meta['index'])
    frame[16:19] = bytes((meta['subindex'], int(meta['is_signed']), 4))
    for target, node in enumerate(nodes):
        struct.pack_into('<BBBIII', frame, 19 + target * 15,
                         node, flags, meta['width'], raw & 0xFFFFFFFF, 200, 0)
    return finish(frame)


def standard_frame(vx=10):
    body = b'\x7b\x00' + struct.pack('>10h', vx, 0, 0, 1, 2, 3, 4, 5, 6, 12000)
    return body + bytes((xor_checksum(body), 0x7D))


def extension_with_embedded_standard():
    # Invalid measurements can retain any raw bits, including a full valid
    # standard packet; the outer CRC determines packet ownership.
    frame = bytearray(dynamic_frame(valid=0, fresh=0))
    frame[25:49] = standard_frame(999)
    return finish(frame)


class Clock:
    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += seconds


class Link:
    def __init__(self, data=b''):
        self.receive_bytes = bytearray(data)
        self.frames = []
        self.is_open = False
        self.read_calls = 0
        self.port = None

    def open(self):
        self.is_open = True

    def close(self):
        self.is_open = False

    @property
    def in_waiting(self):
        return len(self.receive_bytes)

    def read(self, size):
        self.read_calls += 1
        data = bytes(self.receive_bytes[:size])
        del self.receive_bytes[:size]
        return data

    def write(self, data):
        self.frames.append(data)
        return len(data)


class SdoControlIntegrationTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.session = ControlSession(self.clock)

    def test_dynamic_feedback_populates_all_motor_fields_with_real_units(self):
        self.session.receive(dynamic_frame())
        state = self.session.snapshot()
        self.assertEqual(state['sdo_frames'], 1)
        self.assertEqual(state['sdo_age'], 0)
        for name, node in zip('ABCD', (1, 3, 2, 4)):
            row = state['motor_monitoring'][name]
            self.assertEqual(row['node_id'], node)
            self.assertEqual(row['fields']['CURRENT']['value'], 1)
            self.assertAlmostEqual(row['fields']['VELOCITY']['value'], -12.3)
            self.assertEqual(row['fields']['VOLTAGE']['value'], 10)
            self.assertEqual(row['fields']['TEMPERATURE']['value'], 25)
            self.assertTrue(row['fields']['STATUS']['fresh'])

    def test_object_feedback_is_saved_without_erasing_other_dynamic_fields(self):
        self.session.receive(dynamic_frame() + object_frame())
        row = self.session.snapshot()['motor_monitoring']['A']
        self.assertEqual(row['objects']['DEVICE_TYPE']['raw'], 0x20192)
        self.assertEqual(row['objects']['DEVICE_TYPE']['age_ms'], 200)
        self.assertEqual(row['fields']['VELOCITY']['value'], -12.3)
        self.assertEqual(row['fields']['DEVICE_TYPE']['value'], 0x20192)

    def test_passive_receive_never_enables_or_transmits_motion(self):
        link = Link()
        self.session.receive(dynamic_frame() + object_frame())
        self.session.tick(link)
        self.assertEqual(link.frames, [])
        self.assertFalse(self.session.snapshot()['enabled'])
        self.assertEqual(self.session.snapshot()['target'], (0, 0))

    def test_monitoring_does_not_renew_a_motion_lease(self):
        link = Link()
        self.session.set_enabled(True)
        self.session.start(.01, 0, 3)
        self.session.tick(link)
        self.clock.advance(LEASE_SECONDS + .01)
        self.session.receive(dynamic_frame())
        self.session.tick(link)
        self.assertEqual(link.frames, [encode_command(.01), encode_command()])
        self.assertFalse(self.session.snapshot()['moving'])

    def test_pc_staleness_marks_values_without_losing_last_raw_readings(self):
        self.session.receive(dynamic_frame())
        self.clock.advance(MONITOR_STALE_SECONDS + .01)
        state = self.session.snapshot()
        field = state['motor_monitoring']['A']['fields']['VELOCITY']
        self.assertFalse(field['fresh'])
        self.assertTrue(field['source_fresh'])
        self.assertEqual(field['raw'], -123)
        self.assertGreater(state['sdo_age'], .5)
        self.assertTrue(field['valid'])

    def test_source_stale_and_unsupported_flags_are_preserved(self):
        mask = 0xFFF ^ (1 << 2)
        self.session.receive(dynamic_frame(valid=mask, fresh=0, unsupported=1 << 2))
        fields = self.session.snapshot()['motor_monitoring']['A']['fields']
        self.assertFalse(fields['VELOCITY']['fresh'])
        self.assertTrue(fields['CURRENT']['unsupported'])
        self.assertIsNone(fields['CURRENT']['value'])

    def test_snapshot_values_cannot_mutate_the_cache(self):
        self.session.receive(dynamic_frame())
        self.session.snapshot()['motor_monitoring']['A']['fields']['CURRENT']['value'] = 99
        self.assertEqual(self.session.snapshot()['motor_monitoring']['A']['fields']['CURRENT']['value'], 1)

    def test_changed_node_does_not_keep_another_motor_identity(self):
        self.session.receive(object_frame())
        self.session.receive(dynamic_frame(nodes=(11, 13, 12, 14)))
        row = self.session.snapshot()['motor_monitoring']['A']
        self.assertEqual(row['node_id'], 11)
        self.assertNotIn('DEVICE_TYPE', row['objects'])
        self.assertNotIn('DEVICE_TYPE', row['fields'])

    def test_bad_crc_does_not_refresh_monitoring_or_create_measurements(self):
        corrupt = bytearray(dynamic_frame())
        corrupt[-2] ^= 1
        self.session.receive(corrupt)
        state = self.session.snapshot()
        self.assertEqual(state['sdo_frames'], 0)
        self.assertIsNone(state['sdo_age'])
        self.assertEqual(state['motor_monitoring']['A']['fields'], {})

    def test_fragmented_mixed_receive_retains_chassis_and_sdo(self):
        data = standard_frame() + dynamic_frame() + object_frame() + standard_frame(-10)
        for value in data:
            self.session.receive(bytes((value,)))
        state = self.session.snapshot()
        self.assertEqual(state['valid_frames'], 2)
        self.assertEqual(state['sdo_frames'], 2)
        self.assertEqual(state['telemetry']['vx_m_s'], -.01)

    def test_public_standard_parser_does_not_parse_embedded_payload_as_chassis(self):
        parser = TelemetryParser()
        frames = parser.feed(standard_frame(10) + extension_with_embedded_standard() + standard_frame(20))
        self.assertEqual([frame['vx_m_s'] for frame in frames], [.01, .02])
        self.assertEqual(len(parser.sdo_frames), 1)

    def test_public_parser_rejects_untrusted_extension_lengths_then_resynchronizes(self):
        parser = TelemetryParser()
        frames = parser.feed(b'noise\x7e\xe2\x01\xff\xff' + standard_frame(10))
        self.assertEqual(len(frames), 1)
        self.assertLessEqual(len(parser.buffer), 250)

    def test_snapshot_exposes_high_res_sdo_velocity_without_mutating_raw_telemetry(self):
        v5 = math.pi * 0.15 * 5.0 / (8.0 * 60.0)
        self.session.receive(standard_frame(4) + dynamic_frame(velocity_raws=(50, 50, -50, -50)))
        snap = self.session.snapshot()
        self.assertEqual(snap['telemetry']['vx_m_s'], 0.004)
        self.assertEqual(snap['chassis_velocity']['source'], 'sdo_velocity')
        self.assertAlmostEqual(snap['chassis_velocity']['vx_m_s'], v5, places=8)
        self.assertAlmostEqual(snap['chassis_velocity']['wz_rad_s'], 0.0, places=8)

        # Once SDO goes stale, snapshot falls back to raw 24B telemetry
        self.clock.advance(MONITOR_STALE_SECONDS + 0.1)
        self.session.receive(standard_frame(4))
        snap_stale = self.session.snapshot()
        self.assertEqual(snap_stale['chassis_velocity']['source'], 'legacy_vx_mm_s')
        self.assertEqual(snap_stale['chassis_velocity']['vx_m_s'], 0.004)


class SdoGuiIntegrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.ports = patch('chassis_control_gui.comports', return_value=[])
        self.ports.start()
        self.window = ControlWindow()
        self.clock = Clock()
        self.session = ControlSession(self.clock)

    def tearDown(self):
        self.window.close()
        self.app.processEvents()
        self.ports.stop()

    def test_readonly_table_starts_with_unknown_measurements(self):
        self.assertEqual(self.window.motor_table.editTriggers(), QAbstractItemView.EditTrigger.NoEditTriggers)
        self.assertEqual(self.window.motor_table.rowCount(), 4)
        self.assertEqual(self.window.motor_table.item(0, 1).text(), '--')
        self.assertEqual(self.window.motor_table.item(0, 8).text(), '等待监测')

    def test_table_displays_decoded_measurements_and_status_instead_of_target(self):
        compact = compact_frame()
        self.assertLess(len(compact), 343)
        self.session.receive(compact[:7])
        self.session.receive(compact[7:])
        self.window.on_update(self.session.snapshot())
        self.assertEqual(self.session.snapshot()['sdo_frames'], 2)
        self.assertIn('DEVICE_TYPE', self.session.snapshot()['motor_monitoring']['A']['objects'])
        self.assertEqual(self.window.motor_table.item(0, 0).text(), 'A / 1')
        self.assertEqual(self.window.motor_table.item(0, 1).text(), '-100')
        self.assertEqual(self.window.motor_table.item(0, 2).text(), '-12.3')
        self.assertEqual(self.window.motor_table.item(0, 3).text(), '1.000')
        self.assertEqual(self.window.motor_table.item(0, 4).text(), '10.000')
        self.assertEqual(self.window.motor_table.item(0, 6).text(), '0x0037')
        self.assertEqual(self.window.motor_table.item(0, 8).text(), '7/7 项新鲜')

    def test_no_rx_reports_waiting_for_serial_instead_of_motor_failure(self):
        self.window.on_update(self.session.snapshot())
        self.assertIn('等待串口回传', self.window.monitor_status.text())
        self.assertIn('SDO 查询由主控完成，上位机自动接收', self.window.monitor_status.text())
        self.assertNotIn('新固件', self.window.monitor_status.text())

    def test_standard_frames_without_motor_extension_request_matching_firmware(self):
        self.session.receive(standard_frame())
        self.window.on_update(self.session.snapshot())
        self.assertIn('已收到底盘反馈', self.window.monitor_status.text())
        self.assertIn('尚无电机监测', self.window.monitor_status.text())
        self.assertIn('新固件', self.window.monitor_status.text())
        self.assertEqual(self.window.motor_table.item(0, 0).text(), 'A / --')
        self.assertEqual(self.window.motor_table.item(0, 8).text(), '等待监测')

    def test_garbage_rx_does_not_claim_old_firmware(self):
        self.session.receive(b'noise' + bytes(24))
        self.window.on_update(self.session.snapshot())
        self.assertIn('未解码到电机监测', self.window.monitor_status.text())
        self.assertNotIn('新固件', self.window.monitor_status.text())

    def test_received_extension_without_valid_motor_values_is_not_waiting_for_frame(self):
        self.session.receive(compact_frame(dynamic=dynamic_frame(valid=0, fresh=0),
                                          single=object_frame(flags=0)))
        self.window.on_update(self.session.snapshot())
        self.assertEqual(self.window.motor_table.item(0, 0).text(), 'A / 1')
        self.assertEqual(self.window.motor_table.item(0, 1).text(), '--')
        self.assertEqual(self.window.motor_table.item(0, 8).text(), '已收监测/电机数据未就绪')
        self.assertIn('SDO 回传 2 帧', self.window.monitor_status.text())

    def test_all_displayed_objects_unsupported_is_explicit(self):
        self.session.receive(dynamic_frame(valid=0xF80, fresh=0xF80, unsupported=0x7F))
        self.window.on_update(self.session.snapshot())
        self.assertEqual(self.window.motor_table.item(0, 8).text(), '对象不支持')
        for column in range(1, 8):
            self.assertEqual(self.window.motor_table.item(0, column).text(), '不支持')

    def test_actual_valid_zero_values_are_displayed_as_zero(self):
        self.session.receive(compact_frame(dynamic=dynamic_frame(zero_values=True)))
        self.window.on_update(self.session.snapshot())
        self.assertEqual(self.window.motor_table.item(0, 1).text(), '0')
        self.assertEqual(self.window.motor_table.item(0, 2).text(), '0.0')
        self.assertEqual(self.window.motor_table.item(0, 3).text(), '0.000')
        self.assertEqual(self.window.motor_table.item(0, 4).text(), '0.000')
        self.assertEqual(self.window.motor_table.item(0, 6).text(), '0x0000')
        self.assertEqual(self.window.motor_table.item(0, 8).text(), '7/7 项新鲜')

    def test_table_explicitly_marks_stale_and_unsupported(self):
        self.session.receive(dynamic_frame(valid=0xFFB, fresh=0xFFB, unsupported=4))
        self.window.on_update(self.session.snapshot())
        self.assertEqual(self.window.motor_table.item(0, 3).text(), '不支持')
        self.clock.advance(.6)
        self.window.on_update(self.session.snapshot())
        self.assertEqual(self.window.motor_table.item(0, 2).text(), '过期')
        self.assertEqual(self.window.motor_table.item(0, 8).text(), '过期')
        self.assertIn('已过期', self.window.monitor_status.text())

    def test_serial_worker_passively_reads_existing_connection_without_initial_tx(self):
        link = Link(dynamic_frame())
        worker = SerialWorker('COM_FAKE')
        with patch('chassis_control_gui.serial.Serial', return_value=link) as factory:
            worker.start()
            deadline = time.monotonic() + 2
            while worker.session.snapshot()['sdo_frames'] == 0 and time.monotonic() < deadline:
                self.app.processEvents()
                QTest.qWait(5)
            self.assertEqual(worker.session.snapshot()['sdo_frames'], 1)
            self.assertEqual(link.frames, [])
            self.assertEqual(factory.call_count, 1)
            self.assertEqual(link.read_calls, 1)
            worker.session.shutdown()
            self.assertTrue(worker.wait(2000))
        self.assertEqual(link.frames, [encode_command()] * 10)
        self.assertFalse(link.is_open)

    def test_receive_error_uses_existing_stop_and_close_path(self):
        link = Link(b'x')
        link.read = lambda size: (_ for _ in ()).throw(OSError('read failed'))
        worker = SerialWorker('COM_FAKE')
        with patch('chassis_control_gui.serial.Serial', return_value=link):
            worker.start()
            self.assertTrue(worker.wait(2000))
        self.assertEqual(link.frames, [encode_command()] * 10)
        self.assertFalse(link.is_open)
        self.assertFalse(worker.session.snapshot()['moving'])

    def test_gui_feedback_status_shows_high_res_sdo_and_legacy_fallback(self):
        self.session.receive(standard_frame(4) + dynamic_frame(velocity_raws=(50, 50, -50, -50)))
        self.window.on_update(self.session.snapshot())
        txt = self.window.feedback_status.text()
        self.assertIn('[SDO 0.1rpm · D=0.15m]', txt)
        self.assertIn('+4.91 mm/s', txt)
        self.assertIn('Vx=+0.004 m/s', self.window.feedback_status.toolTip())

        self.clock.advance(MONITOR_STALE_SECONDS + 0.1)
        self.session.receive(standard_frame(4))
        self.window.on_update(self.session.snapshot())
        self.assertIn('[24B 1mm/s]', self.window.feedback_status.text())
        self.assertIn('+4.0 mm/s', self.window.feedback_status.text())

    def test_gui_feedback_status_shows_partial_wheel_degradation_when_motor_d_stale(self):
        raw_e2 = bytearray(dynamic_frame(velocity_raws=(50, 50, -50, 0)))
        # Clear Motor D (target index 3) fresh mask at offset 15 + 3 * 58 + 3
        struct.pack_into('<H', raw_e2, 15 + 3 * 58 + 3, 0)
        e2_no_d = finish(raw_e2)
        self.session.receive(standard_frame(0) + e2_no_d)
        self.window.on_update(self.session.snapshot())
        txt = self.window.feedback_status.text()
        self.assertIn('SDO 余轮降级(缺D轮)', txt)
        self.assertIn('+4.91 mm/s', txt)


if __name__ == '__main__':
    unittest.main()
