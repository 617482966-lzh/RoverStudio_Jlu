import unittest
from unittest.mock import patch

import serial

from chassis_diagnostic import encode_command
from chassis_motion_test import run_motion_test, verified_chassis_port


class Clock:
    def __init__(self):
        self.now = 0

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class MotionTests(unittest.TestCase):
    def run_mock(self, customize=None, stop_only=False, distance_m=.005):
        clock = Clock()
        with patch('serial.Serial') as factory, \
                patch('chassis_motion_test.time.monotonic', clock.monotonic), \
                patch('chassis_motion_test.time.sleep', clock.sleep), \
                patch('chassis_motion_test.windows_execution_context', return_value={}):
            link = factory.return_value
            link.in_waiting = 24
            link.read.return_value = bytes(24)
            link.write.return_value = 11
            if customize:
                customize(link)
            result = run_motion_test('COM9', stop_only, distance_m)
            calls = [call.args[0] for call in link.write.call_args_list]
            link.close.assert_called_once()
        return result, calls

    def test_fixed_small_pulse_has_zero_commands_before_and_after(self):
        result, calls = self.run_mock()
        self.assertEqual(calls[:5], [encode_command()] * 5)
        self.assertEqual(calls[-20:], [encode_command()] * 20)
        motion = [frame for frame in calls if frame != encode_command()]
        self.assertEqual(motion, [encode_command(.01)] * 10)
        self.assertLessEqual(result['motion_command_phase_seconds'], .500001)
        self.assertFalse(result['motion_verified'])
        self.assertFalse(result['stop_verified'])

    def test_twenty_centimetres_keeps_speed_and_stops_after_twenty_seconds(self):
        result, calls = self.run_mock(distance_m=.20)
        self.assertEqual(calls[:5], [encode_command()] * 5)
        self.assertEqual(calls[-20:], [encode_command()] * 20)
        motion = [frame for frame in calls if frame != encode_command()]
        self.assertEqual(motion, [encode_command(.01)] * 400)
        self.assertEqual(result['nominal_displacement_mm'], 200)
        self.assertEqual(result['requested_motion_seconds'], 20)
        self.assertLessEqual(result['motion_command_phase_seconds'], 20.000001)
        self.assertFalse(result['motion_verified'])

    def test_invalid_or_excess_distance_never_opens_port(self):
        for distance in (0, -.20, .201, float('nan'), float('inf')):
            with patch('serial.Serial') as factory:
                with self.assertRaises(ValueError):
                    run_motion_test('COM9', distance_m=distance)
                factory.assert_not_called()

    def test_interrupt_during_long_test_sends_zero_and_does_not_resume_motion(self):
        motion_attempts = []

        def configure(link):
            def write(frame):
                if frame != encode_command():
                    motion_attempts.append(frame)
                    if len(motion_attempts) == 50:
                        raise KeyboardInterrupt()
                return len(frame)
            link.write.side_effect = write

        result, calls = self.run_mock(configure, distance_m=.20)
        self.assertEqual(result['motion_frames_written'], 49)
        self.assertEqual(calls[-20:], [encode_command()] * 20)
        self.assertEqual(len(motion_attempts), 50)
        self.assertEqual(result['status'], 'interrupted_attempting_stop')

    def test_no_receive_activity_skips_motion_and_still_stops(self):
        result, calls = self.run_mock(lambda link: setattr(link, 'in_waiting', 0))
        self.assertEqual(result['motion_frames_written'], 0)
        self.assertTrue(all(frame == encode_command() for frame in calls))
        self.assertEqual(result['stop_frames_written'], 25)

    def test_open_failure_never_writes(self):
        def failure(link):
            link.open.side_effect = serial.SerialException('Access denied')
        result, calls = self.run_mock(failure)
        self.assertEqual(calls, [])
        self.assertFalse(result['port_opened'])

    def test_motion_write_failure_and_interrupt_still_attempt_stop(self):
        for failure in (serial.SerialException('Disconnected'), KeyboardInterrupt()):
            def configure(link):
                def write(frame):
                    if frame != encode_command():
                        raise failure
                    return len(frame)
                link.write.side_effect = write
            result, calls = self.run_mock(configure)
            self.assertEqual(calls[-20:], [encode_command()] * 20)
            self.assertEqual(result['stop_frames_written'], 25)
            self.assertEqual(result['motion_frames_written'], 0)

    def test_stop_failures_are_reported_and_retried(self):
        def configure(link):
            link.write.side_effect = serial.SerialException('Disconnected')
        result, calls = self.run_mock(configure, stop_only=True)
        self.assertEqual(len(calls), 20)
        self.assertEqual(len(result['stop_errors']), 20)
        self.assertEqual(result['status'], 'stop_write_error_use_hardware_cutoff')

    def test_stop_only_never_writes_nonzero(self):
        result, calls = self.run_mock(stop_only=True)
        self.assertEqual(calls, [encode_command()] * 20)
        self.assertEqual(result['motion_frames_written'], 0)

    def test_wrong_device_or_duplicate_port_is_rejected(self):
        devices = {'duplicate_com_names': [], 'ports': [
            {'port': 'COM9', 'vid': 0x1A86, 'pid': 0x55D4,
             'serial_number': '5A37020565'}]}
        self.assertEqual(verified_chassis_port(devices, 'COM9'), 'COM9')
        devices['ports'][0]['serial_number'] = 'different-device'
        with self.assertRaises(ValueError):
            verified_chassis_port(devices, 'COM9')
        devices['duplicate_com_names'] = ['COM9']
        with self.assertRaises(ValueError):
            verified_chassis_port(devices, 'COM9')


if __name__ == '__main__':
    unittest.main()
