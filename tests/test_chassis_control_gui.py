"""Qt/worker integration checks. All serial devices are fakes."""
import os
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')

import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from PySide6.QtCore import QEvent, Qt
from PySide6.QtGui import QKeyEvent
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication

from chassis_control_gui import ControlWindow, SerialWorker
from chassis_diagnostic import encode_command


class FakeSerial:
    def __init__(self, *args, **kwargs):
        self.is_open = False
        self.frames = []
        self.port = None
        self.receive_bytes = bytearray()
        self.read_calls = 0

    @property
    def in_waiting(self):
        return len(self.receive_bytes)

    def read(self, size):
        self.read_calls += 1
        data = bytes(self.receive_bytes[:size])
        del self.receive_bytes[:size]
        return data

    def open(self):
        self.is_open = True

    def close(self):
        self.is_open = False

    def write(self, frame):
        self.frames.append(frame)
        return len(frame)


class GuiTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.ports = patch('chassis_control_gui.comports', return_value=[
            SimpleNamespace(device='COM_TEST', description='Fake chassis', vid=0x1A86, pid=0x55D4)])
        self.ports.start()
        self.window = ControlWindow()

    def tearDown(self):
        if self.window.worker is not None:
            self.window.disconnect_port()
            self.pump_until(lambda: self.window.worker is None)
        self.window.close()
        self.app.processEvents()
        self.ports.stop()

    def pump_until(self, predicate, timeout=2):
        deadline = time.monotonic() + timeout
        while not predicate() and time.monotonic() < deadline:
            self.app.processEvents()
            QTest.qWait(10)
        self.assertTrue(predicate())

    def attach_idle_worker(self):
        self.window.worker = SerialWorker('COM_TEST', self.window)
        self.window.worker.session.set_enabled(True)
        self.window.set_controls(True)
        return self.window.worker.session

    def detach_idle_worker(self):
        self.window.worker.deleteLater()
        self.window.worker = None

    def test_window_starts_without_serial_access(self):
        with patch('chassis_control_gui.serial.Serial') as factory:
            self.window.show()
            self.app.processEvents()
            factory.assert_not_called()
        self.assertTrue(all(not b.isEnabled() for b in self.window.buttons))

    def test_button_release_focus_loss_and_stop_keys_revoke_motion(self):
        session = self.attach_idle_worker()
        button = self.window.buttons[0]
        for action in ('release', 'focus', 'space', 'escape'):
            self.window.start_motion(button, 1, 0)
            self.assertTrue(session.snapshot()['moving'])
            if action == 'release':
                self.window.release_motion()
            elif action == 'focus':
                self.window.eventFilter(self.window, QEvent(QEvent.Type.WindowDeactivate))
            else:
                key = Qt.Key.Key_Space if action == 'space' else Qt.Key.Key_Escape
                self.window.eventFilter(self.window,
                                        QKeyEvent(QEvent.Type.KeyPress, key, Qt.KeyboardModifier.NoModifier))
            self.assertFalse(session.snapshot()['moving'])
            self.assertIsNone(self.window.active_button)
        self.detach_idle_worker()

    def test_direction_control_and_tx_display_work_without_feedback(self):
        session = self.attach_idle_worker()
        link = FakeSerial()
        self.window.start_motion(self.window.buttons[0], 1, 0)
        session.tick(link)
        self.window.on_update(session.snapshot())
        self.assertTrue(session.snapshot()['moving'])
        self.assertEqual(link.frames, [encode_command(.01)])
        self.assertIn('TX 1 帧 / 11 B', self.window.counters.text())
        self.assertIn(encode_command(.01).hex(' ').upper(), self.window.tx_hex.text())
        self.detach_idle_worker()

    def test_connection_enables_directions_without_waiting_for_rx(self):
        link = FakeSerial()
        with patch('chassis_control_gui.serial.Serial', return_value=link):
            self.window.toggle_connection()
            self.pump_until(lambda: self.window.buttons[0].isEnabled())
            self.assertTrue(all(b.isEnabled() for b in self.window.buttons))
            self.window.start_motion(self.window.buttons[0], 1, 0)
            self.pump_until(lambda: bool(link.frames))
            self.assertEqual(link.frames[0], encode_command(.01))
            self.window.disconnect_port()
            self.pump_until(lambda: self.window.worker is None)
        self.assertEqual(link.frames[-10:], [encode_command()] * 10)
        self.assertEqual(self.window.worker_error, '')

    def test_connect_does_not_send_motion_and_close_sends_zero_before_exit(self):
        link = FakeSerial()
        with patch('chassis_control_gui.serial.Serial', return_value=link):
            self.window.toggle_connection()
            self.pump_until(lambda: self.window.buttons[0].isEnabled())
            QTest.qWait(100)
            self.assertEqual(link.frames, [])
            self.window.close()
            self.pump_until(lambda: self.window.worker is None)
        self.assertEqual(link.frames, [encode_command()] * 10)
        self.assertFalse(link.is_open)

    def test_open_failure_and_reconnect_do_not_restore_motion(self):
        link = FakeSerial()
        link.open = lambda: (_ for _ in ()).throw(PermissionError('Access denied'))
        with patch('chassis_control_gui.serial.Serial', return_value=link):
            self.window.toggle_connection()
            self.pump_until(lambda: self.window.worker is None)
        self.assertIn('Access denied', self.window.connection_status.text())
        self.assertEqual(link.frames, [])
        good = FakeSerial()
        with patch('chassis_control_gui.serial.Serial', return_value=good):
            self.window.toggle_connection()
            self.pump_until(lambda: self.window.buttons[0].isEnabled())
            self.assertFalse(self.window.worker.session.snapshot()['moving'])
            self.assertEqual(good.frames, [])
            self.window.disconnect_port()
            self.pump_until(lambda: self.window.worker is None)

    def test_worker_write_failure_attempts_zero_and_exits(self):
        link = FakeSerial()
        attempts = []

        def fail_motion(frame):
            attempts.append(frame)
            if frame != encode_command():
                raise OSError('unplugged')
            return len(frame)

        link.write = fail_motion
        worker = SerialWorker('COM_TEST')
        worker.session.set_enabled(True)
        worker.session.start(.01, 0, 3)
        with patch('chassis_control_gui.serial.Serial', return_value=link):
            worker.start()
            self.assertTrue(worker.wait(2000))
        self.assertEqual(attempts, [encode_command(.01)] + [encode_command()] * 10)
        self.assertFalse(link.is_open)
        self.assertFalse(worker.session.snapshot()['moving'])

    def test_real_mouse_hold_renews_lease_and_release_sends_only_stop(self):
        link = FakeSerial()
        self.window.show()
        self.window.activateWindow()
        with patch('chassis_control_gui.serial.Serial', return_value=link):
            self.window.toggle_connection()
            self.pump_until(lambda: self.window.buttons[0].isEnabled())
            self.app.processEvents()
            button = self.window.buttons[0]
            QTest.mousePress(button, Qt.MouseButton.LeftButton)
            QTest.qWait(350)
            self.assertTrue(self.window.worker.session.snapshot()['moving'])
            self.assertGreaterEqual(link.frames.count(encode_command(.01)), 2)
            QTest.mouseRelease(button, Qt.MouseButton.LeftButton)
            boundary = len(link.frames)
            QTest.qWait(150)
            self.assertFalse(self.window.worker.session.snapshot()['moving'])
            self.assertTrue(link.frames[boundary:])
            self.assertTrue(all(f == encode_command() for f in link.frames[boundary:]))
            self.window.disconnect_port()
            self.pump_until(lambda: self.window.worker is None)


if __name__ == '__main__':
    unittest.main()
