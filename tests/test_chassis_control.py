import struct
import unittest

from chassis_control import ControlSession, LEASE_SECONDS, PERIOD, STOP_FRAMES
from chassis_diagnostic import encode_command, xor_checksum


class Clock:
    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now

    def advance(self, seconds=PERIOD):
        self.now += seconds + 1e-8


class Link:
    def __init__(self):
        self.frames = []

    def write(self, data):
        self.frames.append(data)
        return len(data)


class SessionTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.session = ControlSession(self.clock)
        self.link = Link()

    def test_open_and_enable_do_not_transmit_or_move(self):
        self.assertFalse(self.session.start(.01, 0, 3))
        self.session.tick(self.link)
        self.session.set_enabled(True)
        self.session.tick(self.link)
        self.assertEqual(self.link.frames, [])

    def test_directions_match_handoff_reference_frames(self):
        self.session.set_enabled(True)
        for vx, wz, expected in (
            (.1, 0, '7B 00 00 00 64 00 00 00 00 1F 7D'),
            (-.1, 0, '7B 00 00 FF 9C 00 00 00 00 18 7D'),
            (0, .1, '7B 00 00 00 00 00 00 00 64 1F 7D'),
            (0, -.1, '7B 00 00 00 00 00 00 FF 9C 18 7D'),
        ):
            self.session.start(vx, wz, 3)
            self.session.tick(self.link)
            self.assertEqual(self.link.frames[-1], bytes.fromhex(expected))

    def test_frames_are_periodic_then_release_sends_only_zero(self):
        self.session.set_enabled(True)
        self.session.start(.01, 0, 3)
        for _ in range(5):
            self.session.heartbeat()
            self.session.tick(self.link)
            self.session.tick(self.link)
            self.clock.advance()
        self.assertEqual(self.link.frames, [encode_command(.01)] * 5)
        self.session.stop('release')
        for _ in range(STOP_FRAMES + 5):
            self.session.tick(self.link)
            self.clock.advance()
        self.assertEqual(self.link.frames[5:], [encode_command()] * STOP_FRAMES)

    def test_late_ui_heartbeat_never_revives_expired_command(self):
        self.session.set_enabled(True)
        self.session.start(.01, 0, 3)
        self.session.tick(self.link)
        self.clock.advance(LEASE_SECONDS)
        self.session.heartbeat()
        self.session.tick(self.link)
        self.assertEqual(self.link.frames, [encode_command(.01), encode_command()])
        self.assertFalse(self.session.snapshot()['moving'])

    def test_worker_expires_motion_even_if_ui_never_runs_again(self):
        self.session.set_enabled(True)
        self.session.start(.01, 0, 3)
        self.clock.advance(LEASE_SECONDS)
        self.session.tick(self.link)
        self.assertEqual(self.link.frames, [encode_command()])

    def test_duration_is_independent_of_continued_heartbeat(self):
        self.session.set_enabled(True)
        self.session.start(.01, 0, .5)
        for _ in range(20):
            self.session.heartbeat()
            self.session.tick(self.link)
            self.clock.advance()
        self.assertEqual(self.link.frames[:10], [encode_command(.01)] * 10)
        self.assertEqual(self.link.frames[10:], [encode_command()] * 10)
        self.assertFalse(self.session.snapshot()['moving'])

    def test_disable_and_shutdown_cancel_and_require_new_press(self):
        self.session.set_enabled(True)
        self.session.start(.01, 0, 3)
        self.session.set_enabled(False)
        self.session.tick(self.link)
        self.session.set_enabled(True)
        self.session.tick(self.link)
        self.assertFalse(self.session.snapshot()['moving'])
        self.session.shutdown()
        self.session.set_enabled(True)
        self.assertFalse(self.session.start(.01, 0, 3))
        self.assertTrue(all(f == encode_command() for f in self.link.frames))

    def test_latest_target_replaces_previous_without_replay(self):
        self.session.set_enabled(True)
        self.session.start(.01, 0, 3)
        self.session.start(-.01, 0, 3)
        self.session.tick(self.link)
        self.session.stop()
        self.session.tick(self.link)
        self.assertEqual(self.link.frames, [encode_command(-.01), encode_command()])

    def test_bad_parameters_cannot_send(self):
        self.session.set_enabled(True)
        for values in ((.101, 0, 3), (0, .101, 3), (.01, 0, 0), (.01, 0, 10.1),
                       (float('nan'), 0, 3), (.01, float('inf'), 3), (.0001, 0, 3)):
            with self.subTest(values=values), self.assertRaises(ValueError):
                self.session.start(*values)
        self.session.tick(self.link)
        self.assertEqual(self.link.frames, [])

    def test_short_write_is_detected(self):
        self.session.set_enabled(True)
        self.session.start(.01, 0, 3)
        self.link.write = lambda frame: 5
        with self.assertRaises(OSError):
            self.session.tick(self.link)

    def test_error_path_retries_stop_without_any_motion(self):
        calls = []
        self.session.set_enabled(True)
        self.session.start(.01, 0, 3)

        def write(frame):
            calls.append(frame)
            if len(calls) <= 2:
                raise OSError('unplugged')
            return len(frame)

        self.link.write = write
        errors = self.session.best_effort_stop(self.link, sleep=lambda seconds: None)
        self.assertEqual(calls, [encode_command()] * STOP_FRAMES)
        self.assertEqual(len(errors), 2)
        self.assertFalse(self.session.snapshot()['moving'])

    def test_zero_stream_split_feedback_and_stale_age(self):
        self.session.receive(bytes(24))
        state = self.session.snapshot()
        self.assertEqual(state['rx_bytes'], state['rx_zero_bytes'])
        self.assertEqual(state['valid_frames'], 0)
        body = bytes((0x7B, 1)) + struct.pack('>10h', -10, 0, 50, 0, 0, 0, 0, 0, 0, 24500)
        frame = body + bytes((xor_checksum(body), 0x7D))
        self.session.receive(frame[:10])
        self.session.receive(frame[10:])
        state = self.session.snapshot()
        self.assertEqual(state['valid_frames'], 1)
        self.assertEqual(state['telemetry']['vx_m_s'], -.01)
        self.assertEqual(state['telemetry']['voltage_v'], 24.5)
        self.clock.advance(1)
        self.assertGreater(self.session.snapshot()['valid_age'], .5)


if __name__ == '__main__':
    unittest.main()
