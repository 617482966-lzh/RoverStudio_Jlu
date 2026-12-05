"""Offline tests: no serial port, motor command or hardware dependency."""

import struct
import unittest

from can_motor_feedback import (
    MOTOR_FRAME_HEADER,
    MOTOR_FRAME_SIZE,
    MOTOR_ORDER,
    MotorFeedbackParser,
    decode_motor_feedback,
)


def checksum(data):
    result = 0
    for byte in data:
        result ^= byte
    return result


def motor_frame(received=15, fresh=15, positions=None, velocities=None, speeds=None):
    positions = positions if positions is not None else [100, -200, 300, -400]
    velocities = velocities if velocities is not None else [600, -600, 123, -321]
    speeds = speeds if speeds is not None else [100, -200, 300, -400]
    body = bytearray(MOTOR_FRAME_HEADER + bytes((received, fresh)))
    for (_, node), position, velocity in zip(MOTOR_ORDER, positions, velocities):
        body.extend(struct.pack("<Bii", node, position, velocity))
    body.extend(struct.pack(">4h", *speeds))
    return bytes(body + bytes((checksum(body), 0x7F)))


def standard_frame(payload=None):
    payload = payload if payload is not None else bytes(21)
    if len(payload) != 21:
        raise ValueError("standard payload must be 21 bytes")
    body = b"\x7b" + payload
    return body + bytes((checksum(body), 0x7D))


def recalculate(frame):
    frame = bytearray(frame)
    frame[50] = checksum(frame[:50])
    return bytes(frame)


class MotorFeedbackDecodeTests(unittest.TestCase):
    def test_decode_all_four_nodes_in_chassis_order(self):
        result = decode_motor_feedback(motor_frame())
        self.assertEqual(result["version"], 1)
        self.assertEqual(result["received_mask"], 15)
        self.assertEqual(result["fresh_mask"], 15)
        self.assertEqual([m["name"] for m in result["motors"]], list("ABCD"))
        self.assertEqual([m["node_id"] for m in result["motors"]], [1, 3, 2, 4])
        self.assertEqual([m["position"] for m in result["motors"]], [100, -200, 300, -400])
        self.assertEqual([m["velocity_raw"] for m in result["motors"]], [600, -600, 123, -321])

    def test_signed_little_endian_can_values_and_big_endian_wheel_speeds(self):
        result = decode_motor_feedback(motor_frame(
            positions=[0x12345678, -0x1234567, -2147483648, 2147483647],
            velocities=[-600, 0x01234567, -2147483648, 2147483647],
            speeds=[32767, -32768, -1, 1],
        ))
        motors = result["motors"]
        self.assertEqual([m["position"] for m in motors], [0x12345678, -0x1234567, -2147483648, 2147483647])
        self.assertEqual([m["velocity_raw"] for m in motors], [-600, 0x01234567, -2147483648, 2147483647])
        self.assertEqual([m["wheel_speed_mm_s"] for m in motors], [32767, -32768, -1, 1])
        self.assertEqual([m["wheel_speed_m_s"] for m in motors], [32.767, -32.768, -.001, .001])

    def test_stale_samples_keep_raw_values_but_expose_zero_current_speed(self):
        motors = decode_motor_feedback(motor_frame(fresh=5))["motors"]
        self.assertEqual([m["fresh"] for m in motors], [True, False, True, False])
        self.assertTrue(all(m["received"] for m in motors))
        self.assertEqual(motors[1]["position"], -200)
        self.assertEqual(motors[1]["velocity_raw"], -600)
        self.assertEqual([m["wheel_speed_m_s"] for m in motors], [.1, 0, .3, 0])

    def test_missing_samples_expose_zero_speed(self):
        motors = decode_motor_feedback(motor_frame(received=10, fresh=10))["motors"]
        self.assertEqual([m["received"] for m in motors], [False, True, False, True])
        self.assertEqual([m["fresh"] for m in motors], [False, True, False, True])
        self.assertEqual([m["wheel_speed_mm_s"] for m in motors], [0, -200, 0, -400])

    def test_fresh_mask_must_be_a_subset_of_received(self):
        with self.assertRaisesRegex(ValueError, "subset"):
            decode_motor_feedback(motor_frame(received=10, fresh=15))

    def test_masks_reject_reserved_high_bits(self):
        for received, fresh in ((0x1F, 15), (15, 0x1F), (0xFF, 0xFF)):
            with self.subTest(received=received, fresh=fresh), self.assertRaisesRegex(ValueError, "reserved"):
                decode_motor_feedback(motor_frame(received=received, fresh=fresh))

    def test_masks_are_sample_flags_not_motor_statuswords(self):
        result = decode_motor_feedback(motor_frame(received=1, fresh=1))
        self.assertEqual(result["received_mask"], 1)
        self.assertNotIn("statusword", result)
        self.assertNotIn("statusword", result["motors"][0])

    def test_zero_input_is_a_valid_frame(self):
        result = decode_motor_feedback(motor_frame(0, 0, [0]*4, [0]*4, [0]*4))
        self.assertTrue(all(not m["received"] and not m["fresh"] for m in result["motors"]))
        self.assertTrue(all(m["wheel_speed_m_s"] == 0 for m in result["motors"]))

    def test_decoder_accepts_binary_buffer_types(self):
        frame = motor_frame()
        self.assertEqual(decode_motor_feedback(bytearray(frame)), decode_motor_feedback(memoryview(frame)))

    def test_decoder_rejects_nonbinary_input(self):
        for value in ("text", 52, None, [0]*52):
            with self.subTest(value=value), self.assertRaises(TypeError):
                decode_motor_feedback(value)

    def test_decoder_rejects_wrong_frame_size(self):
        frame = motor_frame()
        for value in (b"", frame[:-1], frame + b"\0"):
            with self.subTest(length=len(value)), self.assertRaises(ValueError):
                decode_motor_feedback(value)

    def test_decoder_rejects_magic_version_and_length_changes(self):
        for index in range(4):
            altered = bytearray(motor_frame())
            altered[index] ^= 1
            with self.subTest(index=index), self.assertRaises(ValueError):
                decode_motor_feedback(recalculate(altered))

    def test_decoder_rejects_bad_tail(self):
        frame = bytearray(motor_frame())
        frame[51] = 0
        with self.assertRaisesRegex(ValueError, "tail"):
            decode_motor_feedback(frame)

    def test_decoder_rejects_bad_checksum(self):
        frame = bytearray(motor_frame())
        frame[20] ^= 1
        with self.assertRaisesRegex(ValueError, "checksum"):
            decode_motor_feedback(frame)

    def test_decoder_rejects_duplicate_node_ids(self):
        frame = bytearray(motor_frame())
        frame[6] = 4
        with self.assertRaisesRegex(ValueError, "node IDs"):
            decode_motor_feedback(recalculate(frame))

    def test_decoder_accepts_other_unique_node_ids_in_chassis_order(self):
        frame = bytearray(motor_frame())
        for offset, node in zip((6, 15, 24, 33), (127, 8, 9, 10)):
            frame[offset] = node
        motors = decode_motor_feedback(recalculate(frame))["motors"]
        self.assertEqual([m["node_id"] for m in motors], [127, 8, 9, 10])
        self.assertEqual([m["name"] for m in motors], list("ABCD"))

    def test_decoder_rejects_out_of_range_node_ids(self):
        for node in (0, 128, 255):
            frame = bytearray(motor_frame())
            frame[6] = node
            with self.subTest(node=node), self.assertRaisesRegex(ValueError, "node IDs"):
                decode_motor_feedback(recalculate(frame))


class MotorFeedbackStreamTests(unittest.TestCase):
    def test_concatenated_motor_frames(self):
        parser = MotorFeedbackParser()
        self.assertEqual(len(parser.feed(motor_frame()*3)), 3)
        self.assertEqual(parser.buffered_bytes, 0)

    def test_every_possible_two_chunk_split(self):
        frame = motor_frame()
        expected = decode_motor_feedback(frame)
        for split in range(1, len(frame)):
            with self.subTest(split=split):
                parser = MotorFeedbackParser()
                self.assertEqual(parser.feed(frame[:split]), [])
                self.assertEqual(parser.feed(frame[split:]), [expected])

    def test_byte_at_a_time(self):
        parser = MotorFeedbackParser()
        results = []
        for byte in motor_frame():
            results.extend(parser.feed(bytes((byte,))))
        self.assertEqual(results, [decode_motor_feedback(motor_frame())])

    def test_interleaved_standard_frames_are_skipped_whole(self):
        payload = (MOTOR_FRAME_HEADER + b"\x7b\x7d\x7e\xe1")*2 + b"\x7b\x7e\xe1\x01\x34"
        self.assertEqual(len(payload), 21)
        standard = standard_frame(payload)
        motor = motor_frame()
        parser = MotorFeedbackParser()
        self.assertEqual(parser.feed(standard[:8]), [])
        self.assertEqual(parser.feed(standard[8:] + motor + standard + motor),
                         [decode_motor_feedback(motor)]*2)

    def test_motor_payload_may_contain_standard_and_extension_magic(self):
        frame = motor_frame(positions=[0x3401E17E, 0x7B7D7E7F, -1, 2])
        parser = MotorFeedbackParser()
        self.assertEqual(parser.feed(frame + standard_frame() + frame),
                         [decode_motor_feedback(frame)]*2)

    def test_garbage_and_corrupt_extension_resynchronize(self):
        bad = bytearray(motor_frame())
        bad[40] ^= 1
        parser = MotorFeedbackParser()
        frame = motor_frame()
        data = b"noise\x7e\x00\x7bgarbage" + bytes(bad) + b"junk" + frame
        self.assertEqual(parser.feed(data), [decode_motor_feedback(frame)])

    def test_corrupt_standard_frame_does_not_hide_following_extension(self):
        bad = bytearray(standard_frame())
        bad[22] ^= 1
        parser = MotorFeedbackParser()
        self.assertEqual(len(parser.feed(bad + motor_frame())), 1)

    def test_bad_node_mapping_recovers_at_next_frame(self):
        bad = bytearray(motor_frame())
        bad[15] = 0
        parser = MotorFeedbackParser()
        self.assertEqual(len(parser.feed(recalculate(bad) + motor_frame())), 1)

    def test_incomplete_magic_prefix_is_retained(self):
        frame = motor_frame()
        for size in (1, 2, 3):
            with self.subTest(size=size):
                parser = MotorFeedbackParser()
                self.assertEqual(parser.feed(b"junk" + frame[:size]), [])
                self.assertEqual(parser.buffered_bytes, size)
                self.assertEqual(parser.feed(frame[size:]), [decode_motor_feedback(frame)])

    def test_small_buffer_handles_large_input_without_losing_frames(self):
        parser = MotorFeedbackParser(max_buffer_bytes=MOTOR_FRAME_SIZE)
        frame = motor_frame()
        data = b"garbage"*10000 + (standard_frame() + frame)*100
        self.assertEqual(len(parser.feed(data)), 100)
        self.assertLessEqual(parser.buffered_bytes, MOTOR_FRAME_SIZE)

    def test_bounded_garbage_buffer_and_recovery(self):
        parser = MotorFeedbackParser(max_buffer_bytes=64)
        self.assertEqual(parser.feed(b"\x7e"*10000), [])
        self.assertEqual(parser.buffered_bytes, 1)
        self.assertEqual(len(parser.feed(motor_frame())), 1)

    def test_standard_only_input_produces_no_motor_results(self):
        parser = MotorFeedbackParser()
        self.assertEqual(parser.feed(standard_frame()*100), [])
        self.assertEqual(parser.buffered_bytes, 0)

    def test_empty_input_and_binary_chunk_types(self):
        parser = MotorFeedbackParser()
        self.assertEqual(parser.feed(b""), [])
        frame = motor_frame()
        self.assertEqual(parser.feed(memoryview(frame[:20])), [])
        self.assertEqual(parser.feed(bytearray(frame[20:])), [decode_motor_feedback(frame)])

    def test_invalid_buffer_limit(self):
        for limit in (0, 51, 1.5, "52"):
            with self.subTest(limit=limit), self.assertRaises(ValueError):
                MotorFeedbackParser(limit)


if __name__ == "__main__":
    unittest.main()
