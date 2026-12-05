"""Offline checks of SDO wire values, validation and mixed-stream recovery."""
import struct
import unittest

from can_sdo_feedback import (OBJECTS, SdoFeedbackParser, crc16_ccitt,
                              decode_sdo_feedback)


def finalize(frame):
    struct.pack_into("<H", frame, len(frame) - 3, crc16_ccitt(frame[:-3]))
    frame[-1] = 0x7F
    return bytes(frame)


def dynamic(valid=0xFFF, fresh=0xFFF, unsupported=0):
    frame = bytearray(250)
    frame[:5] = b"\x7e\xe2\x01\xfa\x00"
    struct.pack_into("<II", frame, 5, 123, 456)
    frame[13:15] = bytes((12, 4))
    raw = (-2147483648, -600, 2000, 0x437, 0, 3924, 25, -32768, 3, -1, -1000, 12345)
    for target, node in enumerate((1, 3, 2, 4)):
        offset = 15 + 58 * target
        struct.pack_into("<BHHH", frame, offset, node, valid, fresh, unsupported)
        widths = sum((OBJECTS[i]["width"] - 1) << (i * 2) for i in range(12))
        frame[offset + 7:offset + 10] = widths.to_bytes(3, "little")
        for field, value in enumerate(raw):
            struct.pack_into("<I", frame, offset + 10 + field * 4, value & 0xFFFFFFFF)
    return finalize(frame)


def object_frame(field=2, flags=3, width=None, raw=2000, age=100, abort=0):
    frame = bytearray(82)
    frame[:5] = b"\x7e\xe3\x01\x52\x00"
    struct.pack_into("<II", frame, 5, 124, 457)
    meta = OBJECTS[field]
    struct.pack_into("<BHB BB", frame, 13, field, meta["index"], meta["subindex"], int(meta["is_signed"]), 4)
    for target, node in enumerate((1, 3, 2, 4)):
        struct.pack_into("<BBBIII", frame, 19 + 15 * target, node, flags,
                         meta["width"] if width is None else width, raw & 0xFFFFFFFF, age, abort)
    return finalize(frame)


def legacy_frame():
    frame = bytearray(24)
    frame[0] = 0x7B
    frame[2:6] = b"\x7e\xe2\x01\xfa"
    checksum = 0
    for byte in frame[:22]:
        checksum ^= byte
    frame[22:] = bytes((checksum, 0x7D))
    return bytes(frame)


def e1_frame():
    frame = bytearray(52)
    frame[:4] = b"\x7e\xe1\x01\x34"
    frame[6:30] = legacy_frame()
    checksum = 0
    for byte in frame[:50]:
        checksum ^= byte
    frame[50:] = bytes((checksum, 0x7F))
    return bytes(frame)


class SdoDecodeTests(unittest.TestCase):
    def test_crc_standard_vector(self):
        self.assertEqual(crc16_ccitt(b"123456789"), 0x29B1)

    def test_catalog_identity(self):
        self.assertEqual(len(OBJECTS), 47)
        self.assertEqual(OBJECTS[3]["name"], "STATUS")

    def test_dynamic_layout_and_signed_units(self):
        result = decode_sdo_feedback(dynamic())
        self.assertEqual((result["type"], result["sequence"], result["tick_ms"]), ("sdo_dynamic", 123, 456))
        self.assertEqual([m["node_id"] for m in result["motors"]], [1, 3, 2, 4])
        fields = result["motors"][0]["fields"]
        self.assertEqual(fields["POSITION"]["raw"], -2147483648)
        self.assertEqual(fields["VELOCITY"]["raw"], -600)
        self.assertAlmostEqual(fields["VELOCITY"]["value"], -60)
        self.assertEqual(fields["CURRENT"]["value"], 1)
        self.assertEqual(fields["VOLTAGE"]["value"], 12)
        self.assertEqual(fields["PWM"]["value"], -100)
        self.assertEqual(fields["MODE"]["raw"], -1)

    def test_dynamic_missing_unsupported_and_stale(self):
        data = decode_sdo_feedback(dynamic(0xFFB, 0, 4))
        fields = data["motors"][0]["fields"]
        self.assertTrue(fields["CURRENT"]["unsupported"])
        self.assertFalse(fields["CURRENT"]["valid"])
        self.assertIsNone(fields["CURRENT"]["value"])
        self.assertEqual(fields["CURRENT"]["raw"], 2000)
        self.assertEqual(fields["VELOCITY"]["value"], -60)
        self.assertFalse(fields["VELOCITY"]["fresh"])

    def test_dynamic_actual_three_byte_width(self):
        frame = bytearray(dynamic())
        widths = int.from_bytes(frame[22:25], "little")
        frame[22:25] = ((widths & ~3) | 2).to_bytes(3, "little")
        struct.pack_into("<I", frame, 25, 0xFFFFF000)
        value = decode_sdo_feedback(finalize(frame))["motors"][0]["fields"]["POSITION"]
        self.assertEqual((value["width"], value["raw"]), (3, -4096))

    def test_dynamic_rejects_masks_and_dimensions(self):
        for offset, value in ((13, 11), (14, 3), (16, 0), (17, 0xF0), (20, 4)):
            with self.subTest(offset=offset, value=value):
                frame = bytearray(dynamic())
                frame[offset] = value
                with self.assertRaises(ValueError):
                    decode_sdo_feedback(finalize(frame))

    def test_dynamic_rejects_non_normalized_signed_field(self):
        frame = bytearray(dynamic())
        struct.pack_into("<I", frame, 29, 0xFDA8)
        with self.assertRaises(ValueError):
            decode_sdo_feedback(finalize(frame))

    def test_accepts_custom_unique_nodes(self):
        frame = bytearray(dynamic())
        for offset, node in zip((15, 73, 131, 189), (11, 12, 13, 14)):
            frame[offset] = node
        self.assertEqual([m["node_id"] for m in decode_sdo_feedback(finalize(frame))["motors"]], [11, 12, 13, 14])

    def test_rejects_invalid_duplicate_nodes(self):
        for node in (0, 128, 3):
            with self.subTest(node=node):
                frame = bytearray(dynamic())
                frame[15] = node
                with self.assertRaises(ValueError):
                    decode_sdo_feedback(finalize(frame))

    def test_object_metadata_value_and_age(self):
        result = decode_sdo_feedback(object_frame())
        self.assertEqual((result["type"], result["field_id"], result["index"], result["name"]), ("sdo_object", 2, 0x6078, "CURRENT"))
        motor = result["motors"][0]
        self.assertEqual((motor["name"], motor["field_name"], motor["value"], motor["age_ms"]), ("A", "CURRENT", 1, 100))

    def test_object_unknown_and_unsupported(self):
        motor = decode_sdo_feedback(object_frame(flags=0, width=0, age=0xFFFFFFFF))["motors"][0]
        self.assertIsNone(motor["age_ms"])
        self.assertIsNone(motor["value"])
        motor = decode_sdo_feedback(object_frame(flags=4, age=1500, abort=0x06020000))["motors"][0]
        self.assertEqual((motor["raw"], motor["abort_code"], motor["age_ms"]), (2000, 0x06020000, 1500))
        self.assertTrue(motor["unsupported"])

    def test_object_signed_and_actual_width(self):
        motor = decode_sdo_feedback(object_frame(field=1, width=4, raw=-600))["motors"][0]
        self.assertEqual((motor["raw"], motor["width"], motor["value"]), (-600, 4, -60))

    def test_object_rejects_identity_flags_and_width(self):
        for offset, value in ((13, 47), (14, 0), (16, 2), (17, 1), (18, 3), (20, 2), (20, 7), (20, 8), (21, 0), (21, 5)):
            with self.subTest(offset=offset, value=value):
                frame = bytearray(object_frame())
                frame[offset] = value
                with self.assertRaises(ValueError):
                    decode_sdo_feedback(finalize(frame))

    def test_crc_boundary_header_and_length_rejected(self):
        for source in (dynamic(), object_frame()):
            for offset in (0, 1, 2, 3, 10, len(source) - 3, len(source) - 1):
                with self.subTest(size=len(source), offset=offset):
                    frame = bytearray(source)
                    frame[offset] ^= 1
                    with self.assertRaises(ValueError):
                        decode_sdo_feedback(frame)
            with self.assertRaises(ValueError):
                decode_sdo_feedback(source[:-1])

    def test_binary_input_types(self):
        for cls in (bytes, bytearray, memoryview):
            self.assertEqual(decode_sdo_feedback(cls(dynamic()))["sequence"], 123)
        with self.assertRaises(TypeError):
            decode_sdo_feedback("text")


class SdoStreamTests(unittest.TestCase):
    def test_all_two_chunk_splits(self):
        source = dynamic() + object_frame()
        for split in range(len(source) + 1):
            with self.subTest(split=split):
                parser = SdoFeedbackParser()
                results = parser.feed(source[:split]) + parser.feed(source[split:])
                self.assertEqual([x["type"] for x in results], ["sdo_dynamic", "sdo_object"])
                self.assertEqual(parser.buffered_bytes, 0)

    def test_one_byte_chunks(self):
        parser = SdoFeedbackParser()
        decoded = []
        for byte in dynamic() + object_frame():
            decoded.extend(parser.feed(bytes((byte,))))
        self.assertEqual(len(decoded), 2)

    def test_legacy_and_e1_are_skipped_atomically(self):
        parser = SdoFeedbackParser()
        result = parser.feed(legacy_frame() + e1_frame() + dynamic() + legacy_frame() + object_frame())
        self.assertEqual(len(result), 2)
        self.assertEqual(parser.legacy_frames, [legacy_frame(), legacy_frame()])
        self.assertEqual(parser.feed(b""), [])
        self.assertEqual(parser.legacy_frames, [])

    def test_fake_legacy_inside_sdo_payload_is_not_reported(self):
        frame = bytearray(dynamic(valid=0, fresh=0))
        frame[25:49] = legacy_frame()
        parser = SdoFeedbackParser()
        self.assertEqual(len(parser.feed(finalize(frame))), 1)
        self.assertEqual(parser.legacy_frames, [])

    def test_corrupt_frames_and_noise_resynchronize(self):
        broken = bytearray(dynamic())
        broken[50] ^= 0x80
        parser = SdoFeedbackParser()
        result = parser.feed(b"garbage\x7e\xff" + broken + object_frame() + b"\x7e\xe2\x02" + dynamic())
        self.assertEqual([x["type"] for x in result], ["sdo_object", "sdo_dynamic"])

    def test_incomplete_headers_remain_buffered(self):
        for prefix in (b"\x7e", b"\x7e\xe2", b"\x7e\xe2\x01", b"\x7e\xe3\x01\x52"):
            with self.subTest(prefix=prefix):
                parser = SdoFeedbackParser()
                self.assertEqual(parser.feed(prefix), [])
                self.assertEqual(parser.buffered_bytes, len(prefix))

    def test_large_chunks_with_small_bounded_buffer(self):
        parser = SdoFeedbackParser(250)
        self.assertEqual(len(parser.feed((dynamic() + object_frame()) * 50)), 100)
        self.assertLessEqual(parser.buffered_bytes, 250)

    def test_invalid_limits_and_input(self):
        for value in (-1, 0, 249, "4096"):
            with self.subTest(value=value), self.assertRaises(ValueError):
                SdoFeedbackParser(value)
        with self.assertRaises(TypeError):
            SdoFeedbackParser().feed("bad")


if __name__ == "__main__":
    unittest.main()
