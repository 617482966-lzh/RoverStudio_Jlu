"""Offline checks of SDO wire values, validation and mixed-stream recovery."""
import math
import struct
import unittest

from can_sdo_feedback import (OBJECTS, COMPACT_MAX_FRAME_SIZE, SdoFeedbackParser,
                              _decode_rle8, compute_sdo_chassis_velocity,
                              crc16_ccitt, decode_compact_feedback,
                              decode_sdo_feedback, resolve_chassis_velocity)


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


def rle8_encode(data):
    """Independent fixture encoder; literal blocks stop before runs >=3."""
    result = bytearray()
    offset = 0
    while offset < len(data):
        count = 1
        while count < 130 and offset + count < len(data) and data[offset + count] == data[offset]:
            count += 1
        if count >= 3:
            result.extend((0x80 | (count - 3), data[offset]))
            offset += count
            continue
        start = offset
        offset += count
        while offset < len(data) and offset - start < 128:
            if offset + 2 < len(data) and data[offset] == data[offset + 1] == data[offset + 2]:
                break
            offset += 1
        literal = data[start:offset]
        result.append(len(literal) - 1)
        result.extend(literal)
    return bytes(result)


def compact_frame(original=None, codec=1, payload=None, raw_size=332):
    original = dynamic() + object_frame() if original is None else original
    if payload is None:
        payload = original if codec == 0 else rle8_encode(original)
    frame = bytearray(11 + len(payload))
    frame[:3] = b"\x7e\xe4\x01"
    struct.pack_into("<HBH", frame, 3, len(frame), codec, raw_size)
    frame[8:-3] = payload
    return finalize(frame)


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
        parser = SdoFeedbackParser(COMPACT_MAX_FRAME_SIZE)
        self.assertEqual(len(parser.feed((dynamic() + object_frame()) * 50)), 100)
        self.assertLessEqual(parser.buffered_bytes, COMPACT_MAX_FRAME_SIZE)

    def test_invalid_limits_and_input(self):
        for value in (-1, 0, 249, 250, 342, "4096"):
            with self.subTest(value=value), self.assertRaises(ValueError):
                SdoFeedbackParser(value)
        with self.assertRaises(TypeError):
            SdoFeedbackParser().feed("bad")


class SdoCompactDecodeTests(unittest.TestCase):
    def test_raw_envelope_roundtrip_and_size_metadata(self):
        original = dynamic() + object_frame()
        result = decode_compact_feedback(compact_frame(original, codec=0))
        self.assertEqual(result["type"], "sdo_compact")
        self.assertEqual((result["codec"], result["compressed_size"], result["uncompressed_size"], result["wire_size"]), (0, 332, 332, 343))
        self.assertEqual(result["frames"], [decode_sdo_feedback(original[:250]), decode_sdo_feedback(original[250:])])

    def test_rle_roundtrip_preserves_every_inner_value(self):
        original = dynamic() + object_frame(field=1, width=4, raw=-2147483648)
        frame = compact_frame(original)
        result = decode_compact_feedback(frame)
        self.assertEqual(result["codec"], 1)
        self.assertLess(result["wire_size"], COMPACT_MAX_FRAME_SIZE)
        self.assertEqual(result["frames"], [decode_sdo_feedback(original[:250]), decode_sdo_feedback(original[250:])])
        self.assertEqual(result["frames"][0]["motors"][0]["fields"]["POSITION"]["raw_bits"], 0x80000000)
        self.assertEqual(result["frames"][1]["motors"][0]["raw"], -2147483648)

    def test_rle_run_and_literal_control_extremes(self):
        # 128-byte literal, a 3-byte run, 130-byte run, then 71-byte literal.
        literal1 = bytes(range(128))
        literal2 = bytes(range(71))
        encoded = bytes((127,)) + literal1 + bytes((128, 0xA5, 255, 0xFF, 70)) + literal2
        expected = literal1 + b"\xa5" * 3 + b"\xff" * 130 + literal2
        self.assertEqual(len(expected), 332)
        self.assertEqual(_decode_rle8(encoded), expected)

    def test_rle_zero_and_ff_are_byte_exact(self):
        for value in (0, 0xFF):
            with self.subTest(value=value):
                original = bytes((value,)) * 332
                encoded = bytes((255, value, 255, value, 197, value))
                self.assertEqual(_decode_rle8(encoded), original)

    def test_rejects_truncated_literal_and_repeat_tokens(self):
        for payload in (b"\x00", b"\x7f" + b"x" * 127, b"\x80", b"\xff"):
            with self.subTest(payload=payload[:4]), self.assertRaises(ValueError):
                _decode_rle8(payload)

    def test_rejects_short_overlong_and_trailing_output(self):
        good = bytes((255, 0, 255, 0, 197, 0))
        for payload in (b"", b"\x80x", bytes((255, 0)) * 3, good + b"\x00x", good + b"\x80"):
            with self.subTest(length=len(payload)), self.assertRaises(ValueError):
                _decode_rle8(payload)

    def test_invalid_header_size_codec_crc_and_tail(self):
        source = compact_frame()
        for offset in (0, 1, 2, 3, 4, 5, 6, 7, 9, len(source) - 3, len(source) - 1):
            with self.subTest(offset=offset):
                broken = bytearray(source)
                broken[offset] ^= 1
                with self.assertRaises(ValueError):
                    decode_compact_feedback(broken)
        for frame in (source[:-1], b"\0" * 10, b"\0" * 344,
                      compact_frame(codec=2), compact_frame(raw_size=331),
                      compact_frame(codec=0, payload=b"x" * 331),
                      compact_frame(codec=1, payload=b"x" * 332)):
            with self.subTest(length=len(frame)), self.assertRaises(ValueError):
                decode_compact_feedback(frame)

    def test_valid_outer_crc_cannot_hide_malformed_rle(self):
        for payload in (b"\x80", b"\x80x", bytes((255, 0)) * 3):
            with self.subTest(payload=payload), self.assertRaises(ValueError):
                decode_compact_feedback(compact_frame(payload=payload))

    def test_inner_checksums_and_identity_are_still_validated(self):
        original = bytearray(dynamic() + object_frame())
        for offset in (50, 248, 250 + 13, 250 + 79):
            with self.subTest(offset=offset):
                changed = bytearray(original)
                changed[offset] ^= 1
                with self.assertRaises(ValueError):
                    decode_compact_feedback(compact_frame(changed, codec=0))
        with self.assertRaises(ValueError):
            decode_compact_feedback(compact_frame(object_frame() + dynamic(), codec=0))

    def test_compact_envelopes_cannot_be_nested(self):
        nested = compact_frame()
        self.assertLess(len(nested), 332)
        with self.assertRaises(ValueError):
            decode_compact_feedback(compact_frame(nested.ljust(332, b"\0"), codec=0))

    def test_custom_nodes_masks_widths_ages_aborts_preserved(self):
        dynamic_bytes = bytearray(dynamic(valid=0xFFB, fresh=0, unsupported=4))
        object_bytes = bytearray(object_frame(flags=4, raw=1234, age=0xFFFFFFFE, abort=0x06020000))
        for target, node in enumerate((11, 12, 13, 14)):
            dynamic_bytes[15 + 58 * target] = node
            object_bytes[19 + 15 * target] = node
        original = finalize(dynamic_bytes) + finalize(object_bytes)
        result = decode_compact_feedback(compact_frame(original))["frames"]
        self.assertEqual([m["node_id"] for m in result[0]["motors"]], [11, 12, 13, 14])
        self.assertEqual(result, [decode_sdo_feedback(original[:250]), decode_sdo_feedback(original[250:])])

    def test_compact_binary_input_types(self):
        for factory in (bytes, bytearray, memoryview):
            self.assertEqual(len(decode_compact_feedback(factory(compact_frame()))["frames"]), 2)
        with self.assertRaises(TypeError):
            decode_compact_feedback("not binary")


class SdoCompactStreamTests(unittest.TestCase):
    def test_every_two_chunk_split_raw_and_compressed(self):
        for codec in (0, 1):
            source = compact_frame(codec=codec)
            for split in range(len(source) + 1):
                with self.subTest(codec=codec, split=split):
                    parser = SdoFeedbackParser()
                    results = parser.feed(source[:split]) + parser.feed(source[split:])
                    self.assertEqual([x["type"] for x in results], ["sdo_dynamic", "sdo_object"])
                    self.assertEqual(parser.buffered_bytes, 0)

    def test_byte_at_a_time_and_backward_compatible_stream(self):
        parser = SdoFeedbackParser()
        source = legacy_frame() + e1_frame() + dynamic() + compact_frame() + object_frame()
        decoded, old = [], []
        for byte in source:
            decoded.extend(parser.feed(bytes((byte,))))
            old.extend(parser.legacy_frames)
        self.assertEqual([x["type"] for x in decoded], ["sdo_dynamic", "sdo_dynamic", "sdo_object", "sdo_object"])
        self.assertEqual(old, [legacy_frame()])

    def test_failed_envelope_drops_inner_frames_atomically(self):
        for codec in (0, 1):
            broken = bytearray(compact_frame(codec=codec))
            broken[-3] ^= 1
            parser = SdoFeedbackParser()
            results = parser.feed(broken + compact_frame())
            self.assertEqual([x["type"] for x in results], ["sdo_dynamic", "sdo_object"])

    def test_bad_inner_crc_never_reinterpreted_as_old_packets(self):
        changed = bytearray(dynamic() + object_frame())
        changed[247] ^= 1
        parser = SdoFeedbackParser()
        self.assertEqual(parser.feed(compact_frame(changed, codec=0)), [])
        self.assertEqual(parser.legacy_frames, [])
        self.assertEqual(len(parser.feed(dynamic())), 1)

    def test_fake_legacy_payload_is_not_extracted_from_e4(self):
        inner = bytearray(dynamic(valid=0, fresh=0))
        inner[25:49] = legacy_frame()
        parser = SdoFeedbackParser()
        self.assertEqual(len(parser.feed(compact_frame(finalize(inner) + object_frame()))), 2)
        self.assertEqual(parser.legacy_frames, [])

    def test_partial_e4_headers_remain_buffered(self):
        source = compact_frame()
        for size in range(1, 9):
            with self.subTest(size=size):
                parser = SdoFeedbackParser()
                self.assertEqual(parser.feed(source[:size]), [])
                self.assertEqual(parser.buffered_bytes, size)
                self.assertEqual(len(parser.feed(source[size:])), 2)

    def test_bounded_cache_large_mixed_chunk_and_noise_recovery(self):
        parser = SdoFeedbackParser(COMPACT_MAX_FRAME_SIZE)
        source = b"noise\x7e\xe4\x02" + (compact_frame(codec=0) + compact_frame()) * 25
        self.assertEqual(len(parser.feed(source)), 100)
        self.assertLessEqual(parser.buffered_bytes, COMPACT_MAX_FRAME_SIZE)


class SdoChassisVelocityTests(unittest.TestCase):
    @staticmethod
    def _rows(vel_rpm_by_name, *, valid=True, fresh=True, unsupported=False):
        rows = {}
        for name in ("A", "B", "C", "D"):
            if name not in vel_rpm_by_name:
                continue
            rows[name] = {
                "name": name,
                "fields": {
                    "VELOCITY": {
                        "value": vel_rpm_by_name[name],
                        "valid": valid,
                        "fresh": fresh,
                        "unsupported": unsupported,
                    }
                },
            }
        return rows

    def test_sdo_5rpm_and_1rpm_and_reverse_match_0_15m_kinematics(self):
        v5 = math.pi * 0.15 * 5.0 / (8.0 * 60.0)
        rows5 = self._rows({"A": 5.0, "B": 5.0, "C": -5.0, "D": -5.0})
        res5 = resolve_chassis_velocity({"vx_m_s": 0.004, "wz_rad_s": 0.0}, rows5)
        self.assertIsNotNone(res5)
        self.assertEqual(res5["source"], "sdo_velocity")
        self.assertAlmostEqual(res5["vx_m_s"], v5, places=9)
        self.assertAlmostEqual(res5["wz_rad_s"], 0.0, places=9)
        self.assertEqual(res5["legacy_vx_m_s"], 0.004)

        # List form (from decode_sdo_feedback()["motors"]) produces identical result
        self.assertEqual(
            compute_sdo_chassis_velocity(list(rows5.values())),
            compute_sdo_chassis_velocity(rows5),
        )

        # Ultra-low 1 rpm where legacy short truncates to 0
        v1 = math.pi * 0.15 * 1.0 / (8.0 * 60.0)
        rows1 = self._rows({"A": 1.0, "B": 1.0, "C": -1.0, "D": -1.0})
        res1 = resolve_chassis_velocity({"vx_m_s": 0.0, "wz_rad_s": 0.0}, rows1)
        self.assertEqual(res1["source"], "sdo_velocity")
        self.assertAlmostEqual(res1["vx_m_s"], v1, places=9)

        # Reverse -5 rpm
        rows_rev = self._rows({"A": -5.0, "B": -5.0, "C": 5.0, "D": 5.0})
        res_rev = resolve_chassis_velocity({"vx_m_s": -0.004, "wz_rad_s": 0.0}, rows_rev)
        self.assertEqual(res_rev["source"], "sdo_velocity")
        self.assertAlmostEqual(res_rev["vx_m_s"], -v5, places=9)

    def test_sdo_velocity_safely_falls_back_on_missing_stale_unsupported_or_opposite_sign(self):
        legacy = {"vx_m_s": 0.004, "wz_rad_s": 0.0}
        # Missing motor D
        partial = self._rows({"A": 5.0, "B": 5.0, "C": -5.0})
        res_missing = resolve_chassis_velocity(legacy, partial)
        self.assertEqual(res_missing["source"], "legacy_vx_mm_s")
        self.assertEqual(res_missing["vx_m_s"], 0.004)

        # Stale motor D
        stale = self._rows({"A": 5.0, "B": 5.0, "C": -5.0, "D": -5.0})
        stale["D"]["fields"]["VELOCITY"]["fresh"] = False
        self.assertEqual(resolve_chassis_velocity(legacy, stale)["source"], "legacy_vx_mm_s")

        # Unsupported motor A
        unsup = self._rows({"A": 5.0, "B": 5.0, "C": -5.0, "D": -5.0})
        unsup["A"]["fields"]["VELOCITY"]["unsupported"] = True
        self.assertEqual(resolve_chassis_velocity(legacy, unsup)["source"], "legacy_vx_mm_s")

        # Opposite sign when legacy magnitude >= 2 mm/s
        opp = self._rows({"A": -20.0, "B": -20.0, "C": 20.0, "D": 20.0})
        res_opp = resolve_chassis_velocity({"vx_m_s": 0.020, "wz_rad_s": 0.0}, opp)
        self.assertEqual(res_opp["source"], "legacy_vx_mm_s")
        self.assertEqual(res_opp["vx_m_s"], 0.020)

    def test_balanced_partial_sdo_recovers_when_legacy_zeroed_on_stale_wheel(self):
        v5 = math.pi * 0.15 * 5.0 / (8.0 * 60.0)
        v10 = math.pi * 0.15 * 10.0 / (8.0 * 60.0)
        legacy_zero = {"vx_m_s": 0.0, "wz_rad_s": 0.0}

        # 3/4 fresh (A, B, C online; Motor D stale) + STM32 zeroed 24B output -> partial SDO recovers exact Vx/Wz
        rows_no_d = self._rows({"A": 5.0, "B": 5.0, "C": -5.0, "D": 0.0})
        rows_no_d["D"]["fields"]["VELOCITY"]["fresh"] = False
        res_3 = resolve_chassis_velocity(legacy_zero, rows_no_d)
        self.assertIsNotNone(res_3)
        self.assertEqual(res_3["source"], "sdo_velocity_partial")
        self.assertEqual(res_3["fresh_wheels"], ("A", "B", "C"))
        self.assertEqual(res_3["stale_wheels"], ("D",))
        self.assertAlmostEqual(res_3["vx_m_s"], v5, places=9)
        self.assertAlmostEqual(res_3["wz_rad_s"], 0.0, places=9)

        # Turning differential speeds with Motor D stale (left=5rpm, right=10rpm) remain kinematically exact
        rows_turn = self._rows({"A": 5.0, "B": 5.0, "C": -10.0, "D": 0.0})
        rows_turn["D"]["fields"]["VELOCITY"]["fresh"] = False
        res_turn = resolve_chassis_velocity(None, rows_turn)
        self.assertEqual(res_turn["source"], "sdo_velocity_partial")
        self.assertAlmostEqual(res_turn["vx_m_s"], 0.5 * (v5 + v10), places=9)
        self.assertAlmostEqual(res_turn["wz_rad_s"], (v10 - v5) / (0.42 + 0.45), places=9)

        # 2/4 balanced (one left + one right fresh: A & C) still recovers
        rows_ac = self._rows({"A": 5.0, "B": 0.0, "C": -5.0, "D": 0.0})
        rows_ac["B"]["fields"]["VELOCITY"]["fresh"] = False
        rows_ac["D"]["fields"]["VELOCITY"]["fresh"] = False
        res_ac = resolve_chassis_velocity(legacy_zero, rows_ac)
        self.assertEqual(res_ac["source"], "sdo_velocity_partial")
        self.assertEqual(res_ac["stale_wheels"], ("B", "D"))
        self.assertAlmostEqual(res_ac["vx_m_s"], v5, places=9)

        # 2/4 unbalanced (left-only A & B, both C & D stale) must refuse partial SDO
        rows_ab_only = self._rows({"A": 5.0, "B": 5.0, "C": 0.0, "D": 0.0})
        rows_ab_only["C"]["fields"]["VELOCITY"]["fresh"] = False
        rows_ab_only["D"]["fields"]["VELOCITY"]["fresh"] = False
        self.assertIsNone(compute_sdo_chassis_velocity(rows_ab_only, allow_partial_balanced=True))
        res_unbal = resolve_chassis_velocity(legacy_zero, rows_ab_only)
        self.assertEqual(res_unbal["source"], "legacy_vx_mm_s")
        self.assertEqual(res_unbal["vx_m_s"], 0.0)
        self.assertEqual(res_unbal["stale_wheels"], ("C", "D"))

        # Brand-new monitoring before any SDO arrives reports empty fresh/stale sets
        empty_rows = {n: {"name": n, "node_id": None, "fields": {}} for n in "ABCD"}
        res_empty = resolve_chassis_velocity(legacy_zero, empty_rows)
        self.assertEqual(res_empty["source"], "legacy_vx_mm_s")
        self.assertEqual(res_empty["stale_wheels"], ())


if __name__ == "__main__":
    unittest.main()
