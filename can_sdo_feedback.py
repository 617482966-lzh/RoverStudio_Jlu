"""Decode read-only SDO monitor telemetry. This module performs no serial I/O.

E2 contains the twelve fast fields for four motors. E3 rotates through all
catalog objects. Raw readings are retained even when stale or unsupported;
``valid`` and ``fresh`` must be inspected before treating them as current data.
E4 losslessly wraps one E2 plus one E3 packet, using raw or bounded RLE8.
The streaming parser expands E4 into the same two E2/E3 dictionaries and
atomically skips the original 24-byte and E1 packets.
"""

from __future__ import annotations

import json
import math
import re
import struct
from pathlib import Path
from typing import Any

DYNAMIC_FRAME_SIZE = 250
OBJECT_FRAME_SIZE = 82
DYNAMIC_COUNT = 12
OBJECT_COUNT = 47
COMPACT_RAW_SIZE = DYNAMIC_FRAME_SIZE + OBJECT_FRAME_SIZE
COMPACT_MAX_FRAME_SIZE = COMPACT_RAW_SIZE + 11

# Four-wheel kinematic defaults matching flashed STM32 firmware
# (car/BALANCE/robot_select_init.h + can_vehicle.c + usartx.c).
DEFAULT_WHEEL_DIAMETER_M = 0.15
DEFAULT_GEAR_RATIO = 8.0
DEFAULT_WHEEL_SPACING_M = 0.42
DEFAULT_AXLE_SPACING_M = 0.45
FOUR_WHEEL_DRIVE_POLARITY: dict[str, float] = {
    "A": 1.0,
    "B": 1.0,
    "C": -1.0,
    "D": -1.0,
}


def crc16_ccitt(data: bytes | bytearray | memoryview) -> int:
    """CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection/xorout."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ (0x1021 if crc & 0x8000 else 0)) & 0xFFFF
    return crc


def _binary(data: bytes | bytearray | memoryview) -> bytes:
    if not isinstance(data, (bytes, bytearray, memoryview)):
        raise TypeError("feedback data must be bytes, bytearray or memoryview")
    return bytes(data)


def _catalog() -> list[dict[str, Any]]:
    root = Path(__file__).resolve().parent
    path = root / "protocol" / "motor_sdo_objects.json"
    if path.is_file():
        document = json.loads(path.read_text(encoding="utf-8-sig"))
        objects = document.get("objects", []) if isinstance(document, dict) else document
        if len(objects) != OBJECT_COUNT:
            raise ValueError("SDO JSON catalog must contain exactly 47 objects")
        result = []
        for index, item in enumerate(objects):
            item = dict(item)
            item.setdefault("id", index)
            for key in ("index", "subindex", "width"):
                if isinstance(item.get(key), str):
                    item[key] = int(item[key], 0)
            result.append(item)
        return result
    # Firmware .def is the single source of truth while metadata is generated.
    text = (root / "car" / "BALANCE" / "can_sdo_objects.def").read_text(encoding="utf-8")
    matches = re.findall(r"^SDO_OBJECT\(\s*(\w+),\s*(0x[0-9A-Fa-f]+),\s*(\d+),\s*(\d+),\s*(\d+)\)", text, re.M)
    if len(matches) != OBJECT_COUNT:
        raise ValueError("SDO firmware catalog must contain exactly 47 objects")
    return [{"id": i, "name": name, "index": int(index, 16), "subindex": int(sub),
             "width": int(width), "is_signed": bool(int(signed))}
            for i, (name, index, sub, width, signed) in enumerate(matches)]


OBJECTS = _catalog()


def _measurement(meta: dict[str, Any], raw: int) -> tuple[int | float, str]:
    name = meta["name"]
    conversions = {
        "POSITION": (1, "count"), "POSITION_ALTERNATE": (1, "count"),
        "TARGET_POSITION": (1, "count"), "INCREMENT_POSITION": (1, "count"),
        "MIN_POSITION": (1, "count"), "MAX_POSITION": (1, "count"),
        "VELOCITY": (0.1, "rpm"), "CURRENT": (1 / 2000, "A"),
        "VOLTAGE": (1 / 327, "V"), "TEMPERATURE": (1, "degC"),
        "TARGET_VELOCITY": (1, "rpm"), "PROFILE_VELOCITY": (1, "rpm"),
        "PROFILE_ACCELERATION": (1, "rpm/s"), "MAX_CURRENT": (0.001, "A"),
        "BATTERY_LEVEL": (10, "%"), "SPEED_KP": (0.001, "ratio"),
        "SPEED_KI": (1, "ms"), "VELOCITY_FEEDFORWARD": (1 / 327, "V/KRPM"),
        "HEARTBEAT_PRODUCER": (1, "ms"),
    }
    if name == "PWM":
        return raw * 100 / (32768 if raw < 0 else 32767), "%"
    scale, unit = conversions.get(name, (meta.get("scale", 1), meta.get("unit", "raw")))
    return raw * scale, unit


def _value(meta: dict[str, Any], bits: int, width: int, valid: bool,
           fresh: bool, unsupported: bool) -> dict[str, Any]:
    signed = bool(meta["is_signed"])
    raw = bits - 0x100000000 if signed and bits & 0x80000000 else bits
    if valid:
        if not 1 <= width <= 4:
            raise ValueError("valid SDO values require an actual width from 1 to 4")
        # The firmware normalizes to u32/sign-extended i32 before transmission.
        narrow = bits & ((1 << (width * 8)) - 1)
        normalized = narrow
        if signed and narrow & (1 << (width * 8 - 1)):
            normalized = narrow | (0xFFFFFFFF ^ ((1 << (width * 8)) - 1))
        if normalized != bits:
            raise ValueError("raw SDO value does not match its actual normalized width")
    value, unit = _measurement(meta, raw)
    return {"field_id": meta["id"], "name": meta["name"], "index": meta["index"],
            "subindex": meta["subindex"], "width": width, "is_signed": signed,
            "raw": raw, "raw_bits": bits, "value": value if valid else None,
            "unit": unit, "valid": valid, "fresh": fresh, "unsupported": unsupported}


def decode_sdo_feedback(frame: bytes | bytearray | memoryview) -> dict[str, Any]:
    """Decode one complete E2/E3 frame; malformed frames raise ValueError.

    E2 ``motors`` entries contain ``name``, ``node_id`` and a ``fields`` dict
    keyed by catalog name. E3 entries hold one field's value plus ``age_ms``
    (None means never successful) and ``abort_code``. Stale successful values
    remain visible, with ``fresh=False``; unavailable values have value=None.
    """
    frame = _binary(frame)
    if len(frame) < 5 or frame[0] != 0x7E or frame[1] not in (0xE2, 0xE3) or frame[2] != 1:
        raise ValueError("invalid SDO feedback type/version")
    expected = DYNAMIC_FRAME_SIZE if frame[1] == 0xE2 else OBJECT_FRAME_SIZE
    if len(frame) != expected or struct.unpack_from("<H", frame, 3)[0] != expected:
        raise ValueError("invalid SDO feedback length")
    if frame[-1] != 0x7F or crc16_ccitt(frame[:-3]) != struct.unpack_from("<H", frame, expected - 3)[0]:
        raise ValueError("invalid SDO feedback tail or CRC")
    sequence, tick_ms = struct.unpack_from("<II", frame, 5)
    result = {"type": "sdo_dynamic" if frame[1] == 0xE2 else "sdo_object",
              "frame_type": frame[1], "version": 1, "sequence": sequence,
              "tick_ms": tick_ms, "motors": []}
    nodes = set()
    if frame[1] == 0xE2:
        if frame[13] != DYNAMIC_COUNT or frame[14] != 4:
            raise ValueError("unexpected dynamic field/motor count")
        for target, name in enumerate("ABCD"):
            offset = 15 + target * 58
            node, valid, fresh, unsupported = struct.unpack_from("<BHHH", frame, offset)
            _node(node, nodes)
            if (valid | fresh | unsupported) & ~0xFFF or fresh & ~valid or valid & unsupported:
                raise ValueError("invalid dynamic field masks")
            widths = int.from_bytes(frame[offset + 7:offset + 10], "little")
            fields = {}
            for field in range(DYNAMIC_COUNT):
                bit = 1 << field
                bits = struct.unpack_from("<I", frame, offset + 10 + field * 4)[0]
                value = _value(OBJECTS[field], bits, ((widths >> (field * 2)) & 3) + 1,
                               bool(valid & bit), bool(fresh & bit), bool(unsupported & bit))
                fields[value["name"]] = value
            result["motors"].append({"name": name, "node_id": node, "fields": fields,
                                      "valid_mask": valid, "fresh_mask": fresh,
                                      "unsupported_mask": unsupported})
    else:
        field = frame[13]
        if field >= OBJECT_COUNT or frame[17] not in (0, 1) or frame[18] != 4:
            raise ValueError("invalid object identity/count")
        meta = OBJECTS[field]
        index = struct.unpack_from("<H", frame, 14)[0]
        if (index, frame[16], bool(frame[17])) != (meta["index"], meta["subindex"], bool(meta["is_signed"])):
            raise ValueError("object identity disagrees with the firmware catalog")
        result.update(field_id=field, name=meta["name"], index=index, subindex=frame[16],
                      is_signed=bool(frame[17]))
        for target, name in enumerate("ABCD"):
            node, flags, width, bits, age, abort = struct.unpack_from("<BBBIII", frame, 19 + target * 15)
            _node(node, nodes)
            if flags & ~7 or flags & 2 and not flags & 1 or flags & 4 and flags & 3 or width > 4:
                raise ValueError("invalid object flags/width")
            value = _value(meta, bits, width, bool(flags & 1), bool(flags & 2), bool(flags & 4))
            value.update(name=name, field_name=meta["name"], node_id=node,
                         age_ms=None if age == 0xFFFFFFFF else age, abort_code=abort)
            result["motors"].append(value)
    return result


def _node(node: int, seen: set[int]) -> None:
    if not 1 <= node <= 127 or node in seen:
        raise ValueError("motor node IDs must be unique values in 1..127")
    seen.add(node)


def _decode_rle8(payload: bytes) -> bytes:
    """Decode RLE8 into exactly 332 bytes, rejecting truncated/oversized data."""
    result = bytearray()
    offset = 0
    while offset < len(payload):
        control = payload[offset]
        offset += 1
        if control < 128:
            length = control + 1
            if len(result) + length > COMPACT_RAW_SIZE:
                raise ValueError("RLE8 output exceeds the fixed 332-byte limit")
            if offset + length > len(payload):
                raise ValueError("truncated RLE8 literal")
            result.extend(payload[offset:offset + length])
            offset += length
        else:
            length = (control & 127) + 3
            if len(result) + length > COMPACT_RAW_SIZE:
                raise ValueError("RLE8 output exceeds the fixed 332-byte limit")
            if offset >= len(payload):
                raise ValueError("truncated RLE8 repeat")
            result.extend(bytes((payload[offset],)) * length)
            offset += 1
    if len(result) != COMPACT_RAW_SIZE:
        raise ValueError("RLE8 output must contain exactly 332 bytes")
    return bytes(result)


def decode_compact_feedback(frame: bytes | bytearray | memoryview) -> dict[str, Any]:
    """Decode a complete E4 envelope and validate its two original frames.

    The result has type ``sdo_compact``, ``frames`` containing the original
    E2/E3 dictionaries, and ``codec``, ``compressed_size``, ``uncompressed_size``
    and ``wire_size``. Codec 0 is raw; codec 1 is RLE8. Compression never changes
    raw value bits, widths, validity, timestamps, age or abort information.
    """
    frame = _binary(frame)
    if not 11 <= len(frame) <= COMPACT_MAX_FRAME_SIZE:
        raise ValueError("compact frame length must be between 11 and 343")
    if frame[:3] != b"\x7e\xe4\x01":
        raise ValueError("invalid compact feedback type/version")
    if struct.unpack_from("<H", frame, 3)[0] != len(frame):
        raise ValueError("compact frame length does not match its envelope")
    if struct.unpack_from("<H", frame, 6)[0] != COMPACT_RAW_SIZE:
        raise ValueError("compact uncompressed length must be exactly 332")
    codec = frame[5]
    if codec == 0 and len(frame) != COMPACT_MAX_FRAME_SIZE:
        raise ValueError("raw compact frame must contain exactly 343 bytes")
    if codec == 1 and len(frame) >= COMPACT_MAX_FRAME_SIZE:
        raise ValueError("RLE8 compact frame must be smaller than its raw envelope")
    if codec not in (0, 1):
        raise ValueError("unsupported compact feedback codec")
    if frame[-1] != 0x7F or crc16_ccitt(frame[:-3]) != struct.unpack_from("<H", frame, len(frame) - 3)[0]:
        raise ValueError("invalid compact feedback tail or CRC")
    payload = frame[8:-3]
    if codec == 0:
        if len(payload) != COMPACT_RAW_SIZE:
            raise ValueError("raw compact payload must contain exactly 332 bytes")
        original = payload
    elif codec == 1:
        original = _decode_rle8(payload)
    # Explicit slices preclude recursive envelopes or arbitrary inner types.
    dynamic = decode_sdo_feedback(original[:DYNAMIC_FRAME_SIZE])
    single = decode_sdo_feedback(original[DYNAMIC_FRAME_SIZE:])
    if dynamic["type"] != "sdo_dynamic" or single["type"] != "sdo_object":
        raise ValueError("compact payload must contain exactly E2 followed by E3")
    return {"type": "sdo_compact", "frame_type": 0xE4, "version": 1,
            "codec": codec, "compressed_size": len(payload),
            "uncompressed_size": COMPACT_RAW_SIZE, "wire_size": len(frame),
            "frames": [dynamic, single]}


def _xor(data: bytes | bytearray) -> int:
    result = 0
    for byte in data:
        result ^= byte
    return result


class SdoFeedbackParser:
    """Bounded mixed parser; E4 expands into the original E2/E3 result schema."""

    def __init__(self, max_buffer_bytes: int = 4096) -> None:
        if not isinstance(max_buffer_bytes, int) or max_buffer_bytes < COMPACT_MAX_FRAME_SIZE:
            raise ValueError("buffer limit must be an integer of at least 343 bytes")
        self.max_buffer_bytes = max_buffer_bytes
        self._buffer = bytearray()
        self.legacy_frames: list[bytes] = []

    @property
    def buffered_bytes(self) -> int:
        return len(self._buffer)

    def feed(self, data: bytes | bytearray | memoryview) -> list[dict[str, Any]]:
        incoming = _binary(data)
        self.legacy_frames = []
        decoded = []
        offset = 0
        while offset < len(incoming):
            end = min(len(incoming), offset + self.max_buffer_bytes - len(self._buffer))
            self._buffer.extend(incoming[offset:end])
            offset = end
            decoded.extend(self._drain())
        return decoded

    def _drain(self) -> list[dict[str, Any]]:
        results = []
        while self._buffer:
            if self._buffer[0] == 0x7B:
                if len(self._buffer) < 24:
                    break
                if self._buffer[23] == 0x7D and _xor(self._buffer[:22]) == self._buffer[22]:
                    self.legacy_frames.append(bytes(self._buffer[:24]))
                    del self._buffer[:24]
                    continue
            elif self._buffer[0] == 0x7E:
                if len(self._buffer) < 2:
                    break
                kind = self._buffer[1]
                if kind == 0xE1:
                    prefix = b"\x7e\xe1\x01\x34"
                    n = min(4, len(self._buffer))
                    if self._buffer[:n] == prefix[:n]:
                        if len(self._buffer) < 52:
                            break
                        if self._buffer[51] == 0x7F and _xor(self._buffer[:50]) == self._buffer[50]:
                            del self._buffer[:52]
                            continue
                elif kind in (0xE2, 0xE3):
                    expected = DYNAMIC_FRAME_SIZE if kind == 0xE2 else OBJECT_FRAME_SIZE
                    prefix = bytes((0x7E, kind, 1)) + struct.pack("<H", expected)
                    n = min(5, len(self._buffer))
                    if self._buffer[:n] == prefix[:n]:
                        if len(self._buffer) < expected:
                            break
                        try:
                            value = decode_sdo_feedback(self._buffer[:expected])
                        except ValueError:
                            pass
                        else:
                            results.append(value)
                            del self._buffer[:expected]
                            continue
                elif kind == 0xE4:
                    prefix = b"\x7e\xe4\x01"
                    n = min(3, len(self._buffer))
                    if self._buffer[:n] == prefix[:n]:
                        if len(self._buffer) < 5:
                            break
                        expected = struct.unpack_from("<H", self._buffer, 3)[0]
                        if 11 <= expected <= COMPACT_MAX_FRAME_SIZE:
                            if len(self._buffer) < 8:
                                break
                            codec = self._buffer[5]
                            raw_size = struct.unpack_from("<H", self._buffer, 6)[0]
                            header_valid = raw_size == COMPACT_RAW_SIZE and (
                                codec == 0 and expected == COMPACT_MAX_FRAME_SIZE or
                                codec == 1 and expected < COMPACT_MAX_FRAME_SIZE)
                            if not header_valid:
                                del self._buffer[0]
                                continue
                            if len(self._buffer) < expected:
                                break
                            try:
                                value = decode_compact_feedback(self._buffer[:expected])
                            except ValueError:
                                # Codec 0 embeds valid E2/E3 packets. Do not
                                # let a rejected envelope bypass its CRC by
                                # rediscovering those inner frames as old data.
                                del self._buffer[:expected]
                                continue
                            else:
                                results.extend(value["frames"])
                                del self._buffer[:expected]
                                continue
            del self._buffer[0]
        return results


def validate_chassis_geometry(
    wheel_diameter_m: float = DEFAULT_WHEEL_DIAMETER_M,
    gear_ratio: float = DEFAULT_GEAR_RATIO,
    wheel_spacing_m: float = DEFAULT_WHEEL_SPACING_M,
    axle_spacing_m: float = DEFAULT_AXLE_SPACING_M,
) -> tuple[float, float, float, float]:
    """Validate and coerce four-wheel chassis geometry constants."""
    wheel_d = float(wheel_diameter_m)
    ratio = float(gear_ratio)
    w_sp = float(wheel_spacing_m)
    a_sp = float(axle_spacing_m)
    if not (math.isfinite(wheel_d) and wheel_d > 0.0):
        raise ValueError(f"wheel_diameter_m must be positive and finite, got {wheel_diameter_m}")
    if not (math.isfinite(ratio) and ratio > 0.0):
        raise ValueError(f"gear_ratio must be positive and finite, got {gear_ratio}")
    if not (math.isfinite(w_sp) and math.isfinite(a_sp) and (w_sp + a_sp) > 0.0):
        raise ValueError(
            f"wheel_spacing_m + axle_spacing_m must be positive and finite, got {wheel_spacing_m}, {axle_spacing_m}"
        )
    return wheel_d, ratio, w_sp, a_sp


def _extract_fresh_wheel_speeds(
    motor_monitoring: dict[str, Any] | list[dict[str, Any]] | tuple[dict[str, Any], ...] | None,
    *,
    wheel_diameter_m: float = DEFAULT_WHEEL_DIAMETER_M,
    gear_ratio: float = DEFAULT_GEAR_RATIO,
    wheel_spacing_m: float = DEFAULT_WHEEL_SPACING_M,
    axle_spacing_m: float = DEFAULT_AXLE_SPACING_M,
) -> tuple[dict[str, float], tuple[str, ...], tuple[str, ...], float, float]:
    """Extract fresh wheel linear speeds (m/s) along with fresh/stale wheel names."""
    wheel_d, ratio, w_sp, a_sp = validate_chassis_geometry(
        wheel_diameter_m, gear_ratio, wheel_spacing_m, axle_spacing_m
    )
    if isinstance(motor_monitoring, dict):
        rows_by_name = motor_monitoring
    elif isinstance(motor_monitoring, (list, tuple)):
        rows_by_name = {
            row["name"]: row
            for row in motor_monitoring
            if isinstance(row, dict) and "name" in row
        }
    else:
        return {}, (), (), w_sp, a_sp

    wheel_circumference_m = math.pi * wheel_d
    wheel_speeds: dict[str, float] = {}
    has_any_sdo_data = False
    for name, polarity in FOUR_WHEEL_DRIVE_POLARITY.items():
        row = rows_by_name.get(name)
        if not isinstance(row, dict):
            continue
        if row.get("node_id") is not None:
            has_any_sdo_data = True
        fields = row.get("fields")
        if not isinstance(fields, dict):
            continue
        vel = fields.get("VELOCITY")
        if not isinstance(vel, dict):
            continue
        has_any_sdo_data = True
        raw_val = vel.get("value")
        if (
            (not bool(vel.get("valid")))
            or (not bool(vel.get("fresh")))
            or bool(vel.get("unsupported"))
            or raw_val is None
            or isinstance(raw_val, bool)
        ):
            continue
        try:
            vel_rpm = float(raw_val)
        except (TypeError, ValueError):
            continue
        if not math.isfinite(vel_rpm):
            continue
        wheel_speeds[name] = (vel_rpm / ratio / 60.0) * wheel_circumference_m * polarity

    if has_any_sdo_data:
        fresh_wheels = tuple(n for n in FOUR_WHEEL_DRIVE_POLARITY if n in wheel_speeds)
        stale_wheels = tuple(n for n in FOUR_WHEEL_DRIVE_POLARITY if n not in wheel_speeds)
    else:
        fresh_wheels = ()
        stale_wheels = ()
    return wheel_speeds, fresh_wheels, stale_wheels, w_sp, a_sp


def _synthesize_chassis_velocity(
    wheel_speeds: dict[str, float],
    w_sp: float,
    a_sp: float,
    *,
    allow_partial_balanced: bool = False,
) -> tuple[float, float] | None:
    if len(wheel_speeds) == 4:
        v_left = (wheel_speeds["A"] + wheel_speeds["B"]) / 2.0
        v_right = (wheel_speeds["C"] + wheel_speeds["D"]) / 2.0
    elif allow_partial_balanced:
        left = [wheel_speeds[n] for n in ("A", "B") if n in wheel_speeds]
        right = [wheel_speeds[n] for n in ("C", "D") if n in wheel_speeds]
        if not left or not right:
            return None
        v_left = sum(left) / len(left)
        v_right = sum(right) / len(right)
    else:
        return None

    vx_sdo = (v_left + v_right) / 2.0
    wz_sdo = (v_right - v_left) / (a_sp + w_sp)
    if (not math.isfinite(vx_sdo)) or (not math.isfinite(wz_sdo)) or abs(vx_sdo) > 2.0:
        return None
    return vx_sdo, wz_sdo


def compute_sdo_chassis_velocity(
    motor_monitoring: dict[str, Any] | list[dict[str, Any]] | tuple[dict[str, Any], ...] | None,
    *,
    wheel_diameter_m: float = DEFAULT_WHEEL_DIAMETER_M,
    gear_ratio: float = DEFAULT_GEAR_RATIO,
    wheel_spacing_m: float = DEFAULT_WHEEL_SPACING_M,
    axle_spacing_m: float = DEFAULT_AXLE_SPACING_M,
    allow_partial_balanced: bool = False,
) -> tuple[float, float] | None:
    """Compute high-resolution (vx_m_s, wz_rad_s) from SDO VELOCITY (0.1 rpm)."""
    wheel_speeds, _, _, w_sp, a_sp = _extract_fresh_wheel_speeds(
        motor_monitoring,
        wheel_diameter_m=wheel_diameter_m,
        gear_ratio=gear_ratio,
        wheel_spacing_m=wheel_spacing_m,
        axle_spacing_m=axle_spacing_m,
    )
    return _synthesize_chassis_velocity(
        wheel_speeds, w_sp, a_sp, allow_partial_balanced=allow_partial_balanced
    )


def resolve_chassis_velocity(
    telemetry: dict[str, Any] | None,
    motor_monitoring: dict[str, Any] | list[dict[str, Any]] | tuple[dict[str, Any], ...] | None,
    *,
    wheel_diameter_m: float = DEFAULT_WHEEL_DIAMETER_M,
    gear_ratio: float = DEFAULT_GEAR_RATIO,
    wheel_spacing_m: float = DEFAULT_WHEEL_SPACING_M,
    axle_spacing_m: float = DEFAULT_AXLE_SPACING_M,
    use_sdo_velocity: bool = True,
    allow_partial_sdo: bool = True,
) -> dict[str, Any] | None:
    """Resolve chassis velocity: 4-wheel SDO -> balanced partial SDO (if 24B zeroed) -> 24B fallback."""
    legacy_vx: float | None = None
    legacy_wz: float | None = None
    if isinstance(telemetry, dict) and ("vx_m_s" in telemetry) and ("wz_rad_s" in telemetry):
        try:
            vx_cand = float(telemetry["vx_m_s"])
            wz_cand = float(telemetry["wz_rad_s"])
            if math.isfinite(vx_cand) and math.isfinite(wz_cand):
                legacy_vx = vx_cand
                legacy_wz = wz_cand
        except (TypeError, ValueError):
            legacy_vx = None
            legacy_wz = None

    wheel_speeds, fresh_wheels, stale_wheels, w_sp, a_sp = _extract_fresh_wheel_speeds(
        motor_monitoring,
        wheel_diameter_m=wheel_diameter_m,
        gear_ratio=gear_ratio,
        wheel_spacing_m=wheel_spacing_m,
        axle_spacing_m=axle_spacing_m,
    )

    if use_sdo_velocity:
        sdo_vel = _synthesize_chassis_velocity(
            wheel_speeds, w_sp, a_sp, allow_partial_balanced=False
        )
        if sdo_vel is not None and not (
            legacy_vx is not None and abs(legacy_vx) >= 0.002 and (sdo_vel[0] * legacy_vx) < 0.0
        ):
            return {
                "vx_m_s": sdo_vel[0],
                "wz_rad_s": sdo_vel[1],
                "source": "sdo_velocity",
                "legacy_vx_m_s": legacy_vx,
                "legacy_wz_rad_s": legacy_wz,
                "fresh_wheels": fresh_wheels,
                "stale_wheels": stale_wheels,
            }

        legacy_zeroed = (legacy_vx is None) or (
            abs(legacy_vx) < 1e-6 and (legacy_wz is None or abs(legacy_wz) < 1e-6)
        )
        if allow_partial_sdo and legacy_zeroed:
            partial_vel = _synthesize_chassis_velocity(
                wheel_speeds, w_sp, a_sp, allow_partial_balanced=True
            )
            if partial_vel is not None:
                return {
                    "vx_m_s": partial_vel[0],
                    "wz_rad_s": partial_vel[1],
                    "source": "sdo_velocity_partial",
                    "legacy_vx_m_s": legacy_vx,
                    "legacy_wz_rad_s": legacy_wz,
                    "fresh_wheels": fresh_wheels,
                    "stale_wheels": stale_wheels,
                }

    if legacy_vx is not None and legacy_wz is not None:
        return {
            "vx_m_s": legacy_vx,
            "wz_rad_s": legacy_wz,
            "source": "legacy_vx_mm_s",
            "legacy_vx_m_s": legacy_vx,
            "legacy_wz_rad_s": legacy_wz,
            "fresh_wheels": fresh_wheels,
            "stale_wheels": stale_wheels,
        }
    return None
