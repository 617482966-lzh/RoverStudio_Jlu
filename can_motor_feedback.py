"""Decode the firmware's additional CAN motor feedback frame, without I/O.

The original 24-byte 0x7B telemetry frame remains unchanged.  Firmware sends it
before this 52-byte frame.  The raw CAN velocity unit is deliberately not
interpreted here: the motor manual contains inconsistent scaling descriptions.
``wheel_speed_m_s`` uses only the signed mm/s already converted by firmware.

Mask bits A/B/C/D mean feedback received/fresh; they are not CANopen statuswords.
An old raw position/velocity remains available for diagnostics, but a motor
without fresh feedback has a current wheel speed of zero in the decoded result.
This module neither opens a serial port nor sends motor commands.
"""

from __future__ import annotations

import struct
from typing import Any


MOTOR_FRAME_HEADER = b"\x7e\xe1\x01\x34"
MOTOR_FRAME_SIZE = 52
MOTOR_FRAME_TAIL = 0x7F
# Default wiring only.  Decode node IDs from the frame, so editing the firmware
# motor table does not require changing this decoder.
MOTOR_ORDER = (("A", 1), ("B", 3), ("C", 2), ("D", 4))
STANDARD_FRAME_SIZE = 24


def _xor(data: bytes | bytearray | memoryview) -> int:
    checksum = 0
    for byte in data:
        checksum ^= byte
    return checksum


def _as_bytes(data: bytes | bytearray | memoryview) -> bytes:
    if not isinstance(data, (bytes, bytearray, memoryview)):
        raise TypeError("frame data must be bytes, bytearray or memoryview")
    return bytes(data)


def decode_motor_feedback(frame: bytes | bytearray | memoryview) -> dict[str, Any]:
    """Decode one complete 52-byte motor frame, or raise ``ValueError``.

    Returns ``version``, ``received_mask``, ``fresh_mask`` and ``motors``.
    ``motors`` follows chassis A/B/C/D order.  Node IDs come from the frame;
    current default wiring is 1/3/2/4, but other unique IDs 1..127 are valid.
    Each record contains ``name``, ``node_id``, signed ``position`` and
    ``velocity_raw``, ``received``, ``fresh``, ``wheel_speed_mm_s`` and
    ``wheel_speed_m_s``.  Only received AND fresh samples expose a current
    nonzero wheel speed; their raw CAN values are retained independently.
    """
    frame = _as_bytes(frame)
    if len(frame) != MOTOR_FRAME_SIZE:
        raise ValueError("motor feedback must contain exactly 52 bytes")
    if frame[:4] != MOTOR_FRAME_HEADER:
        raise ValueError("invalid motor feedback magic, version or length")
    if frame[51] != MOTOR_FRAME_TAIL:
        raise ValueError("invalid motor feedback tail")
    if _xor(frame[:50]) != frame[50]:
        raise ValueError("invalid motor feedback XOR checksum")

    received_mask, fresh_mask = frame[4], frame[5]
    if received_mask & 0xF0 or fresh_mask & 0xF0:
        raise ValueError("motor feedback masks have reserved high bits set")
    if fresh_mask & ~received_mask:
        raise ValueError("fresh feedback mask must be a subset of received mask")
    motors = []
    node_ids = set()
    for index, name in enumerate("ABCD"):
        node_id, position, velocity_raw = struct.unpack_from("<Bii", frame, 6 + 9 * index)
        if not 1 <= node_id <= 127 or node_id in node_ids:
            raise ValueError("motor feedback node IDs must be unique values in 1..127")
        node_ids.add(node_id)
        received = bool(received_mask & (1 << index))
        fresh = received and bool(fresh_mask & (1 << index))
        reported_speed = struct.unpack_from(">h", frame, 42 + 2 * index)[0]
        speed = reported_speed if fresh else 0
        motors.append({
            "name": name,
            "node_id": node_id,
            "position": position,
            "velocity_raw": velocity_raw,
            "received": received,
            "fresh": fresh,
            "wheel_speed_mm_s": speed,
            "wheel_speed_m_s": speed / 1000.0,
        })
    return {
        "version": frame[2],
        "received_mask": received_mask,
        "fresh_mask": fresh_mask,
        "motors": motors,
    }


class MotorFeedbackParser:
    """Stream decoder for interleaved original telemetry and motor feedback.

    ``feed`` accepts arbitrary chunks and returns only decoded motor frames.
    A valid original 24-byte frame is skipped atomically, so magic bytes in its
    payload cannot be mistaken for a motor frame.  Corrupt candidates discard
    one byte and resynchronize.  Incomplete headers/frames remain buffered.
    The internal buffer is bounded even when a caller supplies a large chunk.
    """

    def __init__(self, max_buffer_bytes: int = 4096) -> None:
        if not isinstance(max_buffer_bytes, int) or max_buffer_bytes < MOTOR_FRAME_SIZE:
            raise ValueError("max_buffer_bytes must be an integer of at least 52")
        self.max_buffer_bytes = max_buffer_bytes
        self._buffer = bytearray()

    @property
    def buffered_bytes(self) -> int:
        """Number of incomplete bytes retained for the next ``feed`` call."""
        return len(self._buffer)

    def feed(self, data: bytes | bytearray | memoryview) -> list[dict[str, Any]]:
        incoming = _as_bytes(data)
        decoded = []
        offset = 0
        while offset < len(incoming):
            room = self.max_buffer_bytes - len(self._buffer)
            end = min(len(incoming), offset + room)
            self._buffer.extend(incoming[offset:end])
            offset = end
            decoded.extend(self._drain())
        return decoded

    def _drain(self) -> list[dict[str, Any]]:
        decoded = []
        while self._buffer:
            if self._buffer[0] == 0x7B:
                if len(self._buffer) < STANDARD_FRAME_SIZE:
                    break
                candidate = self._buffer[:STANDARD_FRAME_SIZE]
                if candidate[23] == 0x7D and _xor(candidate[:22]) == candidate[22]:
                    del self._buffer[:STANDARD_FRAME_SIZE]
                    continue
                del self._buffer[0]
            elif self._buffer[0] == MOTOR_FRAME_HEADER[0]:
                prefix_size = min(len(self._buffer), len(MOTOR_FRAME_HEADER))
                if self._buffer[:prefix_size] != MOTOR_FRAME_HEADER[:prefix_size]:
                    del self._buffer[0]
                    continue
                if len(self._buffer) < MOTOR_FRAME_SIZE:
                    break
                try:
                    frame = decode_motor_feedback(self._buffer[:MOTOR_FRAME_SIZE])
                except ValueError:
                    del self._buffer[0]
                else:
                    decoded.append(frame)
                    del self._buffer[:MOTOR_FRAME_SIZE]
            else:
                del self._buffer[0]
        return decoded
