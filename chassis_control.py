"""Small differential-drive session; serial access belongs to one worker only."""
import math
import copy
import threading
import time

from can_sdo_feedback import (
    DEFAULT_AXLE_SPACING_M,
    DEFAULT_GEAR_RATIO,
    DEFAULT_WHEEL_DIAMETER_M,
    DEFAULT_WHEEL_SPACING_M,
    FOUR_WHEEL_DRIVE_POLARITY,
    compute_sdo_chassis_velocity,
    resolve_chassis_velocity,
    validate_chassis_geometry,
)
from chassis_diagnostic import TelemetryParser, encode_command


PERIOD = 0.05
LEASE_SECONDS = 0.20
STOP_FRAMES = 10
MAX_SPEED = 0.1
MONITOR_STALE_SECONDS = 0.5


class ControlSession:
    """Latest command with a UI heartbeat and an independent maximum duration.

    Opening does not transmit. No command queue can replay an old motion command.
    A stop revokes motion before scheduling a bounded burst of zero frames.
    """

    def __init__(
        self,
        clock=time.monotonic,
        *,
        wheel_diameter_m: float = DEFAULT_WHEEL_DIAMETER_M,
        gear_ratio: float = DEFAULT_GEAR_RATIO,
        wheel_spacing_m: float = DEFAULT_WHEEL_SPACING_M,
        axle_spacing_m: float = DEFAULT_AXLE_SPACING_M,
        use_sdo_velocity: bool = True,
    ):
        (
            self.wheel_diameter_m,
            self.gear_ratio,
            self.wheel_spacing_m,
            self.axle_spacing_m,
        ) = validate_chassis_geometry(
            wheel_diameter_m, gear_ratio, wheel_spacing_m, axle_spacing_m
        )
        self.use_sdo_velocity = bool(use_sdo_velocity)
        self.clock = clock
        self.lock = threading.RLock()
        self.enabled = False
        self.closing = False
        self.target = (0.0, 0.0)
        self.deadline = 0.0
        self.lease = 0.0
        self.pending_stop = 0
        self.next_tx = 0.0
        self.reason = '串口待命，尚未启用运动'
        self.tx_frames = 0
        self.tx_bytes = 0
        self.last_tx = ''
        self.rx_bytes = 0
        self.rx_zero_bytes = 0
        self.valid_frames = 0
        self.last_rx = ''
        self.last_rx_time = None
        self.last_valid_time = None
        self.telemetry = None
        self.parser = TelemetryParser()
        self.sdo_frames = 0
        self.last_sdo_time = None
        self.motor_monitoring = {
            name: {'name': name, 'node_id': None, 'fields': {}, 'objects': {},
                   'last_dynamic_time': None, 'last_object_time': None}
            for name in 'ABCD'
        }

    def set_enabled(self, enabled):
        with self.lock:
            if self.closing:
                return
            self.enabled = bool(enabled)
            if enabled:
                self.reason = '已启用，按住方向按钮运动'
            else:
                self.stop('已禁用运动')

    def start(self, vx, wz, duration):
        if not all(math.isfinite(v) for v in (vx, wz, duration)):
            raise ValueError('参数必须是有限数值。')
        if max(abs(vx), abs(wz)) > MAX_SPEED or not 0 < duration <= 10:
            raise ValueError('速度上限为 0.1；单次时间必须在 0～10 秒内。')
        encode_command(vx, wz)  # Validate resolution before touching session state.
        with self.lock:
            if not self.enabled or self.closing:
                return False
            now = self.clock()
            self.target = (vx, wz)
            self.deadline = now + duration
            self.lease = now + LEASE_SECONDS
            self.pending_stop = 0
            self.next_tx = now
            self.reason = '运动指令发送中；实际动作请现场确认'
            return True

    def update_target(self, vx, wz, duration=None):
        """Update target velocity smoothly without extending the original deadline."""
        if not all(math.isfinite(v) for v in (vx, wz)):
            raise ValueError('参数必须是有限数值。')
        if max(abs(vx), abs(wz)) > MAX_SPEED:
            raise ValueError('速度上限为 0.1。')
        encode_command(vx, wz)
        with self.lock:
            if not self.enabled or self.closing:
                return False
            now = self.clock()
            was_moving = self.target != (0.0, 0.0)
            self._expire(now)
            if was_moving and self.target == (0.0, 0.0):
                # Do not revive an expired command while still held.
                return False
            if (vx, wz) == (0.0, 0.0):
                if was_moving:
                    self.stop('方向盘回中，已请求停止')
                return False
            if self.target == (0.0, 0.0):
                if duration is None:
                    return False
                return self.start(vx, wz, duration)
            self.target = (vx, wz)
            self.lease = now + LEASE_SECONDS
            self.pending_stop = 0
            self.reason = '方向盘驾驶中；实际动作请现场确认'
            return True

    def heartbeat(self):
        with self.lock:
            now = self.clock()
            # An expired command can never be revived by a late UI callback.
            self._expire(now)
            if self.target != (0.0, 0.0):
                self.lease = now + LEASE_SECONDS

    def stop(self, reason='已请求停止；请观察实车确认'):
        with self.lock:
            self.target = (0.0, 0.0)
            self.pending_stop = max(self.pending_stop, STOP_FRAMES)
            self.next_tx = 0.0
            self.reason = reason

    def shutdown(self):
        with self.lock:
            self.enabled = False
            self.closing = True
            self.stop('正在发送零速帧并断开')

    def _expire(self, now):
        if self.target != (0.0, 0.0):
            if now >= self.deadline:
                self.stop('单次时间已到；松开后可再次按住')
            elif now >= self.lease:
                self.stop('操作刷新超时，已请求停止')

    def tick(self, link):
        """Called by the serial owner; max one bounded write per invocation."""
        with self.lock:
            now = self.clock()
            self._expire(now)
            moving = self.target != (0.0, 0.0)
            if now < self.next_tx or not (moving or self.pending_stop):
                return
            frame = encode_command(*self.target)
            # The lock makes stop and write ordered; no stale target after stop.
            written = link.write(frame)
            self.tx_bytes += written
            if written != len(frame):
                raise OSError('串口帧写入不完整，已取消运动。')
            self.tx_frames += 1
            self.last_tx = frame.hex(' ').upper()
            self.next_tx = self.clock() + PERIOD
            if not moving:
                self.pending_stop -= 1

    def receive(self, data):
        with self.lock:
            self.rx_bytes += len(data)
            self.rx_zero_bytes += data.count(0)
            self.last_rx = data[-48:].hex(' ').upper()
            self.last_rx_time = self.clock()
            frames = self.parser.feed(data)
            self.valid_frames += len(frames)
            if frames:
                self.telemetry = frames[-1]
                self.last_valid_time = self.clock()
            for frame in self.parser.sdo_frames:
                self.sdo_frames += 1
                self.last_sdo_time = self.clock()
                self._receive_sdo(frame, self.last_sdo_time)

    def _receive_sdo(self, frame, now):
        kind = frame.get('type', frame.get('kind'))
        for sample in frame['motors']:
            name = sample['name']
            if name not in self.motor_monitoring:
                continue
            row = self.motor_monitoring[name]
            if row['node_id'] is not None and row['node_id'] != sample['node_id']:
                # A changed wiring table must not combine two physical motors.
                row['fields'].clear()
                row['objects'].clear()
                row['last_dynamic_time'] = row['last_object_time'] = None
            row['node_id'] = sample['node_id']
            if kind == 'sdo_dynamic':
                row['last_dynamic_time'] = now
                for field_name, value in sample['fields'].items():
                    row['fields'][field_name] = dict(value, received_at=now)
            elif kind == 'sdo_object':
                row['last_object_time'] = now
                field_name = sample['field_name']
                row['objects'][field_name] = dict(sample, received_at=now)
                row['fields'][field_name] = dict(sample, received_at=now)

    def _monitoring_snapshot(self, now):
        rows = copy.deepcopy(self.motor_monitoring)
        for row in rows.values():
            last = row['last_dynamic_time']
            row['dynamic_age'] = None if last is None else max(0.0, now - last)
            for group in ('fields', 'objects'):
                for value in row[group].values():
                    age = max(0.0, now - value.pop('received_at'))
                    value['received_age'] = age
                    value['source_fresh'] = bool(value['fresh'])
                    value['fresh'] = bool(value['valid'] and value['fresh']
                                          and not value['unsupported']
                                          and age <= MONITOR_STALE_SECONDS)
        return rows

    def snapshot(self):
        with self.lock:
            now = self.clock()
            monitoring = self._monitoring_snapshot(now)
            chassis_velocity = resolve_chassis_velocity(
                self.telemetry,
                monitoring,
                wheel_diameter_m=self.wheel_diameter_m,
                gear_ratio=self.gear_ratio,
                wheel_spacing_m=self.wheel_spacing_m,
                axle_spacing_m=self.axle_spacing_m,
                use_sdo_velocity=self.use_sdo_velocity,
            )
            return dict(
                enabled=self.enabled, closing=self.closing,
                moving=self.target != (0.0, 0.0), reason=self.reason,
                target=self.target, remaining=max(0.0, self.deadline - now),
                tx_frames=self.tx_frames, tx_bytes=self.tx_bytes,
                rx_bytes=self.rx_bytes, rx_zero_bytes=self.rx_zero_bytes,
                valid_frames=self.valid_frames, last_tx=self.last_tx,
                last_rx=self.last_rx, telemetry=self.telemetry,
                rx_age=None if self.last_rx_time is None else now - self.last_rx_time,
                valid_age=None if self.last_valid_time is None else now - self.last_valid_time,
                sdo_frames=self.sdo_frames,
                sdo_age=None if self.last_sdo_time is None else now - self.last_sdo_time,
                motor_monitoring=monitoring,
                chassis_velocity=chassis_velocity,
            )

    def best_effort_stop(self, link, sleep=time.sleep):
        """Used on exceptions; retry zero writes independently, then close."""
        self.shutdown()
        errors = []
        for _ in range(STOP_FRAMES):
            try:
                if link.write(encode_command()) != 11:
                    raise OSError('零速帧写入不完整')
            except (OSError, ValueError) as exc:
                errors.append(str(exc))
            sleep(PERIOD)
        return errors
