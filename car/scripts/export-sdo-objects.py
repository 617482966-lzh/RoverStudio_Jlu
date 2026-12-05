"""Export the firmware SDO object catalog for host decoding; use --check in CI."""
from pathlib import Path
import argparse
import json
import re

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / 'car/BALANCE/can_sdo_objects.def'
TARGET = ROOT / 'protocol/motor_sdo_objects.json'
UNITS = {
    'POSITION': ('count', 1), 'VELOCITY': ('rpm', .1),
    'CURRENT': ('A', 1 / 2000), 'VOLTAGE': ('V', 1 / 327),
    'TEMPERATURE': ('degC', 1), 'PWM': ('percent', 100 / 32768),
    'TARGET_VELOCITY': ('rpm', 1), 'TARGET_POSITION': ('count', 1),
    'PROFILE_VELOCITY': ('rpm', 1), 'PROFILE_ACCELERATION': ('rpm/s', 1),
    'SPEED_KP': ('ratio', .001), 'SPEED_KI': ('ms', 1),
    'VELOCITY_FEEDFORWARD': ('V/KRPM', 1 / 327),
    'MAX_CURRENT': ('mA_config', 1), 'BATTERY_LEVEL': ('percent', 10),
    'MIN_POSITION': ('count', 1), 'MAX_POSITION': ('count', 1),
    'POSITION_ALTERNATE': ('count', 1), 'INCREMENT_POSITION': ('count', 1),
    'HEARTBEAT_PRODUCER': ('ms', 1),
}


def catalog():
    objects = []
    pattern = r'SDO_OBJECT\(\s*(\w+)\s*,\s*(0x[0-9A-Fa-f]+)\s*,\s*(\d+)\s*,\s*(\d+)\s*,\s*(\d+)\s*\)'
    for name, index, sub, width, signed in re.findall(pattern, SOURCE.read_text()):
        unit, scale = UNITS.get(name, ('raw', 1))
        objects.append(dict(id=len(objects), name=name, index=int(index, 16),
                            subindex=int(sub), width=int(width), is_signed=bool(int(signed)),
                            unit=unit, scale=scale,
                            rate_group='dynamic_10hz' if len(objects) < 12 else 'slow_rotating'))
    if len(objects) != 47:
        raise ValueError('Protocol v1 requires 47 objects; update firmware and host together.')
    return dict(version=1, dynamic_count=12, objects=objects)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true')
    args = parser.parse_args()
    result = catalog()
    if args.check:
        if json.loads(TARGET.read_text(encoding='utf-8')) != result:
            raise SystemExit('Host SDO catalog differs from firmware; rerun this exporter.')
        print('PASS: host/firmware SDO catalog agrees (47 objects).')
    else:
        TARGET.parent.mkdir(exist_ok=True)
        TARGET.write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
        print(TARGET)
