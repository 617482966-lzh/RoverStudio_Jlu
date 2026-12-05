"""Execute current task/queue firmware checks, rather than old ISR structure."""
from pathlib import Path
import subprocess
import unittest

ROOT = Path(__file__).resolve().parents[1]
FIRMWARE = ROOT / 'car'

class FirmwareSerialTests(unittest.TestCase):
    def run_production_check(self, script):
        result = subprocess.run(
            ['node', str(FIRMWARE / 'scripts' / script)], cwd=FIRMWARE,
            capture_output=True, text=True, encoding='utf-8', timeout=60)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn('PASS:', result.stdout)

    def test_input_parser_takeover_and_timeout_execute_production_c(self):
        self.run_production_check('test-input.mjs')

    def test_feedback_frame_pack_and_uart_order_execute_production_c(self):
        self.run_production_check('test-serial-feedback.mjs')

    def test_legacy_firmware_source_remains_gbk(self):
        raw = (FIRMWARE / 'HARDWARE' / 'usartx.c').read_bytes()
        self.assertFalse(raw.startswith(b'\xef\xbb\xbf'))
        source = raw.decode('gbk')
        self.assertEqual(source.encode('gbk'), raw)
        self.assertIn('\u4e32\u53e3', source)

if __name__ == '__main__':
    unittest.main()