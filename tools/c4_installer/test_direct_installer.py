import hashlib
from pathlib import Path
import struct
import unittest
import subprocess
import tempfile
import sys
import json
from unittest.mock import patch
import build_direct_installer as build

BASE = Path(__file__).parent

class InstallerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.template = (BASE / 'official-template.elf').read_bytes()
    def test_expected_output(self):
        result, changed = build.generate(self.template)
        self.assertEqual(hashlib.sha256(result).hexdigest(), 'cda9a7639010846f385f8aaf0ff1d0be0e893f9cdde362e7f92f01b2b6bde4f7')
        self.assertEqual(len(changed), 31)
        self.assertEqual(len(result), len(self.template))
    def test_only_reserved_bytes(self):
        result, _ = build.generate(self.template)
        allowed = {i for offset, old, _ in build.SLOTS for i in range(offset, offset + len(old))}
        self.assertTrue(all(a == b for i, (a, b) in enumerate(zip(self.template, result)) if i not in allowed))
    def test_slot_values_and_terminators(self):
        result, _ = build.generate(self.template)
        for offset, old, expected in build.SLOTS:
            self.assertEqual(result[offset:offset + len(old)].split(b'?')[0], expected)
            self.assertEqual(result[offset + len(old)], 0)
    def test_program_headers_unchanged(self):
        result, _ = build.generate(self.template)
        start = struct.unpack_from('<Q', result, 32)[0]
        size, count = struct.unpack_from('<HH', result, 54)
        self.assertEqual(result[start:start + size * count], self.template[start:start + size * count])
    def test_reject_truncated(self):
        with self.assertRaises(ValueError): build.generate(self.template[:-1])
    def test_reject_corruption(self):
        value = bytearray(self.template); value[100] ^= 1
        with self.assertRaises(ValueError): build.generate(bytes(value))
    def test_reject_wrong_arch_even_with_matching_digest(self):
        value = bytearray(self.template); struct.pack_into('<H', value, 18, 62)
        with patch.object(build, 'TEMPLATE_SHA256', hashlib.sha256(value).hexdigest()):
            with self.assertRaises(ValueError): build.generate(bytes(value))
    def test_reject_wrong_slot_even_with_matching_digest(self):
        value = bytearray(self.template); value[build.SLOTS[0][0]] ^= 1
        with patch.object(build, 'TEMPLATE_SHA256', hashlib.sha256(value).hexdigest()):
            with self.assertRaises(ValueError): build.generate(bytes(value))

    def test_cli_creates_manifest_and_refuses_overwrite(self):
        with tempfile.TemporaryDirectory() as td:
            target = Path(td) / 'candidate.elf'
            command = [sys.executable, str(BASE / 'build_direct_installer.py'), str(BASE / 'official-template.elf'), str(target)]
            self.assertEqual(subprocess.run(command, capture_output=True).returncode, 0)
            manifest = json.loads(target.with_suffix('.json').read_text())
            self.assertEqual(manifest['sha256'], hashlib.sha256(target.read_bytes()).hexdigest())
            before = target.read_bytes()
            self.assertNotEqual(subprocess.run(command, capture_output=True).returncode, 0)
            self.assertEqual(target.read_bytes(), before)

    def test_cli_preserves_existing_manifest(self):
        with tempfile.TemporaryDirectory() as td:
            target = Path(td) / 'candidate.elf'
            target.with_suffix('.json').write_text('preserve-me')
            command = [sys.executable, str(BASE / 'build_direct_installer.py'), str(BASE / 'official-template.elf'), str(target)]
            self.assertNotEqual(subprocess.run(command, capture_output=True).returncode, 0)
            self.assertFalse(target.exists())
            self.assertEqual(target.with_suffix('.json').read_text(), 'preserve-me')

if __name__ == '__main__': unittest.main(verbosity=2)
