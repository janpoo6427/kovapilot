#!/usr/bin/env python3
"""Generate an UNVALIDATED C4 installer candidate by replacing reserved strings only.
No installer execution or publication. Pinned public response, not an attestation of build provenance.
"""
import hashlib
import json
from pathlib import Path
import struct
import sys

TEMPLATE_SHA256 = 'bb7a3a760371754e92755a0d3e7f525dd99219df8c248a95dc4cf8ced629cf55'
SLOTS = ((830740, b'https://github.com/commaai/openpilot.git?' + b' ' * 64,
          b'https://github.com/janpoo6427/kovapilot.git'),
         (830846, b'release-mici?' + b' ' * 60, b'release'))

def generate(original):
    if hashlib.sha256(original).hexdigest() != TEMPLATE_SHA256:
        raise ValueError('Unexpected template hash; review new template before use')
    if original[:6] != b'\x7fELF\x02\x01' or struct.unpack_from('<H', original, 18)[0] != 183:
        raise ValueError('Expected little-endian ELF64 AArch64')
    output = bytearray(original)
    allowed = set()
    for offset, old, value in SLOTS:
        if original[offset:offset + len(old)] != old or original.count(old) != 1:
            raise ValueError('Template slot mismatch')
        if original[offset + len(old)] != 0 or b'?' in value or b'\0' in value:
            raise ValueError('Unexpected slot terminator/value')
        replacement = (value + b'?').ljust(len(old), b' ')
        if len(replacement) != len(old):
            raise ValueError('Value exceeds slot')
        output[offset:offset + len(old)] = replacement
        allowed.update(range(offset, offset + len(old)))
    changed = [i for i, (a, b) in enumerate(zip(original, output)) if a != b]
    assert len(output) == len(original) and set(changed) <= allowed
    return bytes(output), changed

if __name__ == '__main__':
    source, target = map(Path, sys.argv[1:])
    manifest_path = target.with_suffix('.json')
    if target.exists() or manifest_path.exists():
        raise FileExistsError('Output or companion manifest already exists')
    data, changed = generate(source.read_bytes())
    with target.open('xb') as f:
        f.write(data)
    manifest = {
        'status': 'candidate-not-device-validated',
        'template_url': 'https://installer.comma.ai/commaai/release-mici',
        'headers': {'User-Agent': 'AGNOSSetup-20.6', 'X-openpilot-device-type': 'mici'},
        'template_sha256': TEMPLATE_SHA256,
        'sha256': hashlib.sha256(data).hexdigest(), 'bytes': len(data),
        'changed_bytes': len(changed), 'changed_regions': [[o, len(old)] for o, old, _ in SLOTS],
        'repository': 'https://github.com/janpoo6427/kovapilot.git', 'branch': 'release',
        'warning': 'Only reserved string bytes changed. Runtime, OS compatibility and installation are not validated.',
    }
    with manifest_path.open('x') as f:
        f.write(json.dumps(manifest, indent=2) + '\n')
    print(json.dumps(manifest, indent=2))
