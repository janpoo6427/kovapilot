#!/usr/bin/env python3
"""Download pinned official template; never execute it or overwrite a file."""
import hashlib
from pathlib import Path
import urllib.request
from build_direct_installer import TEMPLATE_SHA256

URL = 'https://installer.comma.ai/commaai/release-mici'
SIZE = 2051392


def main():
    request = urllib.request.Request(URL, headers={
        'User-Agent': 'AGNOSSetup-20.6', 'X-openpilot-device-type': 'mici',
    })
    with urllib.request.urlopen(request, timeout=30) as response:
        if response.status != 200 or not response.url.startswith('https://'):
            raise ValueError('Expected HTTPS 200 response')
        data = response.read(SIZE + 1)
    if len(data) != SIZE or hashlib.sha256(data).hexdigest() != TEMPLATE_SHA256:
        raise ValueError('Template size/hash changed; manual review required')
    target = Path(__file__).parent / 'official-template.elf'
    with target.open('xb') as output:
        output.write(data)
    print(f'{TEMPLATE_SHA256}  {target.name}')


if __name__ == '__main__':
    main()
