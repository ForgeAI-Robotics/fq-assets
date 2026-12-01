"""Verify downloaded payload bytes, including every Git LFS object."""
from pathlib import Path
import hashlib
import json
import argparse

parser = argparse.ArgumentParser()
parser.add_argument('--extract', action='store_true', help='Restore compressed USD before verification')
args = parser.parse_args()
if args.extract:
    from prepare_payloads import ensure_payloads
    ensure_payloads()

root = Path(__file__).resolve().parent
manifest = json.loads((root / 'package_manifest.json').read_text())
errors = []
for name, expected in manifest['files'].items():
    path = (root / name).resolve()
    if not path.is_relative_to(root) or not path.is_file():
        errors.append(name + ': missing or outside package')
    elif hashlib.sha256(path.read_bytes()).hexdigest() != expected:
        errors.append(name + ': checksum mismatch; check Git LFS hydration')
if errors:
    raise SystemExit('\n'.join(errors))
for name, spec in manifest.get('compressed_payloads', {}).items():
    path = root / name
    if path.exists() and hashlib.sha256(path.read_bytes()).hexdigest() != spec['sha256']:
        raise SystemExit(name + ': extracted payload checksum mismatch')
print('Verified', len(manifest['files']), 'package files')
