"""Restore losslessly compressed large USD payloads before opening the scene."""
import gzip
import hashlib
import json
import os
from pathlib import Path
import tempfile


def ensure_payloads():
    root = Path(__file__).resolve().parent
    manifest = json.loads((root / 'package_manifest.json').read_text())
    for name, spec in manifest.get('compressed_payloads', {}).items():
        target = (root / name).resolve()
        archive = (root / spec['archive']).resolve()
        if not target.is_relative_to(root) or not archive.is_relative_to(root):
            raise ValueError('Payload paths must stay inside the package')
        if target.is_file():
            continue  # Preserve deliberate local rebuilds; verify_package checks hashes.
        if hashlib.sha256(archive.read_bytes()).hexdigest() != manifest['files'][spec['archive']]:
            raise ValueError('Archive checksum mismatch; run git lfs pull')
        target.parent.mkdir(parents=True, exist_ok=True)
        digest = hashlib.sha256()
        size = 0
        with tempfile.NamedTemporaryFile(dir=target.parent, delete=False) as out:
            temp = Path(out.name)
            try:
                with gzip.open(archive, 'rb') as src:
                    while chunk := src.read(1024 * 1024):
                        size += len(chunk)
                        if size > spec['bytes']:
                            raise ValueError('Unexpected decompressed payload size')
                        digest.update(chunk)
                        out.write(chunk)
                if size != spec['bytes'] or digest.hexdigest() != spec['sha256']:
                    raise ValueError('Decompressed USD checksum mismatch')
                out.flush()
                os.replace(temp, target)
            finally:
                temp.unlink(missing_ok=True)
        print('Restored', name, flush=True)


if __name__ == '__main__':
    ensure_payloads()
