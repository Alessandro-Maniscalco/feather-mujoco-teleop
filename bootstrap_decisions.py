"""Restore exact private decision inputs required by qualification recording."""
import argparse
import hashlib
import json
from pathlib import Path
import tarfile

ROOT = Path(__file__).resolve().parent
ARCHIVE_SHA256 = '9f68a1598eaae4acebb3135afd07f05091d56b03cce2a413c6e028c7981986ea'


def restore(archive, root, expected, archive_sha256):
    raw = Path(archive).read_bytes()
    if hashlib.sha256(raw).hexdigest() != archive_sha256:
        raise ValueError('decision archive SHA256 mismatch')
    payload = {}
    with tarfile.open(archive, 'r:xz') as source:
        members = source.getmembers()
        if len(members) != len(expected) or {m.name for m in members} != set(expected):
            raise ValueError('decision archive member mismatch')
        for member in members:
            path = Path(member.name)
            if not member.isfile() or len(path.parts) != 2 or path.parts[0] != 'docs' or path.name != path.parts[1]:
                raise ValueError('invalid decision archive member')
            data = source.extractfile(member).read()
            if hashlib.sha256(data).hexdigest() != expected[member.name]:
                raise ValueError('decision member SHA256 mismatch: ' + member.name)
            payload[member.name] = data
    for name, data in payload.items():
        dest = root / name
        if dest.is_symlink() or (dest.exists() and dest.read_bytes() != data):
            raise ValueError('existing decision differs: ' + name)
    for name, data in payload.items():
        dest = root / name
        if not dest.exists():
            with dest.open('xb') as output:
                output.write(data)
    return len(payload)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--archive', type=Path, required=True)
    args = parser.parse_args()
    expected = json.loads((ROOT / 'qualification-decisions.json').read_text())['files']
    count = restore(args.archive, ROOT, expected, ARCHIVE_SHA256)
    print('Verified', count, 'private decision inputs for qualification recording.')


if __name__ == '__main__':
    main()
