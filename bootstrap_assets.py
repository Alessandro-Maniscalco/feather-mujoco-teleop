"""Verify external Feather model assets and create the local, ignored manifest."""
import argparse
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent
PROFILES = ROOT / 'neck-follow/candidate/profiles'


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as source:
        for block in iter(lambda: source.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model-root', required=True, type=Path)
    parser.add_argument('--collision-profile', required=True, type=Path)
    args = parser.parse_args()
    model = args.model_root.resolve(strict=True)
    collision = args.collision_profile.resolve(strict=True)
    expected = json.loads((PROFILES / 'external-assets.json').read_text())
    files = {}
    for name, sha in expected['files'].items():
        if name == 'collision_parts.json':
            path = collision
        elif name.startswith('model/') and '..' not in Path(name).parts:
            path = model / name.removeprefix('model/')
        else:
            raise ValueError('invalid asset name: ' + name)
        if not path.is_file() or digest(path) != sha:
            raise ValueError('missing or mismatched asset: ' + name)
        files[str(path)] = sha
    result = {'schema': 'teleop-v2-model-manifest-v1', 'model_root': str(model),
              'collision_profile': str(collision), 'files': files,
              'note': 'Locally generated after verifying the declared asset SHA256 values.'}
    dest = PROFILES / 'model-manifest.json'
    payload = json.dumps(result, indent=2) + '\n'
    if dest.exists() and dest.read_text() != payload:
        raise ValueError('existing local manifest differs; inspect it before replacing')
    dest.write_text(payload)
    print('Verified', len(files), 'assets; wrote', dest)


if __name__ == '__main__':
    main()
