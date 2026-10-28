import hashlib
import io
import tarfile

import pytest

from bootstrap_decisions import restore


def archive(tmp_path):
    path = tmp_path / 'inputs.tar.xz'
    contents = {'docs/a.md': b'first', 'docs/b.md': b'second'}
    with tarfile.open(path, 'w:xz') as out:
        for name, data in contents.items():
            member = tarfile.TarInfo(name)
            member.size = len(data)
            out.addfile(member, io.BytesIO(data))
    hashes = {name: hashlib.sha256(data).hexdigest() for name, data in contents.items()}
    return path, contents, hashes, hashlib.sha256(path.read_bytes()).hexdigest()


def test_restore_is_verified_and_idempotent(tmp_path):
    path, contents, hashes, digest = archive(tmp_path)
    dest = tmp_path / 'destination'
    (dest / 'docs').mkdir(parents=True)
    assert restore(path, dest, hashes, digest) == 2
    assert restore(path, dest, hashes, digest) == 2
    assert all((dest / name).read_bytes() == data for name, data in contents.items())


def test_bad_archive_or_existing_file_does_not_overwrite(tmp_path):
    path, _, hashes, digest = archive(tmp_path)
    dest = tmp_path / 'destination'
    (dest / 'docs').mkdir(parents=True)
    with pytest.raises(ValueError, match='archive SHA256 mismatch'):
        restore(path, dest, hashes, '0' * 64)
    assert list((dest / 'docs').iterdir()) == []
    (dest / 'docs/b.md').write_bytes(b'other')
    with pytest.raises(ValueError, match='existing decision differs'):
        restore(path, dest, hashes, digest)
    assert not (dest / 'docs/a.md').exists()
    assert (dest / 'docs/b.md').read_bytes() == b'other'
