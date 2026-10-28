"""Broker preallocation and filesystem admission, no model inference."""
import hashlib,json,os
from pathlib import Path
import sys
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'qualification'))
from analysis_mcp import snapshot,_bounded_file


def manifest(root,files):
    (root/'manifest.json').write_text(json.dumps({'files':files}))


def test_snapshot_retains_owned_exact_nested_bytes_and_detects_hash_mismatch(tmp_path):
    data=b'{"measured":1}';(tmp_path/'nested').mkdir();(tmp_path/'nested/evidence').write_bytes(data)
    manifest(tmp_path,{'nested/evidence':hashlib.sha256(data).hexdigest()})
    saved=snapshot(tmp_path);(tmp_path/'nested/evidence').write_bytes(b'changed')
    assert saved=={'nested/evidence':data}
    with pytest.raises(ValueError,match='hash mismatch'):snapshot(tmp_path)


@pytest.mark.parametrize('kind',('large','fifo','directory'))
def test_file_type_or_size_rejected_before_any_read(tmp_path,monkeypatch,kind):
    target=tmp_path/'item'
    if kind=='large':target.write_bytes(b'x'*1025)
    elif kind=='fifo':os.mkfifo(target)
    else:target.mkdir()
    directory=os.open(tmp_path,os.O_RDONLY|os.O_DIRECTORY)
    try:
        monkeypatch.setattr(os,'read',lambda *args:pytest.fail('inadmissible file was read'))
        with pytest.raises(ValueError,match='bounded regular'):_bounded_file(directory,('item',),1024)
    finally:os.close(directory)


def test_manifest_size_and_count_bounds_apply_before_evidence_files_open(tmp_path):
    (tmp_path/'manifest.json').write_bytes(b'x'*65537)
    with pytest.raises(ValueError,match='bounded regular'):snapshot(tmp_path)
    manifest(tmp_path,{str(i):'0'*64 for i in range(65)})
    with pytest.raises(ValueError,match='file count'):snapshot(tmp_path)


def test_symlink_leaf_and_ancestor_rejected_even_when_target_is_inside_bundle(tmp_path):
    (tmp_path/'real').mkdir();(tmp_path/'real/file').write_bytes(b'a')
    (tmp_path/'link').symlink_to('real',target_is_directory=True)
    (tmp_path/'leaf').symlink_to('real/file')
    for name in ('link/file','leaf'):
        manifest(tmp_path,{name:hashlib.sha256(b'a').hexdigest()})
        with pytest.raises(OSError):snapshot(tmp_path)


@pytest.mark.parametrize('name',('../outside','/absolute','./tool.py','./manifest.json',''))
def test_reserved_or_escaping_paths_cannot_enter_snapshot(tmp_path,name):
    manifest(tmp_path,{name:'0'*64})
    with pytest.raises(ValueError,match='path'):snapshot(tmp_path)


def test_file_growth_read_is_bounded_before_join_or_hash(tmp_path,monkeypatch):
    (tmp_path/'growing').write_bytes(b'')
    directory=os.open(tmp_path,os.O_RDONLY|os.O_DIRECTORY);requests=[]
    def growing(fd,count):requests.append(count);return b'x'*count
    try:
        monkeypatch.setattr(os,'read',growing)
        with pytest.raises(ValueError,match='byte limit'):_bounded_file(directory,('growing',),100)
    finally:os.close(directory)
    assert requests==[101]
