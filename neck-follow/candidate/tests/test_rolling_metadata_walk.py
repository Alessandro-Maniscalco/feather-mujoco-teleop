"""Pure storage races around producer atomics; no owner or model processes."""
from pathlib import Path
import json,os,stat
import pytest
import teleop_v2.rolling_evidence as rolling
from test_rolling_evidence import Fixture

def ordered_walk(monkeypatch,root,paths):
    original=Path.rglob
    monkeypatch.setattr(Path,'rglob',lambda path,pattern:iter(paths)if path==root else original(path,pattern))

@pytest.mark.parametrize('stream',rolling.STREAMS)
@pytest.mark.parametrize('name',['state.json','000001.json','1000000.json'])
def test_known_producer_rename_charges_installed_destination_even_if_already_counted(tmp_path,monkeypatch,stream,name):
    root=tmp_path/'rolling';directory=root/stream;directory.mkdir(parents=True)
    destination=directory/name;destination.write_bytes(b'old'*7)
    temporary=directory/(name+'.tmp');temporary.write_bytes(b'new'*19)
    ordered_walk(monkeypatch,root,[directory,destination,temporary])
    original=Path.stat
    def renamed(path,*args,**kwargs):
        if path==temporary and temporary.name not in fired:
            fired.add(temporary.name);os.replace(temporary,destination)
        return original(path,*args,**kwargs)
    fired=set();monkeypatch.setattr(Path,'stat',renamed)
    assert rolling.metadata_bytes(root)==21+57
    assert destination.read_bytes()==b'new'*19

@pytest.mark.parametrize('stage',[1,2])
@pytest.mark.parametrize('name',['state.json','000001.json'])
def test_both_checkpoint_walks_survive_exact_producer_rename(tmp_path,monkeypatch,stage,name):
    f=Fixture(tmp_path,monkeypatch);f.add(0)
    temporary=f.root/'browser'/(name+'.tmp')
    if name=='state.json':
        payload=rolling.load(f.root/'browser/state.json')
    else:
        payload=dict(rolling.load(f.root/'browser/000000.json'),index=1,name='000001.raw')
        raw=f.dirs['browser']/payload['name'];raw.write_bytes(b'future closed original')
        payload.update(bytes=raw.stat().st_size,sha256=rolling.sha(raw))
    encoded=json.dumps(payload,separators=(',',':')).encode()+bytes([10])
    temporary.write_bytes(encoded)
    destination=temporary.with_name(name);original=Path.stat;seen=0
    def renamed(path,*args,**kwargs):
        nonlocal seen
        if path==temporary:
            seen+=1
            if seen==stage:os.replace(temporary,destination)
        return original(path,*args,**kwargs)
    monkeypatch.setattr(Path,'stat',renamed)
    assert f.checkpoint()
    assert seen>=stage and destination.read_bytes()==encoded
    assert all((d/'000000.raw').exists()for d in f.dirs.values())
    head=rolling.load(f.root/'checkpoint.json')
    rolling.atomic(f.root/'close.json',dict(schema='rolling-evidence-close-v1',complete=True,checkpoint=head,observer_counters={k:0 for k in rolling.COUNTER_KEYS},chunks=f.join.indices))
    assert rolling.read_summary(f.root,f.join.binding)['complete']

@pytest.mark.parametrize('relative',['browser/other.json.tmp','browser/123.json.tmp',
    'browser/0000000.json.tmp','browser/000001x.json.tmp','browser/١٢٣٤٥٦.json.tmp',
    'unknown/state.json.tmp','state.json.tmp','checkpoint-000000.json.tmp',
    'browser/nested/state.json.tmp','browser/000001.json'])
def test_unknown_temp_and_missing_committed_metadata_never_become_zero(tmp_path,monkeypatch,relative):
    root=tmp_path/'rolling';path=root/relative;path.parent.mkdir(parents=True)
    ordered_walk(monkeypatch,root,[path])
    with pytest.raises(FileNotFoundError):rolling.metadata_bytes(root)

@pytest.mark.parametrize('damage',['missing','directory','permission'])
def test_known_missing_temp_requires_available_regular_destination(tmp_path,monkeypatch,damage):
    root=tmp_path/'rolling';directory=root/'browser';directory.mkdir(parents=True)
    temporary=directory/'state.json.tmp';destination=directory/'state.json'
    if damage=='directory':destination.mkdir()
    elif damage=='permission':
        destination.write_bytes(b'original');original=Path.stat
        def denied(path,*args,**kwargs):
            if path==destination:raise PermissionError('injected destination access')
            return original(path,*args,**kwargs)
        monkeypatch.setattr(Path,'stat',denied)
    ordered_walk(monkeypatch,root,[temporary])
    error={'missing':FileNotFoundError,'directory':ValueError,'permission':PermissionError}[damage]
    with pytest.raises(error):rolling.metadata_bytes(root)

def test_permission_error_on_staging_file_is_not_misclassified_as_rename(tmp_path,monkeypatch):
    root=tmp_path/'rolling';directory=root/'browser';directory.mkdir(parents=True)
    temporary=directory/'state.json.tmp';temporary.write_bytes(b'present')
    ordered_walk(monkeypatch,root,[temporary]);original=Path.stat
    def denied(path,*args,**kwargs):
        if path==temporary:raise PermissionError('injected staging access')
        return original(path,*args,**kwargs)
    monkeypatch.setattr(Path,'stat',denied)
    with pytest.raises(PermissionError):rolling.metadata_bytes(root)

def test_one_stat_per_ordinary_entry_and_live_temp_is_counted(tmp_path,monkeypatch):
    root=tmp_path/'rolling';directory=root/'browser';directory.mkdir(parents=True)
    files=[directory/'state.json',directory/'state.json.tmp',root/'checkpoint-000000.json']
    for i,p in enumerate(files):p.write_bytes(b'x'*(i+1))
    ordered_walk(monkeypatch,root,[directory,*files]);original=Path.stat;calls={}
    def observed(path,*args,**kwargs):
        calls[path]=calls.get(path,0)+1;return original(path,*args,**kwargs)
    monkeypatch.setattr(Path,'stat',observed)
    assert rolling.metadata_bytes(root)==6
    assert calls=={p:1 for p in [directory,*files]}

@pytest.mark.parametrize('offset,allowed',[(-1,True),(0,True),(1,False)])
def test_post_checkpoint64MiB_bound_remains_exact(tmp_path,monkeypatch,offset,allowed):
    f=Fixture(tmp_path,monkeypatch);f.add(0);original=rolling.metadata_bytes;calls=0
    def measured(root):
        nonlocal calls
        calls+=1
        return original(root)if calls==1 else 64*1024**2+offset
    monkeypatch.setattr(rolling,'metadata_bytes',measured)
    if allowed:assert f.checkpoint()
    else:
        with pytest.raises(RuntimeError,match='durable_summary_bound_exhausted'):f.checkpoint()
        assert rolling.load(f.root/'failure.json')['reason']=='durable_summary_bound_exhausted'
    assert all((d/'000000.raw').exists()for d in f.dirs.values())

def test_conservative_rename_charge_can_exhaust_precommit_budget_without_eviction(tmp_path,monkeypatch):
    f=Fixture(tmp_path,monkeypatch);f.add(0)
    monkeypatch.setattr(rolling,'metadata_bytes',lambda root:53*1024**2)
    with pytest.raises(RuntimeError,match='durable_summary_bound_exhausted'):f.checkpoint()
    assert not (f.root/'checkpoint.json').exists()
    assert all((d/'000000.raw').exists()for d in f.dirs.values())

@pytest.mark.parametrize('damage',['missing','corrupt','symlink'])
def test_committed_raw_integrity_stays_strict(tmp_path,damage):
    root=tmp_path/'raw';root.mkdir();path=root/'000001.raw';path.write_bytes(b'original')
    row=dict(name=path.name,bytes=8,sha256=rolling.sha(path))
    assert rolling.checked_path(root,row)==path
    if damage=='missing':path.unlink()
    elif damage=='corrupt':path.write_bytes(b'changed!')
    else:
        path.unlink();other=tmp_path/'outside';other.write_bytes(b'original');path.symlink_to(other)
    with pytest.raises((ValueError,FileNotFoundError)):rolling.checked_path(root,row)

def test_original_caps_and_reserve_profile_unchanged():
    assert rolling.SUMMARY_CAP==64*1024**2 and rolling.RAW_CAP==512*1024**2
    assert rolling.LIMITS==dict(owner=384*1024**2,journal=64*1024**2,browser=64*1024**2)
    task=next(p for p in Path(__file__).resolve().parents if(p/'minimal/g4_rolling_retention.json').is_file())
    profile=json.loads((task/'minimal/g4_rolling_retention.json').read_text())
    assert profile['reserve_bytes']==8*1024**3
    assert profile['raw_ring_bytes']==512*1024**2 and profile['metadata_allowance_bytes']==64*1024**2
