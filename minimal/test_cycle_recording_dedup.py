"""Real preview closure/history/pacing with inert peers; no model or process owner."""
from pathlib import Path
from types import SimpleNamespace as NS
from collections import defaultdict
import ast,copy,hashlib,importlib.util,json,os,pickle,sys
import pytest
from test_preview_partial_startup import staged

H=Path(__file__).resolve().parents[1]
CANDIDATE=H/'candidate'if(H/'candidate/src/teleop_v2').is_dir()else H/'neck-follow/candidate'
PREIMAGE=Path(os.environ.get('TELEOP_CYCLE_RECORDING_PREIMAGE',str(H/'qualification/evidence/rolling-evidence-20261026/before-cycle-dedup-v12/minimal/preview.py')))
spec=importlib.util.spec_from_file_location('dedup_real_owner_heap',CANDIDATE/'tools/owner_heap.py')
heap=importlib.util.module_from_spec(spec);spec.loader.exec_module(heap)

def function(path,name,namespace,method=False):
    tree=ast.parse(Path(path).read_text())
    found=next(n for n in ast.walk(tree)if isinstance(n,ast.FunctionDef)and n.name==name)
    exec(compile(ast.Module(body=[found],type_ignores=[]),str(path),'exec'),namespace)
    return namespace[name]

class Recorder:
    def __init__(self,events=None):self.descriptors=[];self.offers=[];self.failed=False;self.events=[]if events is None else events
    def stream(self,name,metadata):
        self.descriptors.append(dict(name=name,metadata=metadata));return len(self.descriptors)
    def offer(self,sid,raw):
        assert type(raw)is bytes
        self.events.append('offer');self.offers.append((sid,raw));return not self.failed

def history(monkeypatch,recorder,name='minimal-cycle-complete',max_record_bytes=16384):
    monkeypatch.setattr(heap,'_history_recorder',None)
    monkeypatch.setattr(heap,'_history_recorder_pid',None)
    heap.configure_history_recorder(recorder)
    return heap.FrozenHistory(max_records=50000,max_record_bytes=max_record_bytes,max_total_bytes=8*1024**2,name=name)

def pair():return json.loads(Path(__file__).with_name('cycle_recording_original_fixture.json').read_text())['sample_pairs'][1]

def environment(rows,recorder,complete=None,pacer=None):
    before=pair()['before'];events=recorder.events if recorder else []
    rt=NS(status_label=before['label'],supervisor=NS(channels={s:NS(reason=before['channel_reasons'][s])for s in ('left','right')}),
          operations=NS(phase=before['operation_phase'],reason=before['operation_reason']))
    if pacer is None:
        def finish(token,metrics):events.append('finish');return copy.deepcopy(complete)
        def wait(row):events.append('wait');row['publication_tail']={'not_streamed_until_next_cycle':True}
        pacer=NS(finish=finish,wait=wait)
    return dict(rows=rows,recorder=recorder,runtime=rt,
                records=NS(cycle=lambda metrics:events.append('beacon')),
                pacer=pacer,profiler=NS(end_cycle=lambda:events.append('profile')))

def metrics():return {k:copy.deepcopy(v)for k,v in pair()['before'].items()if k not in {'label','channel_reasons','operation_phase','operation_reason'}}

def test_actual_original_completed_fields_and_one_immutable_offer(monkeypatch):
    rec=Recorder();rows=history(monkeypatch,rec);ns=environment(rows,rec,pair()['complete'])
    completed=function(H/'minimal/preview.py','completed_cycle',ns);original=metrics();completed(original,(1,))
    assert [d['name']for d in rec.descriptors]==['minimal-cycle-complete']
    assert len(rec.offers)==1 and rec.events==['beacon','finish','offer','profile','wait']
    expected=pair()['complete'];saved=pickle.loads(rec.offers[0][1]);assert saved==expected
    assert all(saved[k]==v for k,v in pair()['before'].items())
    assert saved['final_revision']-saved['first_revision']==20 and saved['final_sample_ns']==expected['final_sample_ns']
    original['first_revision']=-1;rows[0]['channel_reasons']['left']='changed'
    assert rows[0]==saved and 'publication_tail'not in saved
    assert all(type(raw)is bytes for raw in rows._rows)

def test_exact_preimage_comparison_reduces_two_offers_to_one(monkeypatch):
    counts=[];payloads=[];serialized=[];total_bytes=[];debug_bytes=[];descriptors=[]
    for old in (True,False):
        rec=Recorder();rows=history(monkeypatch,rec,'preview-cycles'if old else 'minimal-cycle-complete')
        ns=environment(rows,rec,pair()['complete'])
        if old:ns['terminal_stream']=rec.stream('minimal-cycle-complete',{'encoding':'owned-pickle5'})
        fn=function(PREIMAGE if old else H/'minimal/preview.py','completed_cycle',ns)
        original_dumps=pickle.dumps;calls=[]
        with monkeypatch.context()as mp:
            def dumps(value,protocol):calls.append(1);return original_dumps(value,protocol=protocol)
            mp.setattr(pickle,'dumps',dumps);fn(metrics(),(1,))
        counts.append(len(rec.offers));serialized.append(len(calls));payloads.append(rec.offers[-1][1])
        total_bytes.append(sum(len(raw)for _,raw in rec.offers));debug_bytes.append(rows.total_bytes);descriptors.append(len(rec.descriptors))
    assert counts==serialized==[2,1]
    assert payloads[0]==payloads[1]
    report_dir=os.environ.get('TELEOP_CYCLE_RECORDING_REPORT_DIR')
    if report_dir:
        destination=Path(report_dir);destination.mkdir(parents=True,exist_ok=True)
        (destination/'REDUCTION.json').write_text(json.dumps(dict(
        scenario='Exact saved V15 completed row through preimage/postimage closures with real FrozenHistory and inert recorder.',
        original_offers=counts[0],new_offers=counts[1],original_serializations=serialized[0],new_serializations=serialized[1],
        original_descriptors=descriptors[0],new_descriptors=descriptors[1],
        original_offered_payload_bytes=total_bytes[0],new_offered_payload_bytes=total_bytes[1],
        original_debug_row_bytes=debug_bytes[0],new_debug_row_bytes=debug_bytes[1],
        original_completed_bytes=len(payloads[0]),new_completed_bytes=len(payloads[1]),exact_completed_bytes_equal=True,
        limitation='One-cycle pure comparison; no actual throughput, CPU, RSS or journal-saturation improvement claimed.'),indent=2)+'\n')

def test_debug_tail_retains64_immutable_rows_and_byte_budget(monkeypatch):
    rec=Recorder();rows=history(monkeypatch,rec);complete=pair()['complete'];fn=function(H/'minimal/preview.py','completed_cycle',environment(rows,rec,complete))
    for i in range(80):m=metrics();m['test_original_sequence']=i;fn(m,(i,))
    assert len(rec.offers)==80 and len(rows)==64 and rows[0]['test_original_sequence']==16
    assert rows.receipt()['window_replacements']==16 and rows.total_bytes<=2_097_152 and rows.dropped==0
    rows[0]['channel_reasons']['left']='tampered';assert rows[0]['channel_reasons']['left']!='tampered'

class BadPickle:
    def __reduce__(self):raise pickle.PicklingError('synthetic serialization rejection')

@pytest.mark.parametrize('failure',['serialization','oversize','offer'])
def test_failed_completed_row_has_no_fabricated_original_and_visible_history_loss(monkeypatch,failure):
    rec=Recorder();rows=history(monkeypatch,rec);fn=function(H/'minimal/preview.py','completed_cycle',environment(rows,rec,pair()['complete']))
    first=metrics();fn(first,(1,));prior=rows[0];old=len(rec.offers)
    row=metrics();row['original_sequence']=2
    if failure=='serialization':row['unserializable']=BadPickle()
    if failure=='oversize':row['oversize']='x'*16384
    if failure=='offer':rec.failed=True
    fn(row,(2,))
    assert rows.dropped==1
    if failure=='offer':
        assert len(rows)==2 and rows[0]==prior and rows[-1]['original_sequence']==2
        assert pickle.loads(rec.offers[-1][1])==rows[-1]
    else:assert list(rows)==[prior]
    assert len(rec.offers)==old+(failure=='offer') and rec.events[-1]=='wait'
    assert rows.receipt()['drops']==1

def test_finish_failure_keeps_beacon_without_completed_offer(monkeypatch):
    rec=Recorder();rows=history(monkeypatch,rec)
    def failed(*a):raise RuntimeError('finish failure')
    ns=environment(rows,rec,pacer=NS(finish=failed,wait=lambda _:pytest.fail('no wait after finish failure')))
    with pytest.raises(RuntimeError,match='finish failure'):function(H/'minimal/preview.py','completed_cycle',ns)(metrics(),(1,))
    assert rec.events==['beacon'] and not rec.offers and len(rows)==0

def test_nonrecording_path_preserves_preimage_fields_and_order():
    before=[];after=[]
    for old,rows in ((True,before),(False,after)):
        ns=environment(rows,None,pair()['complete']);ns['terminal_stream']=None
        function(PREIMAGE if old else H/'minimal/preview.py','completed_cycle',ns)(metrics(),(1,))
    assert before==after==[pair()['before']]

def test_existing_row_fields_win_same_key_finish_values_exactly_as_preimage(monkeypatch):
    rec=Recorder();rows=history(monkeypatch,rec);complete=pair()['complete']
    complete['final_sample_ns']=-1;complete['channel_reasons']={'left':'wrong','right':'wrong'}
    function(H/'minimal/preview.py','completed_cycle',environment(rows,rec,complete))(metrics(),(1,))
    assert rows[0]['final_sample_ns']==pair()['before']['final_sample_ns']
    assert rows[0]['channel_reasons']==pair()['before']['channel_reasons']

def test_nonrecording_finish_failure_preserves_prior_debug_row():
    rows=[]
    def failed(*a):raise RuntimeError('unrecorded finish failure')
    ns=environment(rows,None,pacer=NS(finish=failed,wait=lambda _:pytest.fail('unexpected wait')))
    with pytest.raises(RuntimeError,match='unrecorded finish failure'):
        function(H/'minimal/preview.py','completed_cycle',ns)(metrics(),(1,))
    assert rows==[pair()['before']]

def test_streamed_history_byte_bound_evicts_debug_without_losing_originals(monkeypatch):
    rec=Recorder();rows=history(monkeypatch,rec)
    row={'exact':'x'*600};size=len(pickle.dumps(row,protocol=5))
    rows.max_total_bytes=size*2
    for _ in range(3):assert rows.append(row)
    assert len(rec.offers)==3 and len(rows)==2 and rows.total_bytes==size*2
    assert rows.window_replacements==1 and rows.dropped==0

def test_only_selected_preview_regions_change():
    before=ast.parse(PREIMAGE.read_text());after=ast.parse((H/'minimal/preview.py').read_text())
    before.body=[node for node in before.body if not isinstance(node,ast.FunctionDef)or node.name!='main']
    after.body=[node for node in after.body if not isinstance(node,ast.FunctionDef)or node.name!='main']
    assert ast.dump(before,include_attributes=False)==ast.dump(after,include_attributes=False)

def test_real_cycle_pacer_publication_tail_passes_unchanged_integer_reader(monkeypatch):
    import pacing,timing_record
    filename,expected=json.loads((H/'minimal/configuration.json').read_text())['files'][0]
    profile_bytes=Path(filename).read_bytes()
    assert hashlib.sha256(profile_bytes).hexdigest()==expected
    raw=json.loads(profile_bytes)
    clock=NS(wall=1_000_000_000,cpu=100_000_000)
    class Time:
        monotonic_ns=staticmethod(lambda:clock.wall)
        thread_time_ns=staticmethod(lambda:clock.cpu)
        @staticmethod
        def sleep(seconds):clock.wall+=round(seconds*1e9)
    monkeypatch.setattr(pacing,'time',Time)
    pacer=pacing.CyclePacer(NS(raw=raw));rec=Recorder();rows=history(monkeypatch,rec)
    offer=rec.offer
    def publication(sid,raw):clock.wall+=2_000_000;clock.cpu+=2_000_000;return offer(sid,raw)
    rec.offer=publication
    fn=function(H/'minimal/preview.py','completed_cycle',environment(rows,rec,pacer=pacer))
    for i in range(3):
        token=pacer.begin();clock.wall+=10_000_000;clock.cpu+=8_000_000;fn(metrics(),token)
    saved=[pickle.loads(raw)for _,raw in rec.offers]
    assert saved[1]['previous_wait']['publication_tail_cpu_ns']==2_000_000
    assert pacer.previous_wait['publication_tail_cpu_ns']==2_000_000
    assert timing_record.audit_pacing(saved,pacer.previous_wait,raw)['original_integer_accounting']
    changed=copy.deepcopy(saved);changed[1]['previous_wait']['publication_tail_cpu_ns']-=1
    assert not timing_record.audit_pacing(changed,pacer.previous_wait,raw)['original_integer_accounting']

@pytest.mark.parametrize('damage',[None,'step_count','final_revision','final_sample','simulation_time','cycle_index'])
def test_unchanged_G4_cycle_consumer_checks_exact_step_and_acquisition_binding(monkeypatch,damage):
    rec=Recorder();rows=history(monkeypatch,rec);fn=function(H/'minimal/preview.py','completed_cycle',environment(rows,rec,pair()['complete']))
    fn(metrics(),(1,));row=rows[0];calls=[]
    last=dict(physics_revision=row['final_revision'],original_ns=row['final_sample_ns'],simulation_time_s=row['simulation_s'],
              owner_cycle_index=42,flags={'healthy':True})
    consumer=NS(current_cycle_count=20,current_cycle_index=42,current_cycle_supported=True,current_cycle_passive=False,
        last_physics=last,owner_checks=defaultdict(lambda:True),checked_collision_cycles=set(),collision_seen_cycles=0,
        collision_valid_cycles=set(),_cycle_collision_checks=lambda r:True,_source_bounds=lambda _:None,motion_last=None,
        timing=NS(push=lambda *a:calls.append(a)),owner_counts=defaultdict(int))
    if damage=='step_count':consumer.current_cycle_count=19
    if damage=='final_revision':row['final_revision']+=1
    if damage=='final_sample':row['final_sample_ns']+=1
    if damage=='simulation_time':row['simulation_s']+=.002
    if damage=='cycle_index':consumer.current_cycle_index+=1
    def need(value,message):
        if not value:raise ValueError(message)
    consume=function(H/'minimal/read_g4_campaign.py','_cycle_row',{'need':need})
    if damage:
        with pytest.raises(ValueError):consume(consumer,row)
        assert not calls
    else:
        consume(consumer,row);assert len(calls)==1 and calls[0][0]==pair()['complete'] and consumer.owner_counts['cycles']==1

@pytest.mark.parametrize('failure',['serialization','oversize','offer','finish'])
def test_actual_main_marks_history_rejections_incomplete_preserving_primary_error(monkeypatch,staged,failure):
    # Staged peers are the existing pure partial-startup fixture; replace only history/pacer injections.
    module=sys.modules['owner_heap'];module.FrozenHistory=heap.FrozenHistory;module.configure_history_recorder=heap.configure_history_recorder
    monkeypatch.setattr(heap,'_history_recorder',None);monkeypatch.setattr(heap,'_history_recorder_pid',None)
    original_factory=sys.modules['teleop_v2.stream_recording'].StreamingRecorder
    def factory(*a,**kw):
        rec=original_factory(*a,**kw);rec.offer=lambda *a:failure!='offer';return rec
    monkeypatch.setattr(sys.modules['teleop_v2.stream_recording'],'StreamingRecorder',factory)
    runtime_factory=sys.modules['runtime'].MinimalRuntime
    def runtime(*a,**kw):
        rt=runtime_factory(*a,**kw)
        rt.step=lambda **kw:dict(fake_metric=BadPickle()if failure=='serialization'else'x'*16384 if failure=='oversize'else 1)
        return rt
    monkeypatch.setattr(sys.modules['runtime'],'MinimalRuntime',runtime)
    if failure=='finish':
        cls=sys.modules['pacing'].CyclePacer
        def finish(*a):raise RuntimeError('primary finish failure')
        monkeypatch.setattr(cls,'finish',finish)
    import preview
    if failure=='finish':
        with pytest.raises(RuntimeError,match='primary finish failure'):preview.main()
    else:assert preview.main()==0
    result=json.loads((staged.output/'preview-result.json').read_text())
    assert result['evidence_incomplete']is True and result['cleanup_errors']==[]
    if failure=='finish':assert result['error']=="RuntimeError('primary finish failure')"
    else:assert result['cycle_history']['drops']>0 and 'error'not in result
    cycles=json.loads((staged.output/'cycles.json').read_text())
    if failure=='offer':assert cycles and all(row['fake_metric']==1 for row in cycles)
    else:assert cycles==[]

def test_actual_main_history_constructor_failure_does_not_mask_primary_or_cleanup(monkeypatch,staged):
    def failed(**kw):raise ValueError('primary history startup failure')
    monkeypatch.setattr(sys.modules['owner_heap'],'FrozenHistory',failed)
    import preview
    with pytest.raises(ValueError,match='primary history startup failure'):preview.main()
    result=json.loads((staged.output/'preview-result.json').read_text())
    assert result['error']=="ValueError('primary history startup failure')" and result['evidence_incomplete']is True
    assert result['cleanup_errors']==[] and set(staged.closed)=={'recorder','journals'}
    assert result['cycle_history']is None and not(staged.output/'ready.json').exists()
