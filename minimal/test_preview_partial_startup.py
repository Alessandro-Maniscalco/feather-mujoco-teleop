"""Call actual preview.main with inert staged peers; no model/process/IO services."""
from pathlib import Path
from types import ModuleType,SimpleNamespace as NS
import importlib.util,json,os,sys
import pytest
import preview
MAIN=Path(__file__).resolve().parents[1]

class History(list):
    dropped=7
    def __init__(self,*a,**kw):super().__init__()
    def receipt(self):return dict(dropped=self.dropped,kind='fake-history')

@pytest.fixture
def staged(monkeypatch,tmp_path):
    state=NS(fail=None,close_fail=None,closed=[],created=[],snapshots=[],counter=0)
    def stage(name,value):
        state.created.append(name)
        if state.fail==name:raise RuntimeError('journal_archive_startup' if name=='journals' else 'startup:'+name)
        return value
    def close(name,value):
        state.closed.append(name)
        if state.close_fail==name:raise RuntimeError('close:'+name)
        return value
    def module(name,**members):
        value=ModuleType(name);value.__dict__.update(members);monkeypatch.setitem(sys.modules,name,value);return value
    class Clock:
        def monotonic(self):state.counter+=1;return state.counter
        def monotonic_ns(self):return state.counter*1_000_000_000
    monkeypatch.setattr(preview,'time',Clock())
    monkeypatch.setattr(preview.signal,'signal',lambda *a:None)
    budget=dict(schema='minimal-g4-rolling-retention-v1',retention_mode='rolling60',owner_ring_capacity=1536,journal_ring_capacity=512,
        originals_quota_bytes=512*1024**2,journals_quota_bytes=64*1024**2,segment_bytes=1024,
        browser_retained_allowance_bytes=32*1024**2,metadata_allowance_bytes=64*1024**2,reserve_bytes=8*1024**3)
    state.budget=budget
    module('attended',retention_budget=lambda a:budget,attended_diagnostic_retention_budget=lambda a:None,
        attended_diagnostic_retention_identity=lambda *a:None)
    module('teleop_v2.lifetime',ensure_owned_scope=lambda:'fake-scope')
    profile=NS(raw={})
    cfg=NS(identity='fake-configuration',motion_policy='fake-policy',load=lambda:(profile,))
    state.configuration=cfg
    runtime=NS(configuration=cfg,profile=NS(raw={}),stats={},faults=[],status_label='Disabled',
        operations=NS(phase='idle',reason='none'),collision_hold=False,collision_coverage=None,collision_sample=None,
        last_observation=NS(revision=1,sample_ns=1),events=[],recovery_cleanup=None,
        plant=NS(support_enabled=False),model=NS(identity='fake-model'))
    runtime.supervisor=NS(source_clock_epoch='fake-clock',operator_enabled=False,owner='fake-owner',session_epoch='fake-session',
        channels={s:NS(reason='Disabled') for s in ('left','right')},connect=lambda *a,**kw:True,stop=lambda *a:True)
    state.runtime=runtime
    runtime.at_rest=lambda n:True
    runtime.step=lambda **kw:dict(fake_metric=1)
    runtime.close=lambda:close('workers',dict(exit_code=0))
    def configuration(*args,latency_profile_name):
        assert latency_profile_name=='local-v1'
        return stage('configuration',cfg)
    module('runtime',configuration=configuration,MinimalRuntime=lambda *a,**kw:stage('runtime',runtime))
    records=NS(event_drops=9,substep=lambda *a:None,cycle=lambda *a:None,trace=NS(record=lambda row:True))
    records.close=lambda:close('records',dict(complete=True))
    module('records',MINIMAL_MOTION_POLICIES={'fake-policy'},MinimalRecords=lambda *a:stage('records',records),
        qualification_manifest=lambda *a:None,plain=lambda v:v,observer_snapshot=lambda *a:state.snapshots.append(a) or dict(fake_snapshot=True))
    class Pacer:
        previous_wait={}
        def __init__(self,*a):stage('pacer',self)
        def begin(self):return (preview.time.monotonic_ns(),)
        def finish(self,token,metrics):return metrics
        def wait(self,complete):pass
    module('pacing',CyclePacer=Pacer,GCAudit=lambda:NS(close=lambda:close('gc',{})))
    journals=NS(healthy=lambda:True)
    def configure_journals(*a,**kw):
        state.journal_options=kw
        return stage('journals',journals)
    journal_module=module('teleop_v2.journal_retention',configure=configure_journals,
        finish=lambda:close('journals',dict(error=None)))
    import teleop_v2
    monkeypatch.setattr(teleop_v2,'journal_retention',journal_module,raising=False)
    recorder=NS(healthy=lambda *a:True,stream=lambda *a:'fake-stream',offer=lambda *a:True)
    recorder.close=lambda:close('recorder',dict(dropped=10,drained=True))
    module('teleop_v2.stream_recording',StreamingRecorder=lambda *a,**kw:stage('recorder',recorder))
    module('owner_heap',configure_history_recorder=lambda *a:None,FrozenHistory=History,
        StartupHeap=lambda *a:NS(prepare=lambda **kw:None,close=lambda:close('heap',{})))
    route=NS(transport=NS(ready=NS(wait=lambda *a:True),claim_decoded_rgb_receiver=lambda:None,claim_operator_endpoint=lambda:None),
        camera_mount=None,render=NS(profile=NS(identity='fake-render')),poll=lambda *a,**kw:([],None))
    route.close=lambda:close('route',dict(exit_code=0))
    module('native_route',NativeRoute=lambda *a,**kw:stage('route',route))
    actions=NS(rows=History(),counts=dict(feedback_trace_failures=8),bootstrap={},pump=lambda *a:None,feedback=lambda:None)
    module('browser_actions',BrowserActions=lambda *a:stage('actions',actions))
    view=NS(ready=NS(wait=lambda *a:True))
    view.close=lambda:close('view',dict(control=dict(counts=dict(feedback_trace_failures=11))))
    module('operator_view',browser_assets=lambda *a,**kw:None,OperatorView=lambda *a,**kw:stage('view',view))
    module('route_endurance',moving_storage_bytes=lambda b:1,g4_storage_bytes=lambda b:1)
    output=tmp_path/'result'
    argv=['preview.py','--candidate',str(MAIN/'neck-follow/candidate'),'--output',str(output),'--seconds','10','--attended','--owner']
    monkeypatch.setattr(sys,'argv',argv)
    state.output=output
    return state

def read(staged):
    result=json.loads((staged.output/'preview-result.json').read_text())
    directory=os.environ.get('TELEOP_PREVIEW_STAGE_REPORT_DIR')
    if directory:
        path=Path(directory);path.mkdir(parents=True,exist_ok=True)
        name=staged.fail or ('close-'+staged.close_fail if staged.close_fail else 'normal')
        (path/(name+'.json')).write_text(json.dumps(result,indent=2)+'\n')
    return result


def test_missing_browser_assets_fail_before_render_and_network(staged,monkeypatch):
    def missing(*args,**kwargs):raise FileNotFoundError('missing candidate assets')
    monkeypatch.setattr(sys.modules['operator_view'],'browser_assets',missing)
    with pytest.raises(FileNotFoundError,match='missing candidate assets'):preview.main()
    assert 'route' not in staged.created and 'view' not in staged.created
    assert not (staged.output/'ready.json').exists()
    assert read(staged)['termination_reason']=='error'

@pytest.mark.parametrize('failure',['configuration','journals','recorder','runtime','records','pacer','route','actions','view'])
def test_partial_startup_preserves_primary_error_and_writes_truthful_receipt(staged,failure):
    staged.fail=failure
    with pytest.raises(RuntimeError,match='journal_archive_startup' if failure=='journals' else 'startup:'+failure):preview.main()
    result=read(staged)
    if 'journals' in staged.created:assert staged.journal_options['ring_capacity']==512
    assert result['termination_reason']=='error'
    assert result['error']==repr(RuntimeError('journal_archive_startup' if failure=='journals' else 'startup:'+failure))
    assert result['evidence_incomplete'] is True and result['g1_complete'] is False
    assert ('runtime' if failure=='configuration' else failure) in result['uninitialized_components']
    assert result['cleanup_errors']==[]
    assert not (staged.output/'ready.json').exists()
    if failure!='configuration':
        terminal=result['rolling_observer_terminal'];assert terminal['missing_fields']
        for field in terminal['missing_fields']:assert terminal[field] is None
    for name in ('journals','recorder','runtime','records','route','view'):
        order=staged.created
        if name in order and order.index(name)<order.index(failure):
            assert ('workers' if name=='runtime' else name) in staged.closed
    assert json.loads((staged.output/'cycles.json').read_text())==[]

def test_successful_main_keeps_real_nonzero_terminal_counters(staged):
    assert preview.main()==0
    assert staged.journal_options['ring_capacity']==512
    result=read(staged)
    assert result['rolling_observer_terminal']==dict(original_ns=result['rolling_observer_terminal']['original_ns'],
        owner_history_drops=7,owner_feedback_trace_failures=8,owner_event_drops=9,owner_record_drops=10,gateway_feedback_trace_failures=11)
    assert result['evidence_incomplete'] is False and result['rest_at_close'] is True
    assert result['cycles']>0 and staged.snapshots
    assert set(staged.closed)=={'gc','heap','view','route','workers','records','recorder','journals'}

@pytest.mark.parametrize('configured,expected',[(None,64),(256,256)])
def test_nonrolling_capacity_keeps_existing_profile(staged,configured,expected):
    staged.budget.pop('retention_mode')
    if configured is not None:staged.configuration.load()[0].raw['operator_journal_ring_capacity']=configured
    assert preview.main()==0
    assert staged.journal_options['ring_capacity']==expected
    assert 'rolling_root' not in staged.journal_options

@pytest.mark.parametrize('component,missing',[('view','gateway_feedback_trace_failures'),('recorder','owner_record_drops')])
def test_failed_close_preserves_later_cleanup_and_marks_counter_unavailable(staged,component,missing):
    staged.close_fail=component
    assert preview.main()==1
    result=read(staged)
    assert result['cleanup_errors']==[component+':'+repr(RuntimeError('close:'+component))]
    assert result['rolling_observer_terminal'][missing] is None
    assert result['rolling_observer_terminal']['missing_fields']==[missing]
    assert result['evidence_incomplete'] is True and 'journals' in staged.closed and 'workers' in staged.closed

def qualification_argv(staged):
    course=staged.output.parent/'course.json';course.write_text('{}\n')
    sys.argv.remove('--attended');sys.argv.extend(['--record-qualification','--course',str(course)])

def test_qualification_journal_failure_preserves_primary_error(staged):
    qualification_argv(staged);staged.fail='journals'
    with pytest.raises(RuntimeError,match='journal_archive_startup'):preview.main()
    result=read(staged)
    assert result['error']=="RuntimeError('journal_archive_startup')" and result['evidence_incomplete'] is True
    assert len(result['rolling_observer_terminal']['missing_fields'])==5


@pytest.mark.parametrize('mode',['attended','qualification'])
def test_recorded_modes_do_not_construct_rejoin_coordinator(staged,monkeypatch,mode):
    module=ModuleType('session_data')
    module.SessionData=lambda *a,**kw:pytest.fail('recorded mode constructed rejoin coordinator')
    monkeypatch.setitem(sys.modules,'session_data',module)
    if mode=='qualification':
        qualification_argv(staged)
        staged.output.mkdir()
        monkeypatch.setattr(sys.modules['attended'],'retention_budget',lambda a:None)
        monkeypatch.setattr(sys.modules['records'],'qualification_manifest',lambda *a:dict(source_files_sha256={}))
        lifetime=sys.modules['teleop_v2.lifetime']
        monkeypatch.setattr(lifetime,'_write_once',lambda *a:None,raising=False)
        import teleop_v2
        monkeypatch.setattr(teleop_v2,'lifetime',lifetime,raising=False)
        driver=ModuleType('g1_fault_driver');driver.owned_inventory=lambda runtime:{}
        monkeypatch.setitem(sys.modules,'g1_fault_driver',driver)
    assert preview.main()==0
    assert 'data_session' not in read(staged)


def install_fake_rejoin(staged,monkeypatch,phase,receipt=None):
    sys.argv.remove('--attended')
    staged.runtime.supervisor.connected=True
    class Data:
        def __init__(self,runtime,route,actions,view,*args,**kwargs):
            self.runtime,self.route,self.actions,self.view=runtime,route,actions,view
            assert kwargs['disconnect_on_block'] is True
        def poll(self,now):self.runtime.supervisor.connected=phase in ('starting_view','starting')
        def poll_preview_health(self,now):pass
        def feedback(self):pass
        def close(self):
            staged.closed.append('data_session')
            result=dict(view=self.view.close(),route=self.route.close(),data_executor=dict(complete=True))
            if receipt is not None:result['builder']=receipt
            return result
    session_module=ModuleType('session_data');session_module.SessionData=Data
    recovery_module=ModuleType('rejoin_recovery');recovery_module.MinimalRejoinRecovery=object
    monkeypatch.setitem(sys.modules,'session_data',session_module)
    monkeypatch.setitem(sys.modules,'rejoin_recovery',recovery_module)


@pytest.mark.parametrize('phase,connected', [('waiting_rest',False),('backoff',False),('building',False),
    ('starting_view',True),('starting',True),('blocked',False)])
def test_unrecorded_preview_shutdown_in_recovery(staged,monkeypatch,phase,connected):
    install_fake_rejoin(staged,monkeypatch,phase)
    assert preview.main()==0
    result=read(staged)
    assert result['shutdown_fence']==('supervisor_stop' if connected else 'session_disconnected')
    assert result['rest_at_close'] is True
    assert result['cleanup_errors']==[] and result['data_session']['data_executor']['complete'] is True
    assert {'data_session','route','view','workers'}<=set(staged.closed)


@pytest.mark.parametrize('receipt',[{'cleanup_error_type':'RuntimeError'},{'complete':False,'reason':'data_thread_not_quiescent'}])
def test_rejoin_cleanup_failure_sets_error_exit(staged,monkeypatch,receipt):
    install_fake_rejoin(staged,monkeypatch,'building',receipt)
    assert preview.main()==1
    result=read(staged)
    assert result['data_session']['builder']==receipt
    assert result['cleanup_errors'] and result['cleanup_errors'][0].startswith('data_session.builder:')
    assert 'workers' in staged.closed


@pytest.mark.parametrize('receipts,expected',[
    ({'view':{'alive':True}},'view'),
    ({'view':{'encoder':{'forced':True}}},'view.encoder'),
    ({'route':{'render':{'exit_code':2}}},'route.render'),
    ({'route':{'transport':{'owned_ports_closed':False}}},'route.transport'),
    ({'route':{'transport':{'room_cleanup':{'outcome':'failed'}}}},'route.transport'),
    ({'native_retirement':{'native_forced':True}},'native_retirement'),
])
def test_rejoin_nested_process_cleanup_indicators(receipts,expected):
    assert any(('data_session.'+expected+':') in error for error in preview.rejoin_cleanup_errors(receipts))


def test_rejoin_ignores_unrelated_diagnostic_failure_fields():
    assert preview.rejoin_cleanup_errors({'view':{'failure':'diagnostic'},
        'route':{'transport':{'health_fault':{'failure':'diagnostic'}}}})==[]

@pytest.mark.parametrize('qualification',[False,True])
def test_saved_preimage_reproduces_masked_journal_error(staged,qualification):
    if qualification:qualification_argv(staged)
    saved=os.environ.get('TELEOP_PREVIEW_STARTUP_PREIMAGE')
    if saved is None:pytest.skip('Set TELEOP_PREVIEW_STARTUP_PREIMAGE to the sealed exact preimage for original reproduction')
    path=Path(saved)
    spec=importlib.util.spec_from_file_location('preview_preimage',path);old=importlib.util.module_from_spec(spec);spec.loader.exec_module(old)
    old.HERE=preview.HERE;old.time=preview.time
    staged.fail='journals'
    with pytest.raises(AttributeError,match="'NoneType' object has no attribute 'rows'") as caught:old.main()
    assert isinstance(caught.value.__context__,RuntimeError) and str(caught.value.__context__)=='journal_archive_startup'
    assert not (staged.output/'preview-result.json').exists()
    directory=os.environ.get('TELEOP_PREVIEW_STAGE_REPORT_DIR')
    if directory:
        (Path(directory)/'original-reproduction.json').write_text(json.dumps(dict(
            escaped_error=repr(caught.value),original_error=repr(caught.value.__context__),
            original_result_written=False),indent=2)+'\n')
