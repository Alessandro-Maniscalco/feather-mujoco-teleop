"""Independent rate oracle with asymmetric offset uncertainty and clock drift."""
from dataclasses import replace
import json,math,pickle
import numpy as np
import pytest
from teleop_v2.source_history import SourceHistory,RELATIVE_CLOCK_POLICY,relative_duration_upper_ns
from teleop_v2.history_codec import encode_history,estimate_packed,RECORD,RELATIVE_MAGIC
from teleop_v2.domain import SourceTime
from teleop_v2.mapping import Pose
from test_source_history import sample

def actual_samples(*,skew=0,linear=.004,angular=.03):
    base=2**60+12345;robot=1_000_000_000_000;rows=[]
    for i in range(8):
        dt=i*10_000_000;original=base+dt+dt*skew//1_000_000
        early=(5+(i*7)%17)*1_000_000;late=(3+(i*11)%17)*1_000_000
        source=SourceTime('remote',robot+dt-early,robot+dt+late,robot+dt+1_000_000_000,original)
        goal=Pose((.3,-.2,linear*dt/1e9),(0.,0.,math.sin(angular*dt/2e9),math.cos(angular*dt/2e9)))
        intent=replace(sample(i+1,robot+dt),source=source,goal=goal)
        rows.append((intent,robot+dt+40_000_000))
    return tuple(rows)

@pytest.mark.parametrize('skew',[-100,0,100])
def test_shared_offset_and_renewal_uncertainty_do_not_pollute_original_time_rates(skew):
    rows=actual_samples(skew=skew);history=SourceHistory(clock_rate_bound_ppm=100)
    for intent,now in rows:assert history.observe(intent,now)=='warmup'
    newest,now=rows[-1];before=pickle.dumps(newest);packed=encode_history(history.snapshot(),clock_rate_bound_ppm=100)
    assert packed[0]==RELATIVE_MAGIC and packed[3]==100
    result=estimate_packed(packed,newest,now,clock_rate_bound_ppm=100)
    assert result.admitted and result.samples==8 and result.reason=='regression'
    expected_linear=.004/(1+skew/1e6);expected_angular=.03/(1+skew/1e6)
    np.testing.assert_allclose(result.linear,[0,0,expected_linear],atol=1e-13,rtol=0)
    np.testing.assert_allclose(result.angular,[0,0,expected_angular],atol=1e-12,rtol=0)
    assert abs(result.linear[2]-.004)<=.004*.0001/.9999+1e-13
    assert result.expiry_ns==newest.source.earliest_ns+200_000_000
    assert pickle.dumps(newest)==before and rows[-1][0].source.original_ns>2**53
    assert SourceHistory().observe(rows[0][0],rows[0][1])=='clock_interval_too_wide'

def test_old_codec_and_policy_cannot_silently_admit_original_clock_mode():
    rows=actual_samples();newest,now=rows[-1]
    old=encode_history(rows);new=encode_history(rows,clock_rate_bound_ppm=100)
    assert not estimate_packed(old,newest,now,clock_rate_bound_ppm=100).admitted
    assert not estimate_packed(new,newest,now).admitted
    assert not estimate_packed((*new[:3],101),newest,now,clock_rate_bound_ppm=100).admitted

@pytest.mark.parametrize('bad',['future','expired','proof','identity','frame','original_missing','nonfinite','presence','reorder','gap','rate_type'])
def test_worker_revalidates_every_source_and_complete_binding_before_relative_fit(bad):
    rows=actual_samples();newest,now=rows[-1];packed=encode_history(rows,clock_rate_bound_ppm=100)
    records=[list(r) for r in RECORD.iter_unpack(packed[2])];bound=100
    if bad=='future':records[0][2]=records[0][5]+1
    elif bad=='expired':records[0][1]=records[0][5]-200_000_000
    elif bad=='proof':records[0][3]=records[0][5]-1
    elif bad=='identity':newest=replace(newest,source=replace(newest.source,clock_epoch='retired'))
    elif bad=='frame':newest=replace(newest,presented_frame=replace(newest.presented_frame,presented_ns=newest.presented_frame.presented_ns-1))
    elif bad=='original_missing':records[0][4]=0;records[0][6]=0
    elif bad=='nonfinite':records[0][7]=float('nan')
    elif bad=='presence':records[0][6]=2
    elif bad=='reorder':records[1][4]=records[0][4]
    elif bad=='gap':records[1][4]=records[0][4]+50_000_001
    else:bound=True
    forged=(packed[0],packed[1],b''.join(RECORD.pack(*r) for r in records),packed[3])
    result=estimate_packed(forged,newest,now,clock_rate_bound_ppm=bound)
    assert not result.admitted and result.linear==(0.,0.,0.) and result.angular==(0.,0.,0.)

def test_owner_resets_on_gap_epoch_and_missing_original_without_renewing_input():
    rows=actual_samples();history=SourceHistory(clock_rate_bound_ppm=100)
    first,now=rows[0];history.observe(first,now)
    late=replace(first,sequence=2,source=replace(first.source,original_ns=first.source.original_ns+50_000_001))
    assert history.observe(late,now)=='history_gap_reset' and len(history.snapshot())==1
    changed=replace(late,sequence=3,source=replace(late.source,clock_epoch='next',original_ns=late.source.original_ns+1))
    assert history.observe(changed,now)=='identity_reset' and len(history.snapshot())==1
    missing=replace(changed,sequence=4,source=replace(changed.source,original_ns=None))
    assert history.observe(missing,now)=='relative_source_timestamp_missing' and not history.snapshot()

def test_rate_caps_and_conservative_physical_span_remain_binding():
    rows=actual_samples(linear=1.,angular=2.);newest,now=rows[-1]
    result=estimate_packed(encode_history(rows,clock_rate_bound_ppm=100),newest,now,clock_rate_bound_ppm=100)
    assert result.admitted and result.saturated
    assert np.linalg.norm(result.linear)<=.02+1e-15 and np.linalg.norm(result.angular)<=.1+1e-15
    assert relative_duration_upper_ns(49_995_000,100)==50_000_000
    assert relative_duration_upper_ns(49_995_001,100)>50_000_000

@pytest.mark.parametrize('after_brake_ms,expected_samples',[(0,1),(300,8)])
def test_native_original_receipts_recover_rate_but_cannot_revive_pre_brake_history(after_brake_ms,expected_samples):
    from test_domain import Rig
    from teleop_v2.transport import ClockProof,WireIntent,ParsedIntent,encode_intent,to_domain_intent
    from teleop_v2.ingress_history import NativePoseWindow,qualified_history,POLICY
    r=Rig();r.acquire()
    if after_brake_ms:r.refresh(r.now+after_brake_ms*1_000_000)
    local=r.now;base=2**60+12345;stamp=r.s.stamp('left')
    r.records[r.ref]=r.time(local-200_000_000)
    proof=ClockProof('xr',local-70_000_000-base-20_000_000,local-70_000_000-base+20_000_000,0,local+2_000_000_000,100)
    window=NativePoseWindow()
    for i in range(8):
        wire=WireIntent('sim',stamp.session_epoch,'operator','left',stamp.grab_generation,stamp.stop_generation,
            i+1,base+i*10_000_000,'xr','config','model',stamp.scene_revision,stamp.calibration_revision,
            (.4,-.2,.8+.004*i*.01),(0.,0.,0.,1.),r.ref.epoch,r.ref.frame_id,r.ref.profile_hash,
            base-100_000_000,base+500_000_000)
        parsed=ParsedIntent(encode_intent(wire));window.observe(parsed,'operator')
    r.refresh(local+40_000_000,frame=False)
    newest=to_domain_intent(parsed.wire,proof,r.now,expected_robot_id='sim',authenticated_participant='operator')
    assert r.s.submit_intent(newest,r.now)
    event=dict(participant_id='operator',data=parsed.raw,parsed_intent=parsed,
        original_pose_history=tuple(window.rows),pose_history_policy=dict(POLICY))
    before=(r.s.channels['left'].latest,r.s.channels['left'].mode,len(r.s.events))
    assert qualified_history(event,newest,proof,r.now,r.s) is None
    recovered=qualified_history(event,newest,proof,r.now,r.s,clock_rate_bound_ppm=100)
    rate=estimate_packed(encode_history(recovered.snapshot(),clock_rate_bound_ppm=100),newest,r.now,clock_rate_bound_ppm=100)
    assert rate.admitted and rate.samples==expected_samples
    np.testing.assert_allclose(rate.linear,[0,0,.004] if expected_samples>1 else [0,0,0],atol=1e-12,rtol=0)
    assert rate.expiry_ns==newest.source.earliest_ns+200_000_000
    assert before==(r.s.channels['left'].latest,r.s.channels['left'].mode,len(r.s.events))
    assert qualified_history(event,newest,replace(proof,drift_ppm=101),r.now,r.s,clock_rate_bound_ppm=100) is None

def test_owner_packs_selected_original_clock_mode_for_worker_with_unchanged_source_deadline():
    from test_runtime_rate_policy import rate_rig
    runtime,intent=rate_rig();runtime.history_clock_rate_bound_ppm=100
    runtime._source_histories['left']=SourceHistory(clock_rate_bound_ppm=100)
    source=replace(intent.source,original_ns=2**60+12345)
    newest=replace(intent,sequence=intent.sequence+1,source=source)
    assert runtime.supervisor.submit_intent(newest,source.latest_ns)
    runtime._schedule(source.latest_ns)
    job=runtime.workers['left'].jobs[0];assert job.payload['source_history'][0]==RELATIVE_MAGIC
    rate=estimate_packed(job.payload['source_history'],job.payload['intent'],job.payload['submitted_ns'],clock_rate_bound_ppm=100)
    assert rate.admitted and rate.reason=='warmup' and rate.expiry_ns==source.earliest_ns+200_000_000

@pytest.mark.parametrize('authorization',[False,True])
def test_original_rate_profile_requires_its_own_explicit_authorization(tmp_path,authorization):
    from teleop_v2.model import SimulationProfile
    from teleop_v2.domain import CORRELATED_INFLIGHT_POLICY
    raw=SimulationProfile.load().raw
    raw.update(executor_period_s=.02,candidate_admission_policy=CORRELATED_INFLIGHT_POLICY,
        source_clock_rate_bound_ppm=100,source_clock_correlation_approval_sha256='60a5eb5deff53f31cd1259ca78bd5d0b53873d4d4c3658fdb726d133609f35ef',
        source_history_clock_policy=RELATIVE_CLOCK_POLICY)
    if authorization:raw['source_history_clock_approval_sha256']=raw['source_clock_correlation_approval_sha256']
    path=tmp_path/'profile.json';path.write_text(json.dumps(raw))
    if authorization:assert SimulationProfile.load(path).raw['source_history_clock_policy']==RELATIVE_CLOCK_POLICY
    else:
        with pytest.raises(ValueError):SimulationProfile.load(path)
