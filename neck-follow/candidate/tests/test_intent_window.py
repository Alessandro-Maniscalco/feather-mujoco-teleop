"""Original samples survive latest replacements, without extra authority."""
from dataclasses import replace
from types import SimpleNamespace
import base64
import numpy as np
import pytest

from test_ingress_history import setup
from teleop_v2.transport import ParsedIntent,encode_intent
from teleop_v2.intent_window import encode,decode,MAX_BYTES,POLICY as WINDOW_POLICY
from teleop_v2.ingress_history import NativePoseWindow,qualified_history
from teleop_v2.history_codec import encode_history,estimate_packed


def test_reproduced67ms_handoff_gap_recovers_only_actual_original_samples():
    r,proof,newest,event,parsed=setup((0,16_700_000,33_400_000,50_100_000,67_300_000))
    native=NativePoseWindow();native.observe(parsed[0],'operator')
    native.observe(parsed[-1],'operator');event['original_pose_history']=tuple(native.rows)
    fallback=qualified_history(event,newest,proof,r.now,r.s)
    assert len(fallback.snapshot())==1
    assert estimate_packed(encode_history(fallback.snapshot()),newest,r.now).linear==(0.,0.,0.)
    native=NativePoseWindow();native.observe(parsed[0],'operator')
    raw=encode(tuple(parsed[-3:]));assert len(raw)<=MAX_BYTES<4096
    event['original_pose_history']=native.observe_window(decode(raw),'operator')
    before=(r.s.channels['left'].latest,r.s.channels['left'].last_sequence,len(r.s.events))
    history=qualified_history(event,newest,proof,r.now,r.s)
    estimate=estimate_packed(encode_history(history.snapshot()),newest,r.now)
    assert estimate.admitted and estimate.samples==4
    np.testing.assert_allclose(estimate.linear,(-.004,0,0),atol=1e-14,rtol=0)
    assert before==(r.s.channels['left'].latest,r.s.channels['left'].last_sequence,len(r.s.events))
    assert estimate.expiry_ns==newest.source.earliest_ns+200_000_000
    assert [p.raw for p in decode(raw)]==[p.raw for p in parsed[-3:]]


@pytest.mark.parametrize('fault',['empty','too_many','magic','zero_count','large_count','short_size',
    'zero_size','oversize','truncated','trailing','raw','reorder','duplicate','channel','sender','generation',
    'clock','model','capture_epoch','profile','span'])
def test_untrusted_window_is_strictly_bounded_and_identity_bound(fault):
    _,_,_,_,parsed=setup();rows=tuple(parsed[-3:]);raw=encode(rows)
    if fault=='empty':rows=()
    elif fault=='too_many':rows=tuple(parsed)
    elif fault=='magic':raw=b'X'+raw[1:]
    elif fault=='zero_count':raw=raw[:4]+b'\0'+raw[5:]
    elif fault=='large_count':raw=raw[:4]+b'\4'+raw[5:]
    elif fault=='short_size':raw=raw[:6]
    elif fault=='zero_size':raw=raw[:5]+b'\0\0'+raw[7:]
    elif fault=='oversize':raw=raw[:5]+b'\xff\xff'+raw[7:]
    elif fault=='truncated':raw=raw[:-1]
    elif fault=='trailing':raw+=b'!'
    elif fault=='raw':rows=(object(),)
    elif fault=='reorder':rows=(rows[1],rows[0],rows[-1])
    elif fault=='duplicate':rows=(rows[0],rows[0],rows[-1])
    else:
        field,value={'channel':('channel','right'),'sender':('participant_id','other'),
            'generation':('grab_generation',99),'clock':('clock_epoch','other'),
            'model':('model_hash','other'),'capture_epoch':('frame_epoch','other'),
            'profile':('profile_hash','other'),'span':('source_time_ns',rows[-1].wire.source_time_ns-100_000_001)}[fault]
        rows=(ParsedIntent(encode_intent(replace(rows[0].wire,**{field:value}))),*rows[1:])
    with pytest.raises(ValueError):
        if fault in ('magic','zero_count','large_count','short_size','zero_size','oversize','truncated','trailing'):decode(raw)
        else:encode(rows)


def test_window_replay_conflicting_duplicates_and_sender_cannot_mutate_native_history():
    _,_,_,_,parsed=setup()
    native=NativePoseWindow();native.observe(parsed[0],'operator');native.observe(parsed[1],'operator')
    before=tuple(native.rows)
    changed=ParsedIntent(encode_intent(replace(parsed[1].wire,position=(.5,-.2,.8))))
    for rows,sender in [(tuple(parsed[:2]),'operator'),(tuple(parsed[1:]),'other'),
                         ((changed,*parsed[2:]),'operator')]:
        with pytest.raises(ValueError):native.observe_window(rows,sender)
        assert tuple(native.rows)==before


def test_existing_send_slot_journal_retains_complete_envelope():
    from teleop_v2.audited_latest import AuditedLatestSlot
    from handoff_accounting import reconcile_endpoint
    _,_,_,_,parsed=setup();raw=encode(tuple(parsed[-3:]))
    slot=AuditedLatestSlot('send_left','pose-wire')
    try:
        slot.put_nowait(raw);assert slot.get_nowait()==raw
        report=slot.evidence()
        offer=next(r for r in report['producer']['rows'] if r[0]=='offer')
        assert offer[-1]['wire_b64']==base64.b64encode(raw).decode()
        assert reconcile_endpoint(report,'send_left')['publications']==1
    finally:slot.close()


def test_unselected_intent_sender_refuses_window_but_legacy_default_remains():
    from teleop_v2.loopback import IntentSender
    _,_,_,_,parsed=setup();raw=encode(tuple(parsed[-3:]));values=[]
    channel=SimpleNamespace(put_nowait=values.append)
    stop=SimpleNamespace(is_set=lambda:False)
    sender=IntentSender(channel,channel,stop,None)
    with pytest.raises(ValueError):sender(raw)
    assert sender(parsed[-1].raw) and values==[parsed[-1].raw]
    assert IntentSender(channel,channel,stop,None,True)(raw) and values[-1]==raw


def test_received_journal_binds_original_window_and_latest_without_losing_history():
    from teleop_v2.audited_latest import AuditedLatestSlot
    from teleop_v2.ingress_history import POLICY
    from handoff_accounting import reconcile_endpoint
    _,_,_,_,parsed=setup();rows=tuple(parsed[-3:]);raw=encode(rows)
    event=dict(kind='intent',participant_id='operator',parsed_intent=rows[-1],data=rows[-1].raw,
        original_wire_window=raw,original_pose_history=rows,pose_history_policy=POLICY,received_ns=1)
    slot=AuditedLatestSlot('received_left','pose-event',32768)
    try:
        slot.put_nowait(event);assert slot.get_nowait()['original_wire_window']==raw
        assert reconcile_endpoint(slot.evidence(),'received_left',pose_history_policy=POLICY)['publications']==1
    finally:slot.close()


@pytest.mark.parametrize('mutation',['latest','history'])
def test_received_notice_cannot_change_original_window_binding(mutation):
    from teleop_v2.audited_latest import notice_identity
    _,_,_,_,parsed=setup();rows=tuple(parsed[-3:]);raw=encode(rows)
    event=dict(kind='intent',participant_id='operator',parsed_intent=rows[-1],data=rows[-1].raw,
        original_wire_window=raw,original_pose_history=rows)
    if mutation=='latest':event['original_wire_window']=encode(tuple(parsed[:3]))
    else:event['original_pose_history']=rows[-1:]
    with pytest.raises(ValueError):notice_identity('pose-event',event)
