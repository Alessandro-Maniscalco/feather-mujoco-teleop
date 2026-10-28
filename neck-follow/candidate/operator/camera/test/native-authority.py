"""Deterministic native dispatcher peer for browser authority tests.

Virtual clocks/observations and qualified synthetic selection, no MuJoCo or
headset claim. The browser's original bytes go through the production parser,
dispatcher and supervisor; every response uses the production ACK encoder.
"""
import base64
from dataclasses import asdict, replace
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT / 'src'), str(ROOT / 'tests'),str(ROOT/'tools')]
from test_domain import Rig, POSE
from teleop_v2.actions import ActionDispatcher, SelectionEvidence, encode_ack
from teleop_v2.transport import ClockProof
from teleop_v2.body_inputs import BodyInputGate,BodyInputPolicy

r = Rig(require_enable='--enable-workflow' in sys.argv)
r.s.revise(r.now, source_clock_epoch='browser-clock')
r.refresh()
r.rest()
proof = ClockProof('browser-clock', 0, 0, 0, 100_000_000_000, 0)
body_binding='direct-stick-robot-relative-v1'if '--direct-sticks' in sys.argv else'l3-r3-robot-relative-v1'
body_gate=BodyInputGate(BodyInputPolicy(.2,.4,.02,binding=body_binding),'browser-clock') if '--body-controls' in sys.argv else None
body_frame=None
lifecycle_feedback='--lifecycle-feedback'in sys.argv
recovery_grab='--recovery-grab'in sys.argv
operation_reason='virtual_operation_fixture'
robot_epoch='local-monotonic'if lifecycle_feedback else'robot-clock'
virtual_support=False;operation_phase='disabled';operation_generation=0;feedback_sequence=0
def body_context():
    s=r.s
    return (s.session_epoch,s.stop_generation,s.config_hash,s.model_hash,s.scene_revision,s.calibration_revision)
def body_tokens():
    def edge(key):
        cursor=dispatcher._cursors.get(key)
        return cursor.edge_generation if cursor else 0
    return tuple((edge('focus:global'),edge('tracking:'+side)) for side in ('left','right'))
def body_ready():
    s=r.s
    common=(s.operator_enabled and s.calibrated and not s.stop_latched and s.healthy and s.clock_valid and
        dispatcher._fresh_state('focus:global',True,r.now) and not s._video_reason(body_frame,r.now) and
        all(s._feedback_reason(side,r.now) is None for side in ('left','right')))
    return tuple(bool(common and dispatcher._fresh_state('tracking:'+side,True,r.now)) for side in ('left','right'))
def body(action,source,frame,now_ns,ready,continuity):
    global body_frame
    body_frame=frame
    return body_gate.update(action.body_controls,source,action.sequence,now_ns,context=body_context(),
        base_ready=ready[0],torso_ready=ready[1],continuity=continuity)
def operation(request, now_ns):
    global virtual_support,operation_phase,operation_generation
    if request.kind == 'enable':
        accepted=r.s.enable_operation('operator', r.s.session_epoch, now_ns,support_enabled=True)
        if accepted:virtual_support=True;operation_phase='enabled';operation_generation+=1
        return accepted
    accepted=r.s.disable_operation('operator', r.s.session_epoch, now_ns)
    if accepted:virtual_support=False;operation_phase='parked_disabled';operation_generation+=1
    return accepted

def observe_y(action,source,now_ns):
    return recovery_grab and action.pressed and virtual_support and operation_phase=='supported_hold'
def recovery_acquire(action,source,evidence,action_id,now_ns):
    global operation_phase,operation_reason
    y=dispatcher._leases.get('y:global')
    recovery=bool(recovery_grab and y is not None and y.pressed and dispatcher._fresh_state('y:global',True,now_ns))
    if recovery and not r.s.enable_collision_recovery('operator',r.s.session_epoch,now_ns,support_enabled=virtual_support):return None,False
    ack=r.s.begin_grab(action.channel,action_id,action.participant_id,action.stamp,evidence.anchor,evidence.observation_sequence,now_ns,geometry_qualified=True)
    if ack is not None and recovery:operation_phase='enabled';operation_reason='collision_recovery_held_y'
    return ack,recovery

dispatcher = ActionDispatcher(r.s, select=lambda channel, witness, frame, observation, now:
    SelectionEvidence(POSE, observation.sequence, frame.reference),
    operation_handler=operation if r.s.require_enable else None,body_handler=body if body_gate else None,
    y_state_handler=observe_y if recovery_grab else None,grab_handler=recovery_acquire if recovery_grab else None,
    physical_continuity_policy='same_grab_edge_v2'if '--streaming' in sys.argv else'strict_generation_v1')

def snapshot():
    left = [1,0,0,-.032,0,1,0,0,0,0,1,0,0,0,0,1]
    right = left.copy(); right[3] = .032
    capture_ns=r.records[r.ref].earliest_ns
    capture = dict(reference=asdict(r.ref), source=dict(clock_epoch=robot_epoch, original_ns=str(capture_ns)),
        model_hash='model', mount_hash='measured-camera', left_world=left, right_world=right,
        left=dict(width=320,height=240,fx=225,fy=225,cx=160,cy=120),
        right=dict(width=320,height=240,fx=225,fy=225,cx=160,cy=120), wrists_world=[])
    return dict(now=str(r.now), bootstrap=dict(robot_id='sim',participant_id='operator',
        executor_participant_id='simulator',clock_epoch='browser-clock',robot_clock_epoch=robot_epoch,
        stamp=asdict(replace(r.s.stamp('left'),grab_generation=0)),
        grab_generations=[r.s.channels[c].generation for c in ('left','right')],
        rotation_bx=[[1,0,0],[0,1,0],[0,0,1]],translation_gain=2,
        feedback_schema='operator-feedback-v2'if lifecycle_feedback else'operator-feedback-v1',
        **({'requires_enable':True} if r.s.require_enable else {}),
        **({'body_controls':body_binding} if body_gate else {})),
        metadata=dict(schema='stereo-rgb-v1',capture=capture,raster=dict(width=640,height=240)),
        decoded=dict(reference=asdict(r.ref),original_ns=str(capture_ns),clock_epoch=robot_epoch,width=640,height=240),
        stopped=r.s.stop_latched, calibrated=r.s.calibrated, label=r.s.status_label,
        operator_enabled=r.s.operator_enabled,
        **({'body':asdict(body_gate.sample(r.now,context=body_context(),base_ready=body_ready()[0],
            torso_ready=body_ready()[1],continuity=body_tokens()))} if body_gate else {}))

for line in sys.stdin:
    try:
        request = json.loads(line)
        if request['kind'] == 'advance':
            r.refresh(r.now + request.get('ns', 17_000_000),frame=request.get('frame',True)); r.rest(); dispatcher.tick(r.now)
            result = snapshot()
        elif request['kind'] == 'dispatch':
            ack = dispatcher.dispatch(base64.b64decode(request['bytes']),r.now,
                authenticated_participant='operator',proof=proof)
            result = dict(ack=None if ack is None else base64.b64encode(encode_ack(ack)).decode(),
                          stopped=r.s.stop_latched, label=r.s.status_label)
        elif request['kind'] == 'feedback':
            # Exercise the production producer and native validator with an
            # explicitly virtual operation/support fixture, never a plant.
            from types import SimpleNamespace
            from queue import Queue
            from unittest.mock import patch
            from browser_actions import BrowserActions
            from owner_heap import FrozenHistory
            from teleop_v2.operator_link import NativeOperatorLink,feedback
            feedback_sequence+=1
            channels={'view_feedback':Queue(maxsize=1)}
            link=NativeOperatorLink(channels,'browser-clock')
            label=r.s.status_label
            if not r.s.stop_latched and not virtual_support:
                label='Parked'if operation_phase=='parked_disabled'else'Disabled'
            producer=BrowserActions.__new__(BrowserActions)
            producer.closed=False;producer._body_owner=True;producer._reset_blockers=False
            producer.rows=FrozenHistory(max_records=32,max_record_bytes=8192,max_total_bytes=262144,name='fixture-feedback')
            producer.counts={'feedback_trace_failures':0}
            producer.runtime=SimpleNamespace(supervisor=r.s,last_observation=SimpleNamespace(sample_ns=r.now),
                observation_sequence=feedback_sequence,status_label=label,
                plant=SimpleNamespace(support_enabled=virtual_support),
                operations=SimpleNamespace(phase=operation_phase,generation=operation_generation,reason=operation_reason))
            def offer(raw):
                if not link.operator_feedback(raw):
                    feedback(raw)  # expose strict rejection instead of Queue.Empty
                    raise ValueError('native_feedback_offer_rejected')
                return True
            producer.route=SimpleNamespace(transport=SimpleNamespace(offer_operator_feedback=offer))
            with patch('browser_actions.time.monotonic_ns',return_value=r.now):producer.feedback()
            result={'raw':base64.b64encode(channels['view_feedback'].get_nowait()).decode()}
        elif request['kind'] == 'collision_hold' and recovery_grab:
            assert virtual_support and r.s.disable_operation('operator',r.s.session_epoch,r.now)
            operation_phase='supported_hold';operation_reason='collision_threshold';operation_generation+=1
            result=snapshot()
        elif request['kind'] == 'snapshot': result = snapshot()
        else: raise ValueError('unknown fixture command')
        print(json.dumps(result),flush=True)
    except BaseException as error:
        print(json.dumps(dict(error=type(error).__name__+':'+str(error))),flush=True)
