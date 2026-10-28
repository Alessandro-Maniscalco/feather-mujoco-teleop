"""Actual body owner/browser-adapter binding, with a synthetic transport sink."""
from pathlib import Path
from types import SimpleNamespace
import sys
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from browser_actions import BrowserActions
from measured_selection import DirectMeasuredSelection
from teleop_v2.body_runtime import BodyRuntime
from teleop_v2.operator_link import feedback
from test_body_runtime import configuration,inputs


def test_body_bootstrap_and_dispatcher_bind_the_actual_single_owner(configuration):
    with BodyRuntime(configuration,workers=False)as runtime:
        s=runtime.supervisor;now=runtime.last_observation.sample_ns
        assert s.connect('operator','browser-body-session',now,authenticated=True)
        packets=[]
        endpoint=SimpleNamespace(offer_operator_feedback=lambda raw:packets.append(feedback(raw)))
        route=SimpleNamespace(render=SimpleNamespace(profile=SimpleNamespace(identity='camera-profile')),transport=endpoint)
        actions=BrowserActions(runtime,route)
        assert actions.bootstrap['requires_enable']is True
        assert actions.bootstrap['feedback_schema']=='operator-feedback-v2'
        assert actions.bootstrap['body_controls']=='l3-r3-robot-relative-v1'
        assert actions.bootstrap['neck_following']is True
        assert type(actions.selection)is DirectMeasuredSelection
        assert actions.dispatcher is runtime.actions
        assert actions.dispatcher.head_handler==runtime.head.accept
        assert actions.dispatcher.body_handler==runtime.accept_body
        assert actions.dispatcher.operation_handler==runtime.request_operation
        actions.feedback()
        assert len(packets)==1 and packets[0]['label']=='Disabled'
        assert packets[0]['original_ns']==runtime.last_observation.sample_ns
        assert packets[0]['observation_sequence']==runtime.observation_sequence
        life=packets[0]['lifecycle']
        assert packets[0]['schema']=='operator-feedback-v2'
        assert life['observed_ns']>=packets[0]['original_ns']
        assert life['support_enabled']is runtime.plant.support_enabled is False
        assert life['operator_enabled']is s.operator_enabled is False
        assert life['phase']==runtime.operations.phase=='disabled'
        assert life['operation_generation']==runtime.operations.generation
        assert life['reason']==runtime.operations.reason
        with pytest.raises(ValueError,match='one_owned_action_dispatcher'):BrowserActions(runtime,route)
        with pytest.raises(ValueError,match='fenced_session'):actions.retire()
        assert runtime.actions is actions.dispatcher and not actions.closed
        # Only the recovery owner, after authority/health fencing, can retire
        # this exact callback and bind a fresh session's new dispatcher.
        s.disconnect(s.session_epoch,now+1000);s.set_health(now+2000,healthy=False)
        actions.retire();assert actions.closed and runtime.actions is None
        actions.feedback();assert len(packets)==1
        assert s.connect('operator','new-browser-body-session',now+3000,authenticated=True)
        replacement=BrowserActions(runtime,route)
        assert replacement.dispatcher is runtime.actions and replacement.dispatcher is not actions.dispatcher
        assert replacement.bootstrap['requires_enable']and not s.operator_enabled
        assert not runtime.plant.support_enabled and not any(c.grabbed for c in s.channels.values())


@pytest.mark.parametrize('label',['Disabled','Parking','Parked'])
def test_control_operation_labels_are_wire_states_with_park_rest_evidence(configuration,label):
    with BodyRuntime(configuration,workers=False)as runtime:
        s=runtime.supervisor;now=runtime.last_observation.sample_ns
        assert s.connect('operator','wire-body-session',now,authenticated=True)
        from dataclasses import asdict,replace
        from teleop_v2.operator_link import pack
        value=dict(schema='operator-feedback-v1',robot_id=s.robot_id,participant_id=s.owner,
            stamp=asdict(replace(s.stamp('left'),grab_generation=0)),grab_generations=[s.channels[c].generation for c in ('left','right')],
            clock_epoch='local-monotonic',original_ns=now,label=label,observation_sequence=runtime.observation_sequence,stationary=[True,True])
        assert feedback(pack(value))['label']==label
        if label=='Parked':
            value['stationary'][0]=False
            with pytest.raises(ValueError):feedback(pack(value))
