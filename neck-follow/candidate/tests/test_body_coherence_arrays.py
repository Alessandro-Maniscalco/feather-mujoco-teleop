"""Batched coherence cannot accept malformed or torn measured coordinates."""
from copy import deepcopy
from dataclasses import replace
import numpy as np,pytest
from teleop_v2.body_dynamics import BodyMeasuredGuard
from test_body_dynamics import actual,inputs

FIELDS=('qpos','qvel','qacc','actuator_force','body_position','body_velocity','body_acceleration','wheel_position','wheel_velocity','wheel_acceleration','body_effort','wheel_effort')


@pytest.mark.parametrize('field',FIELDS)
@pytest.mark.parametrize('bad',('nan','infinity','float32','short','matrix'))
def test_each_raw_and_body_wheel_array_must_remain_finite_exact_float64_shape(actual,field,bad):
    p,limits,ref,wheels,initial,first,second=actual;o=deepcopy(first)
    if field.startswith(('body_','wheel_'))and field not in('body_effort','wheel_effort'):
        group,part=field.split('_');parent=o.body if group=='body'else o.wheels;old=getattr(parent,part)
    else:parent=o if field in('body_effort','wheel_effort')else o.original;part=field;old=getattr(parent,part)
    new=old.copy()
    if bad=='nan':new[0]=np.nan
    elif bad=='infinity':new[0]=np.inf
    elif bad=='float32':new=new.astype(np.float32)
    elif bad=='short':new=new[:-1]
    else:new=new.reshape(1,-1)
    object.__setattr__(parent,part,new)
    result=BodyMeasuredGuard(p,limits,initial).check(o,ref,wheels)
    assert result.reasons==('incoherent_or_nonfinite_body_observation',)


@pytest.mark.parametrize('group',('body','wheels'))
@pytest.mark.parametrize('part',('position','velocity','acceleration'))
def test_each_separately_reported_state_must_equal_its_raw_motor_coordinates(actual,group,part):
    p,limits,ref,wheels,initial,first,second=actual;o=deepcopy(first)
    getattr(getattr(o,group),part)[0]+=.0001
    assert BodyMeasuredGuard(p,limits,initial).check(o,ref,wheels).reasons==('incoherent_or_nonfinite_body_observation',)
