"""Pure work reuse keeps fresh measured admission and redaction boundaries."""
from copy import deepcopy
from dataclasses import replace
import importlib.util
from pathlib import Path
import numpy as np
import pytest
from teleop_v2.body_dynamics import BodyMeasuredGuard
from teleop_v2 import diagnostics
from test_body_dynamics import actual,inputs

@pytest.mark.parametrize('field',('qpos','qvel','qacc','actuator_force','body_position','body_velocity','body_acceleration','wheel_position','wheel_velocity','wheel_acceleration','body_effort','wheel_effort','arm_position','arm_velocity','arm_acceleration'))
@pytest.mark.parametrize('mutation',('torn','nan','strided'))
def test_every_fresh_observation_vector_retains_python_coherence(actual,field,mutation):
    p,limits,ref,wheels,a,b,c=actual
    compiled=BodyMeasuredGuard(p,limits,a,backend='native_numeric_v1')
    python=BodyMeasuredGuard(p,limits,a)
    o=deepcopy(b)
    if field.startswith('body_')and field not in('body_effort',):obj=o.body;key=field[5:]
    elif field.startswith('wheel_')and field!='wheel_effort':obj=o.wheels;key=field[6:]
    elif field in('body_effort','wheel_effort'):obj=o;key=field
    else:obj=o.original;key=field
    values=getattr(obj,key)
    if mutation=='strided':
        backing=np.zeros(len(values)*2);backing[::2]=values
        object.__setattr__(obj,key,backing[::2])
    else:values[0]=np.nan if mutation=='nan'else values[0]+.0001
    assert compiled._coherence(o)==python._coherence(o)
    if mutation=='strided' and field in ('qvel','qacc','actuator_force','body_position'):
        # Existing numerical ABI rejects these extended buffers after coherent
        # sample admission. The new batch must preserve that explicit failure.
        with pytest.raises(ValueError,match='contiguous'):compiled.check(o,ref,wheels)
        return
    expected=python.check(o,ref,wheels);result=compiled.check(o,ref,wheels)
    assert result.accepted==expected.accepted and result.reasons==expected.reasons
    for key in expected.values:assert np.array_equal(result.values[key],expected.values[key])
    # Warm helper use cannot retain any acceptance for a later torn sample.
    o.body.position[0]+=.001
    assert compiled._coherence(o)==python._coherence(o)

@pytest.mark.parametrize('loss',('revision','time','simulation','identity','support','quaternion'))
def test_native_batch_never_reuses_sample_identity_or_advancement(actual,loss):
    p,limits,ref,wheels,a,b,c=actual;o=deepcopy(b)
    if loss=='revision':o=replace(o,original=replace(o.original,revision=a.original.revision))
    elif loss=='time':o=replace(o,original=replace(o.original,sample_ns=a.original.sample_ns))
    elif loss=='simulation':o=replace(o,original=replace(o.original,simulation_time_s=a.original.simulation_time_s))
    elif loss=='identity':o=replace(o,original=replace(o.original,model_identity='wrong'))
    elif loss=='support':o=replace(o,support_enabled=1)
    else:o.original.qpos[3:7]=0
    before=BodyMeasuredGuard(p,limits,a);after=BodyMeasuredGuard(p,limits,a,backend='native_numeric_v1')
    assert before.check(o,ref,wheels).reasons==after.check(o,ref,wheels).reasons
    assert not after.check(o,ref,wheels).accepted


def test_central_redaction_reuse_is_bounded_and_secrets_never_enter_text_cache():
    diagnostics._secret_key.cache_clear()
    for i in range(1100):
        value={'safe'+str(i):'safe '+str(i),'access_token':'private','nested':'bEaReR SECRET_'+str(i)}
        result=diagnostics.sanitized(value)
        assert result['access_token']=='[REDACTED]' and result['nested']=='bEaReR [REDACTED]'
    assert diagnostics._secret_key.cache_info().maxsize==1024
    before=diagnostics._secret_key.cache_info()
    assert diagnostics.sanitized('Bearer NEVER_RETAIN')=='Bearer [REDACTED]'
    assert diagnostics._secret_key.cache_info()==before
    text='same original object 917';assert diagnostics.sanitized(text)is text
    for value in({'password':'x'*5000},[1]*4097,'x'*4097):
        if isinstance(value,dict):assert diagnostics.sanitized(value)=={'password':'[REDACTED]'}
        else:
            with pytest.raises(ValueError):diagnostics.sanitized(value)
    with pytest.raises(ValueError):diagnostics.sanitized(1,_depth=33)
    with pytest.raises(ValueError):diagnostics.sanitized(1,_budget=[0])
