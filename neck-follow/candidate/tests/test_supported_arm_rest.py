"""Explicit supported-arm rest criteria preserve all other motion/model limits."""
import json
from dataclasses import replace
import numpy as np
import pytest
from teleop_v2.model import SimulationProfile
from teleop_v2.body_plant import BodyPlant
from test_body_plant import inputs,PARK

@pytest.mark.parametrize('value',[None,'other',True])
def test_unknown_or_unpaired_rest_policy_rejected(inputs,tmp_path,value):
 raw=dict(inputs[0].raw,supported_arm_rest_policy=value,stationary_acceleration_rad_s2=.2)
 p=tmp_path/'profile.json';p.write_text(json.dumps(raw))
 with pytest.raises(ValueError,match='supported_arm_rest'):SimulationProfile.load(p)

@pytest.mark.parametrize('change',[{'stationary_acceleration_rad_s2':.05},{'stationary_acceleration_rad_s2':True},{'stationary_velocity_rad_s':.003}])
def test_supported_rest_requires_its_exact_dimensioned_pair(inputs,tmp_path,change):
 raw=dict(inputs[0].raw,supported_arm_rest_policy='acceleration_point2_v1',stationary_acceleration_rad_s2=.2);raw.update(change)
 p=tmp_path/'profile.json';p.write_text(json.dumps(raw))
 with pytest.raises(ValueError,match='supported_arm_rest'):SimulationProfile.load(p)

def test_rest_profile_changes_only_arm_rest_acceleration_and_authority_identity(inputs,tmp_path):
 profile,limits,q,_=inputs
 raw=dict(profile.raw,supported_arm_rest_policy='acceleration_point2_v1',stationary_acceleration_rad_s2=.2)
 f=tmp_path/'profile.json';f.write_text(json.dumps(raw));selected=SimulationProfile.load(f)
 old,new=BodyPlant(profile,limits,q,PARK),BodyPlant(selected,limits,q,PARK)
 assert old.model.identity!=new.model.identity
 assert old.actuation_policy['compiled_sha256']==new.actuation_policy['compiled_sha256']
 assert np.array_equal(old._gains,new._gains)and np.array_equal(old._bias,new._bias)
 assert np.array_equal(old._rest_v,new._rest_v)
 assert np.all(old._rest_a[:14]==.05)and np.all(new._rest_a[:14]==.2)
 assert np.array_equal(old._rest_a[14:],new._rest_a[14:])
 assert np.array_equal(old.model.mj.actuator_forcerange,new.model.mj.actuator_forcerange)
 # Boundary guard only: synthetic qacc is not an actuation/G1 claim.
 new.data.qvel[:]=0;new.data.qacc[:]=0
 new.data.qacc[new.body_dofs[0]]=.2;assert new._at_rest()
 new.data.qacc[new.body_dofs[0]]=.200001;assert not new._at_rest()
 new.data.qacc[:]=0;new.data.qvel[new.body_dofs[0]]=.002001;assert not new._at_rest()
