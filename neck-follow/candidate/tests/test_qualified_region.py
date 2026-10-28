from dataclasses import replace
import copy
import numpy as np
import pytest
from region_guard_fixture import objects
from teleop_v2.qualified_region import RegionCertificate,digest,GuardContext,compiled_model_digest

def test_certificate_load_is_exact_and_numeric_arrays_cannot_be_mutated():
 p,w,q,ctx,origin,cert,*_=objects();value=cert.to_dict();loaded=RegionCertificate.from_dict(value,ctx,digest(value));assert loaded.identity==cert.identity
 for name in ('centres','margins','levers','origin_qpos','tracking_error'):
  with pytest.raises(ValueError):getattr(loaded,name).flags.writeable=True

@pytest.mark.parametrize('field',['model','configuration','limits','geometry','scene','tool_payload','coupling'])
def test_every_context_change_rejects_certificate(field):
 *_,ctx,origin,cert,guard,state,wheel=objects();value=cert.to_dict()
 with pytest.raises(ValueError,match='context'):RegionCertificate.from_dict(value,replace(ctx,**{field:'0'*64}),digest(value))

@pytest.mark.parametrize('field',['margins','levers','tracking_error','centres'])
def test_tampered_numeric_certificate_rejected(field):
 p,w,q,ctx,origin,cert,*_=objects();v=cert.to_dict();bad=copy.deepcopy(v)
 if field=='tracking_error':bad[field][0]*=.5
 else:bad[field][0][0]+=.001
 with pytest.raises(ValueError,match='pinned'):RegionCertificate.from_dict(bad,ctx,digest(v))

def test_wrong_units_nan_and_narrow_tracking_do_not_load_as_good_guard():
 from teleop_v2.region_stopping_guard import RegionGuard
 p,w,q,ctx,origin,cert,*_=objects()
 with pytest.raises(ValueError):RegionGuard(replace(cert,tracking_error=cert.tracking_error*.5),p,w,expected_context=ctx)
 with pytest.raises(ValueError):replace(cert,margins=np.full(cert.margins.shape,np.nan))
 with pytest.raises(ValueError):GuardContext(*['not-a-sha']*7)
 with pytest.raises(ValueError):RegionGuard(cert,p,w,expected_context=ctx,reaction_s=.002)

def test_compiled_model_mutation_changes_cold_context_digest():
 import mujoco
 m=mujoco.MjModel.from_xml_string('<mujoco><worldbody><body><joint/><geom type="sphere" size=".1"/></body></worldbody></mujoco>');old=compiled_model_digest(m);m.body_mass[1]*=1.01;assert compiled_model_digest(m)!=old
 old=compiled_model_digest(m);m.opt.gravity[2]-=.01;assert compiled_model_digest(m)!=old


def test_certificate_qualification_and_nested_values_are_immutable():
 from region_guard_fixture import objects
 *_,cert,g,s,w=objects()
 with pytest.raises(TypeError):cert.qualification['reaction_s']=0.
