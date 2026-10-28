from dataclasses import replace
import json
import pytest
from teleop_v2.actions import DirectSelectionWitness,decode_action,encode_action
from test_measured_selection import fixture,_module
from test_actions import ActionRig

@pytest.mark.parametrize('side',('left','right'))
@pytest.mark.parametrize('offset',(0.,.059,.061))
def test_direct_measured_point_selects_only_corresponding_hand(side,offset):
    _,runtime,frame,obs,_=fixture();select=_module.DirectMeasuredSelection(runtime,'stereo')
    p=runtime.last_observation.wrists[side][0].copy();p[0]+=offset
    witness=DirectSelectionWitness(1,100,tuple(p))
    result=select(side,witness,frame,obs,200)
    assert bool(result)==(offset<=.06)
    if result:assert result.anchor.position==(.3,.4,.5)

@pytest.mark.parametrize('failure',('wrong_hand','drift','rotation','old_measurement','legacy_ray','coordinate_frame','nonfinite'))
def test_direct_rejects_bad_geometry_and_ray_even_when_it_aims_at_hand(failure):
    _,runtime,frame,obs,ray=fixture();select=_module.DirectMeasuredSelection(runtime,'stereo');now=200
    witness=DirectSelectionWitness(1,100,(1.,.2,0.))
    if failure=='wrong_hand':witness=replace(witness,point_world=(1.,-.2,0.))
    if failure=='drift':runtime.last_observation.wrists['left'][0][0]+=.0051
    if failure=='rotation':runtime.last_observation.wrists['left']=(runtime.last_observation.wrists['left'][0],-runtime.last_observation.wrists['left'][1])
    if failure=='old_measurement':now=250_000_101
    if failure=='legacy_ray':witness=ray
    if failure=='coordinate_frame':witness=replace(witness,coordinate_frame='xr')
    if failure=='nonfinite':witness=replace(witness,point_world=(float('nan'),0.,0.))
    assert select('left',witness,frame,obs,now) is None

@pytest.mark.parametrize('fault',(None,'mixed','unknown_mode','missing','future','wrong_frame','bad_point'))
def test_strict_direct_wire_union_and_original_edge_authority(fault):
    r=ActionRig();a=r.wire_grab();edge=a.selection
    a=replace(a,selection=DirectSelectionWitness(edge.grip_edge_generation,edge.grip_edge_source_ns,(.3,.4,.5)))
    raw=encode_action(a);assert len(raw)<=1200 and decode_action(raw)==a
    if fault is None:
        assert r.send(a).accepted
        assert isinstance(r.calls[-1][1],DirectSelectionWitness)
        return
    value=json.loads(raw);w=value['payload']['selection']
    if fault=='mixed':w['ray_direction']=[1,0,0]
    if fault=='unknown_mode':w['mode']='unknown'
    if fault=='missing':del w['point_world']
    if fault=='future':w['grip_edge_source_ns']=a.source_time_ns+1
    if fault=='wrong_frame':w['coordinate_frame']='xr'
    if fault=='bad_point':w['point_world']=[1,2]
    with pytest.raises(ValueError):decode_action(json.dumps(value).encode())
