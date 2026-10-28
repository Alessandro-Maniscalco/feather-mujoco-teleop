"""Pinned CAD/source enclosure, actual masks and complete pair preservation."""
import hashlib,json
import xml.etree.ElementTree as ET
from pathlib import Path
import mujoco,numpy as np
import pytest
from teleop_v2.model import PROJECT,RobotModel,SimulationProfile
from teleop_v2.wheel_geometry import POLICY
from teleop_v2.body_geometry import BodyGeometry


@pytest.fixture(scope='module')
def models():
    p=SimulationProfile.load(PROJECT/'profiles/normal-teleop-zed-floor-xr90-pair-prospective.json')
    return RobotModel(profile=p),RobotModel(profile=p,wheel_geometry_policy=POLICY)


def test_new_physics_is_explicit_distinct_and_preserves_source_dynamics_and_bytes(models):
    old,new=models;a,b=old.mj,new.mj
    assert old.identity!=new.identity and not old.wheel_geometry
    assert b.ngeom==a.ngeom+3 and b.nq==a.nq and b.nv==a.nv and b.nu==a.nu
    for name in ('body_mass','body_inertia','body_ipos','body_iquat','body_gravcomp','dof_damping',
                 'dof_armature','dof_frictionloss','actuator_gainprm','actuator_biasprm','actuator_forcerange'):
        assert np.array_equal(getattr(a,name),getattr(b,name)),name
    for path,sha in new.manifest['files'].items():
        assert hashlib.sha256(Path(path).read_bytes()).hexdigest()==sha
    assert not new.collision_contype.flags.writeable and not new.collision_conaffinity.flags.writeable
    with pytest.raises(ValueError,match='explicit_wheel_geometry_policy'):
        RobotModel(wheel_geometry_policy='implicit_tire_fix')


@pytest.mark.parametrize('index',range(3))
def test_all_visual_vertices_and_old_contact_enclosed_for_every_roll_angle(models,index):
    old,new=models;m=new.mj;r=new.wheel_geometry[index]
    raw=np.array([[float(x)for x in line.split()[1:4]]for line in Path(r['mesh_path']).read_text().splitlines()if line.startswith('v ')])
    body=old.mj.body(r['body']).id
    visual=next(i for i in range(old.mj.ngeom)if old.mj.geom_bodyid[i]==body and old.mj.geom_group[i]==1)
    # Compilation recenters meshes in their principal-axis frame. Derive the
    # source-body points independently from the preserved XML, not compiled
    # geom_quat applied to uncompiled OBJ vertices.
    xml=ET.fromstring(old.xml);element=xml.find('.//body[@name="'+r['body']+'"]/geom[@group="1"]')
    mesh=xml.find('./asset/mesh[@name="'+element.get('mesh')+'"]')
    rotation=np.empty(9);mujoco.mju_quat2Mat(rotation,np.fromstring(element.get('quat','1 0 0 0'),sep=' '))
    points=(raw*np.fromstring(mesh.get('scale','1 1 1'),sep=' '))@rotation.reshape(3,3).T+np.fromstring(element.get('pos','0 0 0'),sep=' ')
    # Independently verify the compiled visual has the same world/body bounds.
    meshid=old.mj.geom_dataid[visual];begin=old.mj.mesh_vertadr[meshid];count=old.mj.mesh_vertnum[meshid]
    compiled=old.mj.mesh_vert[begin:begin+count].astype(float)
    mujoco.mju_quat2Mat(rotation,old.mj.geom_quat[visual])
    compiled=compiled@rotation.reshape(3,3).T+old.mj.geom_pos[visual]
    assert np.allclose(compiled.min(axis=0),points.min(axis=0),atol=2e-8,rtol=0)
    assert np.allclose(compiled.max(axis=0),points.max(axis=0),atol=2e-8,rtol=0)
    guard=m.geom(r['guard_name']).id;contact=m.geom(r['contact_name']).id
    center=m.geom_pos[guard,1];radius,half=m.geom_size[guard,:2]
    assert np.all(np.hypot(points[:,0],points[:,2])<=radius)
    assert np.all(abs(points[:,1]-center)<=half)
    # All wheel rolls preserve radial norm and axial coordinate. Include the
    # complete original source cylinder, not only the smaller rounded patch.
    oldgeom=next(i for i in range(old.mj.ngeom)if old.mj.geom_bodyid[i]==body and int(old.mj.geom_type[i])==int(mujoco.mjtGeom.mjGEOM_CYLINDER))
    assert old.mj.geom_size[oldgeom,0]<=radius
    assert abs(old.mj.geom_pos[oldgeom,1]-center)+old.mj.geom_size[oldgeom,1]<=half
    assert int(m.geom_type[contact])==int(mujoco.mjtGeom.mjGEOM_ELLIPSOID)
    assert max(m.geom_size[contact,:2])<=radius
    assert abs(m.geom_pos[contact,1]-center)+m.geom_size[contact,2]<=half
    assert m.geom_contype[guard]==m.geom_conaffinity[guard]==0
    assert m.geom_contype[contact]and m.geom_conaffinity[contact]
    assert new.collision_contype[contact]==new.collision_conaffinity[contact]==0
    assert new.collision_contype[guard]and new.collision_conaffinity[guard]


def test_actual_validator_preserves_every_original_pair_and_wheel_roll_proof(models):
    old,new=models;a,b=BodyGeometry(old),BodyGeometry(new)
    replacements={}
    by_body={r['body']:r for r in new.wheel_geometry}
    for oldid in np.unique(np.r_[a.first,a.second]):
        oldid=int(oldid);name=old.mj.geom(oldid).name;body=old.mj.body(int(old.mj.geom_bodyid[oldid])).name
        if body in by_body and int(old.mj.geom_type[oldid])==int(mujoco.mjtGeom.mjGEOM_CYLINDER):
            replacements[oldid]=new.mj.geom(by_body[body]['guard_name']).id
        else:
            # Source includes unnamed primitives. Preserve their ordered
            # identity within the named body, excluding only the added guard.
            oldbody=int(old.mj.geom_bodyid[oldid]);newbody=new.mj.body(body).id
            oldparts=np.flatnonzero(old.mj.geom_bodyid==oldbody).tolist()
            newparts=[int(i)for i in np.flatnonzero(new.mj.geom_bodyid==newbody)
                if int(i)not in new.wheel_guard_replacements.values()]
            assert len(oldparts)==len(newparts)
            newid=newparts[oldparts.index(oldid)]
            for attr in ('geom_type','geom_pos','geom_quat','geom_size','geom_dataid','geom_contype','geom_conaffinity'):
                assert np.array_equal(getattr(old.mj,attr)[oldid],getattr(new.mj,attr)[newid]),(body,name,attr)
            replacements[oldid]=newid
    expected={(min(replacements[int(x)],replacements[int(y)]),max(replacements[int(x)],replacements[int(y)])):float(c)
        for x,y,c in zip(a.first,a.second,a.clearances)}
    actual={(min(int(x),int(y)),max(int(x),int(y))):float(c)for x,y,c in zip(b.first,b.second,b.clearances)}
    assert actual==expected and len(actual)==67896
    assert len(a.invariant_dofs)==len(b.invariant_dofs)==3
    physical=set(new.wheel_guard_replacements);guards=set(new.wheel_guard_replacements.values())
    active=set(b.first)|set(b.second)
    assert not active&physical and guards<=active
