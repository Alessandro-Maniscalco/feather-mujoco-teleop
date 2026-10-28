"""Explicit nominal tire contact plus conservative source/visual swept guards.

The rounded contact is an uncalibrated simulation model, not physical tire
evidence. Geometry admission retains a cylinder covering the entire pinned CAD
assembly AND old source cylinder through every roll angle. Source assets,
inertias, gains, friction and the default model remain unchanged.
"""
from copy import deepcopy
from pathlib import Path
import hashlib,math
import xml.etree.ElementTree as ET
import numpy as np

POLICY='cad_rounded_tire_with_source_union_guard_v1'


def _vector(text,n,default=None):
    value=np.array(default if text is None else [float(x)for x in text.split()],dtype=float)
    if value.shape!=(n,)or not np.isfinite(value).all():raise ValueError('finite_wheel_geometry_vector_required')
    return value


def _rotation(text):
    w,x,y,z=_vector(text,4,(1,0,0,0));norm=math.sqrt(w*w+x*x+y*y+z*z)
    if abs(norm-1)>1e-6:raise ValueError('unit_wheel_geometry_rotation_required')
    w,x,y,z=(v/norm for v in(w,x,y,z))
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
        [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
        [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])


def _text(values):return ' '.join(format(float(v),'.17g')for v in values)


def adapt(xml,model_root,manifest):
    """Mutate only the caller's private XML; return hashable source decisions."""
    records=[];assets={a.get('name'):a for a in xml.findall('./asset/mesh')}
    for side,suffix in(('right','R'),('left','L'),('center','C')):
        body=xml.find('.//body[@name="wheel_link_'+side+'_1"]')
        if body is None:raise ValueError('three_named_source_wheels_required')
        joints=body.findall('joint')
        if (len(joints)!=1 or joints[0].get('name')!='Bp'+suffix or
                not np.array_equal(_vector(joints[0].get('axis'),3,(0,0,1)),[0,1,0]) or
                np.any(_vector(joints[0].get('pos'),3,(0,0,0)))):
            raise ValueError('declared_wheel_roll_axis_changed')
        visuals=[g for g in body.findall('geom')if g.get('type')=='mesh'and
            g.get('contype')=='0'and g.get('conaffinity')=='0'and g.get('group')=='1']
        cylinders=[g for g in body.findall('geom')if g.get('type')=='cylinder']
        if len(visuals)!=1 or len(cylinders)!=1:raise ValueError('one_source_visual_and_contact_per_wheel_required')
        visual,contact=visuals[0],cylinders[0];mesh=assets[visual.get('mesh')]
        path=Path(model_root)/'meshes'/mesh.get('file')
        source=path.read_bytes();sha=hashlib.sha256(source).hexdigest()
        if manifest['files'].get(str(path))!=sha:raise ValueError('pinned_wheel_visual_required')
        vertices=np.array([[float(x)for x in line.split()[1:4]]for line in source.decode('ascii').splitlines()if line.startswith('v ')])
        if vertices.ndim!=2 or vertices.shape[1]!=3 or len(vertices)<100 or not np.isfinite(vertices).all():
            raise ValueError('finite_pinned_wheel_vertices_required')
        scale=_vector(mesh.get('scale'),3,(1,1,1))
        vertices=(vertices*scale)@_rotation(visual.get('quat')).T+_vector(visual.get('pos'),3,(0,0,0))
        radial=np.hypot(vertices[:,0],vertices[:,2]);radius=float(max(radial))
        outer=vertices[radial>=radius-.0001]
        low,high=float(min(outer[:,1])),float(max(outer[:,1]))
        center,half=(low+high)/2,(high-low)/2
        old_position=_vector(contact.get('pos'),3,(0,0,0));old_size=_vector(contact.get('size'),2)
        axis=_rotation(contact.get('quat'))[:,2]
        if (np.linalg.norm(np.cross(axis,[0,1,0]))>1e-10 or np.linalg.norm(old_position[[0,2]])>1e-12 or
                abs(radius-.06)>1e-6 or abs(old_size[0]-.06)>1e-12 or abs(half-.016)>1e-6 or
                abs(abs(center)-.03375)>1e-6):
            raise ValueError('declared_source_tire_outline_changed')
        contact_name='v2_tire_contact_'+side;guard_name='v2_wheel_guard_'+side
        before=dict(contact.attrib)
        guard=deepcopy(contact);guard.set('name',guard_name)
        guard_low=min(float(min(vertices[:,1])),old_position[1]-old_size[1])-1e-6
        guard_high=max(float(max(vertices[:,1])),old_position[1]+old_size[1])+1e-6
        guard_radius=max(radius,float(old_size[0]))+1e-6
        guard.set('pos',_text([0,(guard_low+guard_high)/2,0]))
        guard.set('size',_text([guard_radius,(guard_high-guard_low)/2]))
        guard.set('contype','0');guard.set('conaffinity','0');guard.set('density','0')
        guard.set('rgba','0 0 0 0');guard.set('group','3');body.append(guard)
        contact.set('name',contact_name);contact.set('type','ellipsoid')
        contact.set('pos',_text([0,center,0]));contact.set('size',_text([old_size[0],old_size[0],half]))
        # Preserve its source friction/contact softness and explicit body inertia.
        records.append(dict(body=body.get('name'),mesh_path=str(path),mesh_sha256=sha,
            vertices=len(vertices),contact_name=contact_name,guard_name=guard_name,
            source_contact=before,nominal_contact=dict(contact.attrib),guard=dict(guard.attrib),
            visual_radial_max_m=radius,visual_axial_bounds_m=[float(min(vertices[:,1])),float(max(vertices[:,1]))],
            tire_outer_axial_bounds_m=[low,high],
            physical_scope='uncalibrated rounded nominal simulation contact; geometric guard covers CAD and original source'))
    return records


def masks(model,records):
    """Replace each physical tire with its covering guard for geometry only."""
    contype=model.geom_contype.copy();affinity=model.geom_conaffinity.copy();replacements={}
    for record in records:
        physical=model.geom(record['contact_name']).id;guard=model.geom(record['guard_name']).id
        if not(contype[physical]or affinity[physical])or contype[guard]or affinity[guard]:
            raise ValueError('physical_tire_and_noncontact_guard_masks_required')
        contype[guard]=contype[physical];affinity[guard]=affinity[physical]
        contype[physical]=affinity[physical]=0;replacements[physical]=guard
    contype.flags.writeable=affinity.flags.writeable=False
    return contype,affinity,replacements
