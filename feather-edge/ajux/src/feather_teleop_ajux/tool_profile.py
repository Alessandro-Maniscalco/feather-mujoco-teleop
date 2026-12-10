"""Tool-specific TCP/payload/collision contract for the common arm IK.

No SDK calls, gravity updates, gripper driver or permission to move. The native
owner must separately accept payload/support, swept path and motor authority.
"""
import hashlib
import json
from pathlib import Path
from types import MappingProxyType

from .site_contract import number
from .physical_registration import fingerprint


class ToolProfile:
    def __init__(self, values):
        from .arm_kinematics import transform
        keys={'schema','id','configuration','model_sha256','site_approved','sides'}
        if not isinstance(values,dict) or set(values)!=keys or values['schema']!='teleop-tool-v1':
            raise ValueError('Explicit tool profile required')
        if values['configuration'] not in ('bare_wrists','grippers'):
            raise ValueError('Unknown tool configuration')
        if type(values['site_approved']) is not bool:
            raise ValueError('Explicit site approval required')
        if not isinstance(values['id'],str) or not values['id'] or len(values['id'])>64:
            raise ValueError('Explicit bounded tool identity required')
        fingerprint(values['model_sha256'])
        if not isinstance(values['sides'],dict) or set(values['sides'])!={'left','right'}:
            raise ValueError('Both arm tools required')
        bindings={};payloads={};geometry={}
        for side,spec in values['sides'].items():
            if not isinstance(spec,dict) or set(spec)!={'tcp','added_mass_kg','added_com_m','collision_geometry_sha256'}:
                raise ValueError('TCP, added payload and collision geometry required')
            tcp=spec['tcp']
            if not isinstance(tcp,dict) or set(tcp)!={'link','position_m','quaternion_xyzw'} or not isinstance(tcp['link'],str) or not tcp['link']:
                raise ValueError('Measured tool TCP required')
            try:transform(tcp)
            except (TypeError,KeyError):raise ValueError('Measured tool TCP required') from None
            try:mass=number(spec['added_mass_kg'])
            except (TypeError,ValueError):raise ValueError('Measured added tool mass required') from None
            if mass<0 or (values['configuration']=='bare_wrists' and mass!=0):
                raise ValueError('Bare wrists have no added gripper payload')
            com=spec['added_com_m']
            if not isinstance(com,(tuple,list)) or len(com)!=3:
                raise ValueError('Measured added payload centre required')
            com=tuple(number(v) for v in com)
            if mass==0 and any(com):raise ValueError('Zero added payload has zero added centre')
            fingerprint(spec['collision_geometry_sha256'])
            bindings[side]=MappingProxyType(dict(link=tcp['link'],position_m=tuple(tcp['position_m']),quaternion_xyzw=tuple(tcp['quaternion_xyzw'])))
            payloads[side]=MappingProxyType(dict(added_mass_kg=mass,added_com_m=com))
            geometry[side]=spec['collision_geometry_sha256']
        self.id=values['id'];self.configuration=values['configuration']
        self.model_sha256=values['model_sha256'];self.site_approved=values['site_approved']
        self.bindings=MappingProxyType(bindings);self.payloads=MappingProxyType(payloads)
        self.geometry=MappingProxyType(geometry)
        self.sha256=hashlib.sha256(json.dumps(values,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()

    def kinematics(self, site, urdf, *, require_site_approval=False):
        from .arm_kinematics import ArmKinematics
        if site.model_sha256!=self.model_sha256:raise ValueError('Tool/arm model fingerprint differs')
        if require_site_approval and not self.site_approved:raise ValueError('Tool calibration/payload/geometry needs site approval')
        result=ArmKinematics(site,urdf,self.bindings)
        result.tool_profile=dict(id=self.id,configuration=self.configuration,sha256=self.sha256,
            site_approved=self.site_approved,grippers_installed=self.configuration=='grippers',
            gripper_control_qualified=False)
        return result


def load_tool_profile(path):
    return ToolProfile(json.loads(Path(path).read_text()))
