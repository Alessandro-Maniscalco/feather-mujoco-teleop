"""Local URDF/STL visual preview, not a simulator or collision validator.

Only explicitly referenced meshes are served. Private model assets stay out of
the portable/source package. Non-arm positions must be supplied by the site.
"""
import hashlib
import struct
from pathlib import Path
import xml.etree.ElementTree as ET
from .site_contract import number


def vector(text, default):
    result=[number(x) for x in (text or default).split()]
    if len(result)!=3:raise ValueError('URDF vector requires three values')
    return result


def origin(node):
    item=node.find('origin')
    return dict(xyz=vector(item.get('xyz') if item is not None else None,'0 0 0'),
                rpy=vector(item.get('rpy') if item is not None else None,'0 0 0'))


class RobotPreview:
    def __init__(self, urdf, mesh_directory, non_arm_positions):
        self.urdf=Path(urdf)
        self.model_sha256=hashlib.sha256(self.urdf.read_bytes()).hexdigest()
        self.non_arm_positions=non_arm_positions
        mesh_directory=Path(mesh_directory).resolve()
        tree=ET.parse(urdf).getroot()
        self.assets={}
        links=[]
        for link in tree.findall('link'):
            visuals=[]
            for visual in link.findall('visual'):
                mesh=visual.find('geometry/mesh')
                if mesh is None:raise ValueError('Preview currently requires STL visual meshes')
                name=Path(mesh.get('filename')).name
                path=(mesh_directory/name).resolve()
                if path.parent!=mesh_directory or path.suffix.lower()!='.stl' or not path.is_file():
                    raise ValueError('Referenced STL asset unavailable: '+name)
                key=hashlib.sha256(name.encode()).hexdigest()[:16]
                raw=path.read_bytes()
                if len(raw)<84 or len(raw)!=84+50*struct.unpack_from('<I',raw,80)[0]:
                    raise ValueError('Truncated or non-binary STL, supply intact source: '+name)
                self.assets[key]=path
                visuals.append(dict(origin(visual),mesh='/mesh/'+key,
                                    scale=vector(mesh.get('scale'),'1 1 1'),
                                    sha256=hashlib.sha256(raw).hexdigest()))
            links.append(dict(name=link.get('name'),visuals=visuals))
        joints=[]
        for joint in tree.findall('joint'):
            axis=joint.find('axis')
            joints.append(dict(origin(joint),name=joint.get('name'),type=joint.get('type'),
                               parent=joint.find('parent').get('link'),child=joint.find('child').get('link'),
                               axis=vector(axis.get('xyz') if axis is not None else None,'1 0 0')))
        self.required={j['name'] for j in joints if j['type']!='fixed'}
        self.manifest=dict(name=tree.get('name'),model_sha256=self.model_sha256,links=links,joints=joints,
                           scope='URDF visual/FK preview, no physics or collision clearance')

    def positions(self, arm_positions):
        values=dict(self.non_arm_positions())
        values.update(arm_positions)
        if set(values)!=self.required:
            raise ValueError('Complete measured/explicitly parked model positions required for preview')
        return {name:number(value) for name,value in values.items()}
