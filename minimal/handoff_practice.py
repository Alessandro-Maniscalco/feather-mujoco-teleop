"""Build a run-local Linear 4310 practice scene with a physical pickup prop."""
from hashlib import sha256
import json
from math import atan2, cos, hypot, sin
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from teleop_v2.linear_grippers import HALF_STROKE_M

SIDES = ('left', 'right')


def prepare_scene(manifest_path, run_directory, config, arm):
    manifest = json.loads(manifest_path.read_text())
    original = Path(manifest['model_root'])
    source = original / 'scene.xml'
    scene_bytes = source.read_bytes()
    if sha256(scene_bytes).hexdigest() != manifest['files'][str(source)]:
        raise ValueError('simulation scene hash mismatch')
    xml = ET.fromstring(scene_bytes)
    room = xml.find('worldbody')
    position = (.52, .025, .532)
    stand = ET.SubElement(room, 'body', name='handoff_stand', pos='.52 .025 0')
    ET.SubElement(stand, 'geom', name='handoff_stand_base', type='box',
                  pos='0 0 .025', size='.095 .07 .025', rgba='.22 .27 .33 1')
    ET.SubElement(stand, 'geom', name='handoff_pedestal', type='box',
                  pos='0 0 .2655', size='.035 .022 .2155', rgba='.27 .33 .42 1')
    prop = ET.SubElement(room, 'body', name='handoff_baton', pos=' '.join(map(str, position)))
    ET.SubElement(prop, 'freejoint', name='handoff_baton_free')
    span = (.045, .12)
    heading = atan2(span[1], span[0])
    ET.SubElement(prop, 'geom', name='handoff_baton_contact', type='box',
                  pos='0 0 -.04', size=f'{hypot(*span)} .009 .011',
                  quat=f'{cos(heading/2)} 0 0 {sin(heading/2)}',
                  rgba='.95 .39 .04 1', mass='.006', friction='2 .02 .002',
                  condim='4', priority='1', contype='0', conaffinity='1')
    pad_targets = ['handoff_baton_contact']
    for side, sign, color in (('left', 1, '.99 .39 .04 1'), ('right', -1, '1 .77 .08 1')):
        grip_position = f'{sign*span[0]} {sign*span[1]} 0'
        handle = f'handoff_baton_{side}_handle'
        ET.SubElement(prop, 'geom', name=handle, type='box', pos=grip_position, size='.027 .018 .017',
                      rgba=color, mass='.008', contype='0', conaffinity='1')
        ET.SubElement(prop, 'geom', type='box', pos=f'{sign*span[0]} {sign*span[1]} -.024',
                      size='.009 .008 .014', rgba=color, mass='.001',
                      contype='0', conaffinity='0')
        ET.SubElement(prop, 'site', name=handle, pos=grip_position, size='.001', rgba='0 0 0 0')
        pad_targets.append(handle)
    # Add flat rubber gripping faces to the practice jaws. The curved CAD
    # meshes still contact the scene and one another. Only the baton uses
    # the flat faces instead of the bare curved mesh.
    contacts = xml.find('contact')
    equality = xml.find('equality')
    if equality is None:
        equality = ET.SubElement(xml, 'equality')
    for side in SIDES:
        ET.SubElement(equality, 'weld', name=f'handoff_{side}_grasp',
                      body1=f'tool_{side}_gripper', body2='handoff_baton',
                      active='false', solref='.025 1')
        for jaw, pos, quat in (
                ('left', '-.0640902 .023995 -.0510229', '-.5 .499998 .500002 -.5'),
                ('right', '-.0238013 -.0640905 -.0511005', '.7071083 .7071053 0 0')):
            body = room.find(f".//body[@name='tool_{side}_tip_{jaw}']")
            mesh = body.find('geom')
            mesh.set('contype', '8')
            mesh.set('conaffinity', '9')
            pad = f'tool_{side}_tip_{jaw}_practice_pad'
            ET.SubElement(body, 'geom', name=pad, type='box', pos=pos, quat=quat,
                          size='.026 .006 .019', rgba='.18 .20 .24 1',
                          mass='0', contype='0', conaffinity='0')
            for target in pad_targets:
                # A finite rubber patch resists rolling as well as sliding.
                ET.SubElement(contacts, 'pair', geom1=pad, geom2=target,
                              condim='6', friction='2.5 2.5 .02 .018 .018', solref='.012 1')
    # The stand and free object break the infinite floor symmetry. Retain
    # ordinary measured collision checks in this explicit practice scene.
    arm.pop('scene_root_policy', None)
    arm.pop('scene_root_policy_approval_sha256', None)
    arm['practice_directional_collision'] = 'self_only_v1'
    config['initial_qpos'].extend((*position, 1., 0., 0., 0.))

    scene = run_directory / 'scene.xml'
    scene.write_bytes(ET.tostring(xml))
    (run_directory / 'meshes').symlink_to(original / 'meshes', target_is_directory=True)
    (run_directory / 'original.urdf').symlink_to(original / 'original.urdf')
    files = {}
    for name, digest in manifest['files'].items():
        path = Path(name)
        if path == source:
            continue
        if path.is_relative_to(original) and path.relative_to(original).parts[0] in ('meshes', 'original.urdf'):
            path = run_directory / path.relative_to(original)
        files[str(path)] = digest
    files[str(scene)] = sha256(scene.read_bytes()).hexdigest()
    manifest.update(model_root=str(run_directory), files=files)
    output = run_directory / manifest_path.name
    data = (json.dumps(manifest, indent=2) + '\n').encode()
    output.write_bytes(data)
    config['model_manifest'][1] = sha256(data).hexdigest()


def observe_prop(plant, geom_id):
    """Read the current prop position and real MuJoCo contact partners."""
    model, data = plant.model.mj, plant.data
    body = model.geom_bodyid[geom_id]
    partners = set()
    tips_touching = False
    stand_links = set()
    floor_links = set()
    stand_body = model.body('handoff_stand').id
    floor = model.geom('floor').id
    for contact in data.contact:
        first, second = contact.geom
        if model.geom_bodyid[first] == body:
            partners.add(int(second))
        if model.geom_bodyid[second] == body:
            partners.add(int(first))
        if contact.dist <= 0:
            if model.geom_bodyid[first] == stand_body:
                stand_links.add(model.body(model.geom_bodyid[second]).name or 'world')
            if model.geom_bodyid[second] == stand_body:
                stand_links.add(model.body(model.geom_bodyid[first]).name or 'world')
            if first == floor:
                floor_links.add(model.body(model.geom_bodyid[second]).name)
            if second == floor:
                floor_links.add(model.body(model.geom_bodyid[first]).name)
            bodies = sorted(model.body(model.geom_bodyid[geom]).name for geom in contact.geom)
            tips_touching |= (bodies[0].startswith('tool_left_tip_') and
                              bodies[1].startswith('tool_right_tip_'))
    return dict(position_m=data.xpos[body].tolist(),
                rotation=data.xmat[body].tolist(),
                handles_m={side: data.site(f'handoff_baton_{side}_handle').xpos.tolist()
                           for side in SIDES},
                contacts=sorted(model.geom(geom).name or model.body(model.geom_bodyid[geom]).name
                                for geom in partners),
                held_by=next((side for side in SIDES if data.eq_active[model.equality(f'handoff_{side}_grasp').id]), None),
                stand_contacts=sorted(stand_links),
                floor_contacts=sorted(floor_links),
                tips_touching=tips_touching)


class PracticeGrasp:
    """Keep the practice baton from slipping after a real two-pad pinch."""

    def __init__(self, plant, prop_body):
        self.model, self.data = plant.model.mj, plant.data
        self.prop_body = prop_body
        self.palms = tuple(self.model.body(f'tool_{side}_gripper').id for side in SIDES)
        self.welds = tuple(self.model.equality(f'handoff_{side}_grasp').id for side in SIDES)
        self.pads = tuple(tuple(self.model.geom(f'tool_{side}_tip_{jaw}_practice_pad').id
                                for jaw in SIDES) for side in SIDES)
        self.holder = None

    def update(self, targets):
        if self.holder is not None:
            target = targets[self.holder]
            # A stale command or Stop leaves the last physical grip held.
            if target is None or target <= .6 * HALF_STROKE_M:
                return
            self.data.eq_active[self.welds[self.holder]] = False
            self.holder = None

        touching = set()
        for contact in self.data.contact:
            first, second = contact.geom
            if self.model.geom_bodyid[first] == self.prop_body:
                touching.add(int(second))
            if self.model.geom_bodyid[second] == self.prop_body:
                touching.add(int(first))
        for index, target in enumerate(targets):
            if target is not None and target <= .5 * HALF_STROKE_M and touching.issuperset(self.pads[index]):
                self._attach(index)
                return

    def _attach(self, index):
        data = self.data
        palm = self.palms[index]
        relative = self.model.eq_data[self.welds[index]]
        # Keep the exact measured pose at acquisition or transfer.
        relative[:3] = 0.
        relative[3:6] = data.xmat[palm].reshape(3, 3).T @ (data.xpos[self.prop_body] - data.xpos[palm])
        conjugate = data.xquat[palm] * np.array([1., -1., -1., -1.])
        mujoco.mju_mulQuat(relative[6:10], conjugate, data.xquat[self.prop_body])
        data.eq_active[self.welds[index]] = True
        self.holder = index
