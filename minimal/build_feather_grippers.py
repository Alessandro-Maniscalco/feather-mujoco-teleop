"""Build the local Feather Linear 4310 model from the retained pinned CAD."""
import argparse
from hashlib import file_digest
import importlib.util
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco

VENDOR_FILES = {
    'linear_4310.xml': 'b30cf347d35b72dfc0e1c32d57f1c868e4d79a02d916d6dc5b48222a80544c64',
    'assets/gripper.stl': 'd949c401186197d842ca8f9b23bfcbf24bed8461b421df06093c65e4ead21f5d',
    'assets/tip_left.stl': '03d94f53d7b5e9e1871ea6f3925c68d7a2f894b08e0c575fa0b9ed4024684ff7',
    'assets/tip_right.stl': '8f620aae9c15e00e2ea4e5bf5e9a49e7edb2d23128b8955cfacc0da8da45c72f',
}


def digest(path):
    with path.open('rb') as stream:
        return file_digest(stream, 'sha256').hexdigest()


def write_json(path, obj):
    path.write_text(json.dumps(obj, indent=2) + '\n')


def build(candidate, saved_tools, output):
    minimal = Path(__file__).resolve().parent
    candidate, saved_tools, output = (Path(p).resolve() for p in
                                      (candidate, saved_tools, output))
    manifest_path = candidate / 'profiles/model-manifest.json'
    original = json.loads(manifest_path.read_text())
    for name, expected in original['files'].items():
        if digest(Path(name)) != expected:
            raise ValueError(f'Original model file changed: {name}')
    base = Path(original['model_root'])
    if base == output:
        raise ValueError('Original unmodified model manifest required')
    parked = json.loads((minimal / 'configuration.json').read_text())
    old_model = mujoco.MjModel.from_xml_path(str(base / 'scene.xml'))
    if len(parked['initial_qpos']) != old_model.nq:
        raise ValueError('Initial pose does not match the source model')
    original_state = mujoco.MjData(old_model)
    original_state.qpos[:] = parked['initial_qpos']

    adapter_path = saved_tools / 'hand_adapter.py'
    spec = importlib.util.spec_from_file_location('retained_tool_adapter', adapter_path)
    adapter = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(adapter)
    profile_path = saved_tools / 'hands/i2rt_linear_4310.json'
    profile = adapter.load_profile(profile_path)
    vendor = saved_tools / 'hands/i2rt_linear_4310'
    for name, expected in VENDOR_FILES.items():
        if digest(vendor / name) != expected:
            raise ValueError(f'I2RT source file changed: {name}')
    source_files = [adapter_path, profile_path, *(vendor / name for name in VENDOR_FILES)]
    xml = ET.parse(base / 'scene.xml').getroot()
    xml.find('compiler').set('meshdir', str(base / 'meshes'))
    adapter.attach_hands(xml, profile)
    xml.set('model', 'Feather C-Arm 03 with I2RT Linear 4310')
    replaced_bodies = set()
    for side in ('left', 'right'):
        tool = profile['sides'][side]
        replaced_bodies.add(tool['parent_body'])
        source_files.append(Path(tool['wrist_replacement']['mesh_path']))
        wrist=xml.find(f".//body[@name='{tool['parent_body']}']")
        for axis in ('x','y','z'):
            debug=wrist.find(f"geom[@name='{side}_tcp_{axis}']")
            if debug is None or debug.get('contype')!='0' or debug.get('conaffinity')!='0':
                raise ValueError('Expected non-contact wrist axes')
            debug.set('rgba','0 0 0 0')
        prefix = 'tool_' + side + '_'
        hand = xml.find(f".//body[@name='{prefix}gripper']")
        for body in hand.iter('body'):
            body.set('gravcomp', '1')
        for joint in hand.iter('joint'):
            joint.set('damping', '4')
        for geom in hand.iter('geom'):
            if geom.get('group') != '3':
                geom.set('group', '1')
                geom.set('rgba', '0.075 0.08 0.085 1')
    output.mkdir(exist_ok=False, parents=True)
    (output / 'meshes').symlink_to(base / 'meshes', target_is_directory=True)
    (output / 'original.urdf').symlink_to(base / 'original.urdf')
    scene = output / 'scene.xml'
    ET.ElementTree(xml).write(scene, encoding='unicode')
    new_model = mujoco.MjModel.from_xml_path(str(scene))
    new_state = mujoco.MjData(new_model)
    for jid in range(old_model.njnt):
        name = old_model.joint(jid).name
        new_state.joint(name).qpos[:] = original_state.joint(name).qpos
    for side in ('left', 'right'):
        for jaw in ('joint7', 'joint8'):
            new_state.joint(f'tool_{side}_{jaw}').qpos[:] = .0475
    parked['initial_qpos'] = new_state.qpos.tolist()
    parked['operator_translation_gain'] = 1.0
    for entry in parked['files']:
        entry[0] = str(candidate / 'profiles' / Path(entry[0]).name)

    # The original component hulls include the old fingers. Keep every other
    # hull and use the retained proximal wrist mesh for these two assemblies.
    collision = json.loads(Path(original['collision_profile']).read_text())
    collision['meshes'] = [r for r in collision['meshes'] if r['body'] not in replaced_bodies]
    collision_path = output / 'collision-parts.json'
    write_json(collision_path, collision)
    model_files = {str(output / 'original.urdf'), str(scene), str(collision_path)}
    for mesh in xml.findall('./asset/mesh'):
        model_files.add(str(output / 'meshes' / mesh.attrib['file']))
    replacement = dict(original, model_root=str(output), collision_profile=str(collision_path),
                       files={name: digest(Path(name)) for name in sorted(model_files)})
    write_json(output / 'source-inputs.json', {str(path): digest(path) for path in source_files})
    generated_manifest = output / 'model-manifest.json'
    write_json(generated_manifest, replacement)
    parked['model_manifest'] = [generated_manifest.name, digest(generated_manifest)]
    write_json(output / 'configuration.json', parked)
    print(f'Generated {scene}, with {new_model.nq - old_model.nq} jaw joints.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('candidate')
    parser.add_argument('saved_tools')
    parser.add_argument('output')
    args = parser.parse_args()
    build(args.candidate, args.saved_tools, args.output)
