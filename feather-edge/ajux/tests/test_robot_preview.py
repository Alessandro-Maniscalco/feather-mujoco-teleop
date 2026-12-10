"""Real source CAD transforms against independent native FK, not motor proof."""
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import xml.etree.ElementTree as ET
import pytest
from feather_teleop_ajux.robot_preview import RobotPreview

ROOT=Path(__file__).parents[2]
URDF=ROOT/'runtime/sdk020-build/resume-site/model/urdf/URDF_C_Arm_03.urdf'
MESHES=Path(os.environ.get('FEATHER_PREVIEW_MESH_DIRECTORY',URDF.parent.parent/'meshes'))


@pytest.fixture
def actual():
    if not URDF.is_file() or not MESHES.is_dir():pytest.skip('Private verified source model unavailable')
    tree=ET.parse(URDF).getroot();values={}
    for j in tree.findall('joint'):
        if j.get('type')=='fixed':continue
        lim=j.find('limit')
        values[j.get('name')]=0. if j.get('type')=='continuous' else max(float(lim.get('lower')),min(float(lim.get('upper')),0.))
    return RobotPreview(URDF,MESHES,lambda:values),values


def test_actual_mesh_allowlist_and_complete_positions(actual):
    preview,q=actual
    assert len(preview.assets)>20 and len(preview.required)==23
    assert all(p.parent==MESHES.resolve() for p in preview.assets.values())
    assert all(set(p)=={'xyz','rpy','mesh','scale','sha256'} for l in preview.manifest['links'] for p in l['visuals'])
    assert preview.positions({})==q
    assert preview.positions({'SpL':.087})['SpL']==.087
    preview.non_arm_positions=lambda:{}
    with pytest.raises(ValueError,match='Complete'):preview.positions({'SpL':0.})


def test_missing_mesh_does_not_substitute_geometry(tmp_path):
    urdf=tmp_path/'robot.urdf'
    urdf.write_text('<robot name="fixture"><link name="base"><visual><geometry><mesh filename="package://model/absent.stl"/></geometry></visual></link></robot>')
    with pytest.raises(ValueError,match='unavailable'):RobotPreview(urdf,tmp_path,lambda:{})


def test_viewer_signed_joint_transforms_match_pinocchio(actual):
    pin=pytest.importorskip('pinocchio')
    import numpy as np
    preview,initial=actual
    node=os.environ.get('FEATHER_TEST_NODE') or shutil.which('node')
    if not node or not Path(node).is_file():pytest.skip('Node test runtime unavailable')
    cases=[dict(initial)]
    for name in ('SpL','SrL','SwL','EpL','WwL','WrL','WpL'):
        for sign in (-1,1):
            values=dict(initial);values[name]+=sign*math.radians(5);cases.append(values)
    module=(ROOT/'handoff/viewer/kinematic.js').as_uri()
    js='''import {makeJointTree,updateJointTree} from MODULE;
let data=JSON.parse(await new Promise(resolve=>{let x='';process.stdin.on('data',b=>x+=b);process.stdin.on('end',()=>resolve(x))}));
let tree=makeJointTree(data.model);let out=[];
for(let q of data.cases){updateJointTree(tree,q);let frames={};for(let [name,link]of tree.links)frames[name]=link.matrixWorld.toArray();out.push(frames)}
process.stdout.write(JSON.stringify(out));'''.replace('MODULE',json.dumps(module))
    result=subprocess.run([str(node),'--input-type=module','-e',js],input=json.dumps(dict(model=preview.manifest,cases=cases)),text=True,capture_output=True,check=True)
    all_frames=json.loads(result.stdout)
    model=pin.buildModelFromUrdf(str(URDF));data=model.createData()
    checks=0
    for values,frames in zip(cases,all_frames):
        q=pin.neutral(model)
        for name,value in values.items():
            joint=model.joints[model.getJointId(name)]
            if joint.nq==1:q[joint.idx_q]=value
            else:q[joint.idx_q:joint.idx_q+2]=[math.cos(value),math.sin(value)]
        pin.forwardKinematics(model,data,q);pin.updateFramePlacements(model,data)
        for link,matrix in frames.items():
            native=data.oMf[model.getFrameId(link)].homogeneous
            browser=np.array(matrix).reshape((4,4),order='F')
            np.testing.assert_allclose(browser,native,atol=1e-10)
            checks+=1
    assert checks==15*len(preview.manifest['links']) and checks>=400


def test_truncated_mesh_rejected_before_browser_loading(tmp_path):
    import struct
    (tmp_path/'bad.stl').write_bytes(b'\0'*80+struct.pack('<I',20)+b'\0'*50)
    urdf=tmp_path/'bad.urdf'
    urdf.write_text('<robot name="fixture"><link name="base"><visual><geometry><mesh filename="bad.stl"/></geometry></visual></link></robot>')
    with pytest.raises(ValueError,match='Truncated'):RobotPreview(urdf,tmp_path,lambda:{})
