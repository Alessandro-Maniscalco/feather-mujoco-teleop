"""Allowlisted SDK 0.2.0 qualification package; no secrets/drivers/SDK binaries."""
import argparse
import hashlib
import json
import zipfile
from pathlib import Path

root=Path(__file__).resolve().parents[1]


def build(wheel, output):
    wheel=Path(wheel)
    if wheel.name!='feather_teleop_ajux-0.1.0-py3-none-any.whl':
        raise ValueError('Expected the built pure Python application wheel')
    entries={}
    with zipfile.ZipFile(wheel) as w:
        for source in sorted((root/'ajux/src/feather_teleop_ajux').rglob('*.py')):
            relative=source.relative_to(root/'ajux/src').as_posix()
            if w.read(relative)!=source.read_bytes():
                raise ValueError('Rebuild wheel: source mismatch '+relative)
            entries['src/'+relative]=source.read_bytes()
    files=[
        'handoff/probe_site.py','handoff/dry_run.py','handoff/camera_dry_run.py',
        'handoff/sdk020_rehearsal.py','handoff/qualify_arm_model.py','handoff/attach_sdk_owner.py',
        'handoff/start_joint_check.py','handoff/start_arm_teleop.py','docs/JOINT36_SITE_CHECK.md',
        'docs/JOINT36_REPORT.md','docs/JOINT36_FILES_CHANGED.md',
        'handoff/qualify_sdk_source.py','handoff/qualify_zed_capture.py',
        'handoff/qualify_preview_receiver.py','handoff/zed2i-camera.rules',
        'handoff/sdk020-profile.template.json','handoff/profile-template.json',
        'docs/SDK020_DEPLOYMENT.md','docs/HARDWARE_SITE_CHECKLIST.md',
        'docs/HARDWARE_ONSITE_GAMEPLAN.md','docs/evidence/sdk020/qualification.json',
        'docs/evidence/sdk020/model-ik.json','ajux/pyproject.toml',
        'docs/REFERENCE_TELEOP_REVIEW.md','docs/ZED_CAMERA_PREVIEW.md',
        'docs/STEREO_PREVIEW.md','docs/SDK_BINDING_GAPS.md',
        'docs/PHYSICAL_CLIENT.md','docs/SDK020_BOOTSTRAP_REVIEW.md',
        'docs/NATIVE_REGISTRATION_REPORT.md','handoff/SDK020_RUNTIME.md',
        'docs/REFERENCE_INTEGRATION_REPORT.md',
        'docs/VALIDATION34_RUNBOOK.md',
        'docs/FEATHER_START_RECORD_TOOLS.md','handoff/tools/bare_wrists.template.json',
        'docs/START35_REPORT.md','docs/START35_FILES_CHANGED.md',
        'handoff/tools/grippers.template.json','handoff/recording-credentials.template.json',
        'docs/evidence/sdk020/control30-local-qualification.json',
        'docs/evidence/sdk020/site-qualification.json',
        'ajux/tests/test_sdk020_bridge.py','ajux/tests/test_sdk_deploy.py',
        'ajux/tests/test_site_profile.py','ajux/tests/test_arm_kinematics.py',
        'ajux/tests/test_site_contract.py','ajux/tests/test_sdk_gateway.py',
        'ajux/tests/test_camera_contract.py','ajux/tests/test_site_probe.py',
        'ajux/tests/test_zed_capture.py','ajux/tests/test_camera_preview.py',
        'ajux/tests/test_sdk020_owner.py','ajux/tests/test_sdk020_bootstrap.py',
        'ajux/tests/test_sdk020_clock.py','ajux/tests/test_sdk020_runtime.py',
        'ajux/tests/test_sdk020_source_replay.py',
        'ajux/tests/test_physical_transport.py','ajux/tests/test_physical_service.py',
        'ajux/tests/test_physical_registration.py','ajux/tests/test_physical_registration_native.py',
        'ajux/tests/test_registration_publisher.py',
        'ajux/tests/test_runtime_diagnostics.py','ajux/tests/test_operator_diagnostics.py',
        'ajux/tests/test_state_publisher.py','ajux/tests/test_timing.py',
        'ajux/tests/test_tool_profile.py','ajux/tests/test_session_recording.py',
        'ajux/tests/test_joint_check.py','ajux/tests/test_robot_preview.py',
    ]
    files.extend(p.relative_to(root).as_posix() for p in sorted((root/'handoff/viewer').rglob('*')) if p.is_file())
    for name in files:entries[name]=(root/name).read_bytes()
    entries['wheels/'+wheel.name]=wheel.read_bytes()
    entries['README.md']=(root/'docs/SDK020_DEPLOYMENT.md').read_bytes()
    manifest=dict(scope='Software qualification components, no physical acceptance or startup authorization',
                  sha256={name:hashlib.sha256(raw).hexdigest() for name,raw in entries.items()})
    entries['MANIFEST.json']=(json.dumps(manifest,indent=2)+'\n').encode()
    output=Path(output);output.parent.mkdir(parents=True,exist_ok=True)
    if output.exists():raise FileExistsError('Preserve existing checkpoint; choose a new output path')
    with zipfile.ZipFile(output,'w',compression=zipfile.ZIP_DEFLATED,compresslevel=9) as z:
        for name,raw in sorted(entries.items()):
            info=zipfile.ZipInfo(name,date_time=(2026,10,8,0,0,0));info.compress_type=zipfile.ZIP_DEFLATED
            z.writestr(info,raw)
    with zipfile.ZipFile(output) as z:
        assert set(z.namelist())==set(entries)
        for name,sha in manifest['sha256'].items():
            assert hashlib.sha256(z.read(name)).hexdigest()==sha
    return dict(file=str(output),files=len(entries),sha256=hashlib.sha256(output.read_bytes()).hexdigest(),
                source_bytes_verified=True,execution_authorized=False)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--wheel',required=True);parser.add_argument('--output',required=True)
    args=parser.parse_args();print(json.dumps(build(args.wheel,args.output),indent=2))
