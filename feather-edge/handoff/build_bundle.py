"""Package only approved offline files, never runtime logs, SDKs or credentials."""
import hashlib,json,zipfile
from pathlib import Path
root=Path(__file__).resolve().parents[1]
files={
 'handoff/README.md':'handoff/README.md',
 'handoff/dry_run.py':'handoff/dry_run.py',
 'handoff/camera_dry_run.py':'handoff/camera_dry_run.py',
 'handoff/probe_site.py':'handoff/probe_site.py',
 'handoff/profile-template.json':'handoff/profile-template.json',
 'ajux/src/feather_teleop_ajux/__init__.py':'src/feather_teleop_ajux/__init__.py',
 'ajux/src/feather_teleop_ajux/site_contract.py':'src/feather_teleop_ajux/site_contract.py',
 'ajux/src/feather_teleop_ajux/camera_contract.py':'src/feather_teleop_ajux/camera_contract.py',
 'docs/HARDWARE_ONSITE_GAMEPLAN.md':'docs/HARDWARE_ONSITE_GAMEPLAN.md',
 'docs/HARDWARE_OVERNIGHT_PLAN.md':'docs/HARDWARE_OVERNIGHT_PLAN.md',
 'docs/HARDWARE_GRAVITY_REPORT.md':'docs/HARDWARE_GRAVITY_REPORT.md',
 'docs/evidence/hardware27/gravity-motion.json':'docs/evidence/hardware27/gravity-motion.json',
 'docs/evidence/hardware27/gravity-motion.png':'docs/evidence/hardware27/gravity-motion.png',
 'docs/HARDWARE_TRAJECTORY_REPORT.md':'docs/HARDWARE_TRAJECTORY_REPORT.md',
 'docs/evidence/hardware28/trajectory-ownership.json':'docs/evidence/hardware28/trajectory-ownership.json',
 'docs/evidence/hardware28/trajectory-ownership.png':'docs/evidence/hardware28/trajectory-ownership.png',
 'docs/evidence/hardware28/site-mode-contract.json':'docs/evidence/hardware28/site-mode-contract.json',
 'docs/evidence/hardware28/sdk-017-static-audit.json':'docs/evidence/hardware28/sdk-017-static-audit.json',
 'docs/evidence/hardware28/gravity-mode-smoke.json':'docs/evidence/hardware28/gravity-mode-smoke.json',
 'docs/HARDWARE_CAMERA_REPORT.md':'docs/HARDWARE_CAMERA_REPORT.md',
 'docs/evidence/hardware29/camera-receipts.json':'docs/evidence/hardware29/camera-receipts.json',
 'docs/evidence/hardware29/camera-receipts.png':'docs/evidence/hardware29/camera-receipts.png',
 'docs/evidence/hardware29/tests.json':'docs/evidence/hardware29/tests.json',
 'docs/evidence/hardware29/sources.json':'docs/evidence/hardware29/sources.json',
 'docs/HARDWARE_FEEDBACK_REPORT.md':'docs/HARDWARE_FEEDBACK_REPORT.md',
 'docs/evidence/hardware30/gravity-coherence.json':'docs/evidence/hardware30/gravity-coherence.json',
 'docs/evidence/hardware30/gravity-coherence.png':'docs/evidence/hardware30/gravity-coherence.png',
 'docs/evidence/hardware30/snapshot-interleavings.json':'docs/evidence/hardware30/snapshot-interleavings.json',
 'docs/evidence/hardware30/legacy-static-audit.json':'docs/evidence/hardware30/legacy-static-audit.json',
 'docs/evidence/hardware30/sources.json':'docs/evidence/hardware30/sources.json',
 'docs/evidence/hardware30/tests.json':'docs/evidence/hardware30/tests.json',
 'docs/HARDWARE_SITE_CHECKLIST.md':'docs/HARDWARE_SITE_CHECKLIST.md',
 'docs/evidence/hardware31/lifecycle-static.json':'docs/evidence/hardware31/lifecycle-static.json',
 'docs/evidence/hardware31/sources.json':'docs/evidence/hardware31/sources.json',
 'docs/evidence/hardware31/tests.json':'docs/evidence/hardware31/tests.json',
 'docs/evidence/hardware31/template-unknown-fields.json':'docs/evidence/hardware31/template-unknown-fields.json',
 'docs/evidence/hardware33/final-audit.json':'docs/evidence/hardware33/final-audit.json',
 'docs/MORNING_HARDWARE_REPORT.md':'docs/MORNING_HARDWARE_REPORT.md',
 'docs/HARDWARE_STATE_UNCERTAINTY_REPORT.md':'docs/HARDWARE_STATE_UNCERTAINTY_REPORT.md',
 'docs/evidence/hardware32/state-uncertainty.json':'docs/evidence/hardware32/state-uncertainty.json',
 'docs/evidence/hardware32/state-uncertainty.png':'docs/evidence/hardware32/state-uncertainty.png',
}
entries={target:(root/source).read_bytes() for source,target in files.items()}
manifest=dict(scope='Offline read-only SDK/camera probe and fake contracts; no hardware execution',
              sha256={name:hashlib.sha256(data).hexdigest() for name,data in entries.items()})
entries['MANIFEST.json']=(json.dumps(manifest,indent=2)+'\n').encode()
out=root/'runtime/hardware27/feather-onsite-handoff.zip';out.parent.mkdir(parents=True,exist_ok=True)
with zipfile.ZipFile(out,'w',compression=zipfile.ZIP_DEFLATED) as bundle:
 for name,data in entries.items():bundle.writestr(name,data)
with zipfile.ZipFile(out) as bundle:
 assert set(bundle.namelist())==set(entries)
 for name,digest in manifest['sha256'].items():assert hashlib.sha256(bundle.read(name)).hexdigest()==digest
print(json.dumps(dict(file=str(out),sha256=hashlib.sha256(out.read_bytes()).hexdigest(),files=len(entries))))
