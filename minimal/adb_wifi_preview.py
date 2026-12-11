"""Prepare a private, lower-bandwidth simulation profile for Wi-Fi ADB reverse."""
from hashlib import sha256
import json
from pathlib import Path
import sys


# Use one request per frame and the existing HTTP control/ACK path. Wi-Fi ADB
# multiplexes these connections over one link, where the frame push stream
# can compete with control receipts during immersive VR.
PUSH_OPTIONS = (
    'operator_pending_body_bytes',
    'operator_intent_wire_policy',
    'operator_ack_return_policy',
    'operator_ordinary_transport_policy',
    'operator_stream_startup_timeout_ms',
    'operator_frame_transport_policy',
    'operator_media_codec',
    'operator_avc_upload_policy',
)


def prepare(source, run_directory):
    config = json.loads(source.read_text())
    arm_path, digest = config['files'][0]
    arm_bytes = Path(arm_path).read_bytes()
    if sha256(arm_bytes).hexdigest() != digest:
        raise ValueError('simulation profile hash mismatch')
    arm = json.loads(arm_bytes)
    for name in PUSH_OPTIONS:
        arm.pop(name, None)
    arm['operator_preview_read_recovery'] = 'original_deadlines_v1'
    arm['owner_collision_sampling'] = 'inline_simulation_v1'
    arm['operator_media_quality'] = 'diagnostic_320_v1'
    arm['operator_frame_poll_policy'] = 'distinct_frame_long_poll40_idle_cycle16_v1'

    profile = run_directory / 'adb-wifi-profile.json'
    body = (json.dumps(arm, indent=2) + '\n').encode()
    with profile.open('xb') as stream:
        stream.write(body)
    config['files'][0] = [str(profile), sha256(body).hexdigest()]

    name, recorded_hash = config['model_manifest']
    if name != 'model-manifest.json':
        raise ValueError('expected the generated Linear 4310 model manifest')
    manifest = source.parent / name
    if sha256(manifest.read_bytes()).hexdigest() != recorded_hash:
        raise ValueError('generated Linear 4310 manifest hash mismatch')
    (run_directory / name).symlink_to(manifest)
    with (run_directory / 'adb-wifi-configuration.json').open('x') as stream:
        json.dump(config, stream, indent=2)
        stream.write('\n')


if __name__ == '__main__':
    if len(sys.argv) != 3:
        raise SystemExit('Usage: adb_wifi_preview.py MODEL_CONFIGURATION RUN_DIRECTORY')
    prepare(*(Path(argument).resolve(strict=True) for argument in sys.argv[1:]))
