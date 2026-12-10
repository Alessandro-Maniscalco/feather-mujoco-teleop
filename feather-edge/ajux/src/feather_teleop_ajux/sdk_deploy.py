"""Read-only target/artifact preflight. Never import feathersdk or open devices."""
from __future__ import annotations
import argparse
import email
import hashlib
import importlib.metadata
import json
import platform
import re
import sys
import zipfile
from pathlib import Path


def inspect_wheel(path, expected_sha256):
    path = Path(path)
    if not re.fullmatch('[0-9a-f]{64}', expected_sha256 or ''):
        raise ValueError('Supply the SHA256 received with the exact SDK artifact')
    actual = hashlib.sha256(path.read_bytes()).hexdigest()
    if actual != expected_sha256:
        raise ValueError('SDK wheel fingerprint mismatch')
    with zipfile.ZipFile(path) as wheel:
        metadata = [n for n in wheel.namelist() if n.endswith('.dist-info/METADATA')]
        if len(metadata) != 1:
            raise ValueError('Ambiguous wheel metadata')
        msg = email.message_from_bytes(wheel.read(metadata[0]))
        if re.sub('[-_.]+','-',msg.get('Name','')).lower() != 'feathersdk' or msg.get('Version') != '0.2.0':
            raise ValueError('Artifact is not Feather SDK 0.2.0')
        wheel_meta = metadata[0].rsplit('/', 1)[0] + '/WHEEL'
        tags = email.message_from_bytes(wheel.read(wheel_meta)).get_all('Tag', [])
        if not tags:
            raise ValueError('Missing wheel compatibility tags')
        return dict(name=msg['Name'], version=msg['Version'], sha256=actual, tags=tags,
                    requires_python=msg.get('Requires-Python'), requires_dist=msg.get_all('Requires-Dist', []),
                    scope='Static ZIP metadata, no SDK execution or compatibility certification')


def inspect_target():
    def read(path):
        try:return Path(path).read_text().strip().replace('\x00','')
        except (FileNotFoundError,PermissionError):return None
    try:sdk = importlib.metadata.version('feathersdk')
    except importlib.metadata.PackageNotFoundError:sdk = None
    system, machine = platform.system(), platform.machine()
    model = read('/proc/device-tree/model')
    l4t = read('/etc/nv_tegra_release')
    python = platform.python_version()
    target_ok = system == 'Linux' and machine in ('aarch64','arm64') and model is not None and 'Orin' in model
    jetson_ok = system == 'Linux' and machine in ('aarch64','arm64') and model is not None and 'Jetson' in model and l4t is not None
    return dict(os=system, architecture=machine, python=python, model=model, l4t_release=l4t,
                installed_sdk=sdk, orin_target_detected=target_ok,
                jetson_target_detected=jetson_ok,
                sdk_version_matches=sdk == '0.2.0', execution_authorized=False,
                notes=['Metadata only; no SDK, CUDA, camera or motor module imported.',
                       'L4T identifies the installed platform; match camera/native packages to the approved JetPack release.',
                       'Native wheel/dependency availability, SDK behavior and physical acceptance need target tests.'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sdk-wheel')
    parser.add_argument('--sha256')
    parser.add_argument('--require-orin', action='store_true')
    parser.add_argument('--require-jetson', action='store_true')
    parser.add_argument('--require-sdk020', action='store_true')
    args = parser.parse_args()
    result = dict(target=inspect_target(), artifact=None, errors=[])
    if bool(args.sdk_wheel) != bool(args.sha256):
        result['errors'].append('Provide both --sdk-wheel and --sha256')
    elif args.sdk_wheel:
        try:result['artifact'] = inspect_wheel(args.sdk_wheel, args.sha256)
        except (ValueError,OSError,zipfile.BadZipFile,KeyError) as exc:
            result['errors'].append(str(exc))
    if args.require_orin and not result['target']['orin_target_detected']:
        result['errors'].append('This is not a detected Linux ARM64 Orin target')
    if args.require_jetson and not result['target']['jetson_target_detected']:
        result['errors'].append('This is not a detected Linux ARM64 Jetson/L4T target')
    if args.require_sdk020 and not result['target']['sdk_version_matches']:
        result['errors'].append('This interpreter does not contain Feather SDK 0.2.0')
    print(json.dumps(result, indent=2))
    return 1 if result['errors'] else 0


if __name__ == '__main__':
    sys.exit(main())
