#!/usr/bin/env python3
"""Run one bounded local runtime in a fresh transient user service."""
import argparse
import json
from pathlib import Path
import subprocess
import sys

SOURCE = Path(__file__).resolve().parents[1] / 'src'
sys.path.insert(0, str(SOURCE))
import teleop_v2.lifetime as lifetime
if not Path(lifetime.__file__).resolve().is_relative_to(SOURCE.resolve()):
    raise RuntimeError('owned_lifetime_import_outside_candidate')
service_command, private_root = lifetime.service_command, lifetime.private_root


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--receipt-dir',type=Path,required=True)
    parser.add_argument('--max-seconds',type=int,default=120)
    parser.add_argument('--network-preview',action='store_true')
    parser.add_argument('command',nargs=argparse.REMAINDER)
    args=parser.parse_args();out=args.receipt_dir.resolve();out.mkdir(parents=True,exist_ok=False)
    command=args.command[1:] if args.command[:1]==['--'] else args.command
    launched=service_command(command,out,max_runtime_s=args.max_seconds,network_preview=args.network_preview)
    result=subprocess.run(launched,check=False)
    identity=json.loads((out/'service-command.json').read_text())
    cleanup=json.loads((out/'manager-cleanup.json').read_text()) if (out/'manager-cleanup.json').exists() else None
    receipt={'invoker_exit_code':result.returncode,'scope_id':identity['scope_id'],
        'manager_cleanup':cleanup,'private_directory_absent':not private_root(identity['scope_id']).exists(),
        'boundary':'Actuator owner is the service MainPID; this invoker is separate. '
                   'Invoker death leaves the service bounded by declared RuntimeMaxSec.'}
    (out/'launch-result.json').write_text(json.dumps(receipt,indent=2)+'\n')
    return result.returncode or (0 if cleanup and cleanup['shared_cleanup_complete'] and receipt['private_directory_absent'] else 1)


if __name__=='__main__':raise SystemExit(main())
