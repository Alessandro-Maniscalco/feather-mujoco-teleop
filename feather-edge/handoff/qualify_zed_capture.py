"""Bounded actual-camera capture test, with no robot SDK or actuation access."""
import argparse
import hashlib
import json
from pathlib import Path
import time
import numpy as np
from feather_teleop_ajux.zed_capture import ZedCapture


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--serial-file', type=Path, required=True)
    p.add_argument('--settings', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--seconds', type=float, default=10)
    p.add_argument('--stereo', action='store_true', help='Retrieve a native synchronized LEFT/RIGHT pair')
    args = p.parse_args()
    if not 1 <= args.seconds <= 30:
        p.error('Use a bounded 1-30 second qualification')
    serial = json.loads(args.serial_file.read_text())['serial']
    capture = ZedCapture(serial=serial, settings_path=args.settings,
                         lock_path=args.output.parent/'zed-camera.lock', stereo=args.stereo)
    rows, last = [], 0
    capture.start()
    deadline = time.monotonic()+args.seconds+10
    first = None
    try:
        while time.monotonic() < deadline:
            if capture.error:
                raise RuntimeError(capture.error)
            sample = capture.latest(last)
            if sample is None:
                time.sleep(.002)
                continue
            last = sample.sequence
            if first is None:
                first = time.monotonic()
            rows.append(dict(sequence=last, source_image_ns=sample.image_ns,
                             readout_time_s=sample.readout_time_s, received_s=sample.received_s,
                             image_to_receipt_ms=1000*(sample.received_s-sample.readout_time_s),
                             clock_bracket_ms=sample.clock_uncertainty_s*1000))
            if time.monotonic()-first >= args.seconds:
                import cv2
                pixels = np.frombuffer(sample.bgra, np.uint8).reshape(sample.height, sample.raster_width, 4)
                cv2.imwrite(str(args.output.with_suffix('.jpg')), pixels)
                if args.stereo:
                    cv2.imwrite(str(args.output.with_name(args.output.stem+'-left').with_suffix('.jpg')), pixels[:, :sample.width])
                    cv2.imwrite(str(args.output.with_name(args.output.stem+'-right').with_suffix('.jpg')), pixels[:, sample.width:])
                break
        else:
            raise RuntimeError('Timed out waiting for enough actual camera frames')
    finally:
        capture.close()
    ages = [r['image_to_receipt_ms'] for r in rows]
    gaps = np.diff([r['readout_time_s'] for r in rows])*1000
    report = dict(scope='Actual rectified '+('synchronized LEFT/RIGHT' if args.stereo else 'LEFT')+' USB ZED 2i, no Feather SDK import or motor commands',
                  timestamp_semantics='SDK IMAGE start of sensor readout, not centre exposure',
                  source_sha256=hashlib.sha256(Path(__import__('feather_teleop_ajux.zed_capture', fromlist=['']).__file__).read_bytes()).hexdigest(),
                  samples=len(rows), raster=[sample.raster_width, sample.height], eye_raster=[sample.width, sample.height],
                  intrinsics=dict(zip(('fx', 'fy', 'cx', 'cy'), sample.intrinsics)),
                  right_intrinsics=dict(zip(('fx', 'fy', 'cx', 'cy'), sample.right_intrinsics)) if sample.right_intrinsics else None,
                  stereo_baseline_m=sample.stereo_baseline_m,
                  image_to_receipt_ms=dict(zip(('p50','p95','p99'),np.percentile(ages,[50,95,99]).tolist())),
                  source_frame_gap_ms=dict(zip(('p50','p95','p99'),np.percentile(gaps,[50,95,99]).tolist())),
                  maximum_clock_bracket_ms=max(r['clock_bracket_ms'] for r in rows),
                  motion_commands=False, rows=rows)
    args.output.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k!='rows'},indent=2))


if __name__ == '__main__':
    main()
