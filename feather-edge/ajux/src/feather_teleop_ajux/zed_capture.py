"""Rectified ZED capture for observation only, with SDK source timestamps.

Importing this module opens no camera and imports no Feather SDK. The capture
thread is the only ZED owner. It retains one latest immutable frame, rather than
serializing NPZ/JPEG files between threads. Camera mounting is not inferred.
"""
from dataclasses import dataclass
import math
import threading
import time
from pathlib import Path


@dataclass(frozen=True)
class CameraSample:
    sequence: int
    image_ns: int
    readout_time_s: float
    clock_uncertainty_s: float
    received_s: float
    width: int
    height: int
    intrinsics: tuple
    bgra: bytes
    right_intrinsics: tuple = None
    stereo_baseline_m: float = None

    @property
    def raster_width(self):
        return self.width*(2 if self.right_intrinsics is not None else 1)

    def wire_metadata(self):
        fx, fy, cx, cy = self.intrinsics
        # Neutral optical frame for presentation only. No physical extrinsics
        # or wrist registration is claimed by this camera-only endpoint.
        invisible = dict(position=[0., 0., 0.], rotation_xyzw=[0., 0., 0., 1.],
                         center=[.5, .5], size=[0., 0.], visible=False)
        frame = dict(frame_id=self.sequence, capture_time_s=self.readout_time_s,
                    width=self.width, height=self.height, view='robot',
                    source_kind='physical_preview', camera_model='ZED 2i',
                    timestamp_semantics='sdk_image_start_readout',
                    clock_uncertainty_s=self.clock_uncertainty_s,
                    physical_extrinsics_qualified=False,
                    camera=dict(position=[0., 0., 0.], forward=[1., 0., 0.], up=[0., 0., 1.]),
                    left=dict(invisible), right=dict(invisible),
                    fovx_deg=math.degrees(math.atan(cx/fx)+math.atan((self.width-cx)/fx)),
                    fovy_deg=math.degrees(math.atan(cy/fy)+math.atan((self.height-cy)/fy)),
                    intrinsics=dict(fx=fx, fy=fy, cx=cx, cy=cy))
        if self.right_intrinsics is not None:
            frame.update(stereo_layout='side_by_side', stereo_baseline_m=self.stereo_baseline_m,
                         right_intrinsics=dict(zip(('fx', 'fy', 'cx', 'cy'), self.right_intrinsics)))
        return frame


def pack_stereo_pixels(left, right):
    """One synchronized raster, left then right, without resizing or cropping."""
    import numpy as np
    if (left.shape != right.shape or left.ndim != 3 or left.shape[2] != 4
            or left.dtype != np.uint8 or right.dtype != np.uint8):
        raise ValueError('Stereo eyes must be matching BGRA rasters')
    return np.concatenate((left, right), axis=1).tobytes()


def output_dimensions(eye_width):
    """Bounded full-coverage HD720 output profiles, never a crop request."""
    if type(eye_width) is not int or eye_width not in (960, 1280):
        raise ValueError('Camera eye width must be 960 or 1280')
    return eye_width, eye_width*9//16


def scaled_camera_information(camera, sl, eye_width):
    """Use the SDK's native scaled calibration, not guessed focal lengths."""
    width, height = output_dimensions(eye_width)
    native = camera.get_camera_information()
    if '2i' not in str(native.camera_model).lower():
        raise RuntimeError('Expected the explicitly configured ZED 2i')
    native_cfg = native.camera_configuration
    native_size = (native_cfg.resolution.width, native_cfg.resolution.height)
    if native_size != (1280, 720):
        raise RuntimeError('Unexpected native HD720 camera resolution')
    if eye_width == 1280:
        return native, None
    resolution = sl.Resolution(width, height)
    scaled = camera.get_camera_information(resolution)
    for side in ('left_cam', 'right_cam'):
        original = getattr(native_cfg.calibration_parameters, side)
        adjusted = getattr(scaled.camera_configuration.calibration_parameters, side)
        for key in ('fx', 'fy', 'cx', 'cy'):
            scale = width/1280 if key in ('fx', 'cx') else height/720
            # Permit subpixel rounding conventions while rejecting an unscaled
            # lens or crop. The actual SDK values are sent to the headset.
            if not math.isfinite(getattr(adjusted, key)) or abs(getattr(adjusted, key)-getattr(original, key)*scale) > 1.:
                raise RuntimeError('SDK output calibration does not preserve camera rays')
    return scaled, resolution


def map_sdk_timestamp(image_ns, sdk_now_ns, before_s, after_s, maximum_age_s=.5):
    """Map an SDK image timestamp to monotonic with a bracketed clock offset.

    The returned uncertainty is the clock query bracket only. It does not
    include shutter/exposure uncertainty, which must be reported separately.
    """
    if (isinstance(image_ns, bool) or isinstance(sdk_now_ns, bool)
            or not isinstance(image_ns, int) or not isinstance(sdk_now_ns, int)
            or image_ns <= 0 or sdk_now_ns < image_ns
            or not all(math.isfinite(v) for v in (before_s, after_s, maximum_age_s))
            or before_s < 0 or after_s < before_s or after_s-before_s > .02
            or maximum_age_s <= 0):
        raise ValueError('Invalid ZED source clock or query bracket')
    age = (sdk_now_ns-image_ns)/1e9
    if age > maximum_age_s:
        raise ValueError('ZED image source timestamp is stale')
    return (before_s+after_s)/2-age, (after_s-before_s)/2


class ZedCapture:
    def __init__(self, *, serial, settings_path, lock_path, fps=30, stereo=False, eye_width=1280):
        if not isinstance(serial, int) or serial <= 0 or fps not in (15, 30, 60):
            raise ValueError('An explicit camera serial and supported HD720 rate are required')
        self.serial, self.settings_path, self.lock_path = serial, Path(settings_path), Path(lock_path)
        self.fps = fps
        if not isinstance(stereo, bool):
            raise ValueError('Stereo mode must be explicitly boolean')
        self.stereo = stereo
        self.width, self.height = output_dimensions(eye_width)
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._latest = None
        self.error = None
        self.thread = None

    def start(self):
        if self.thread is not None:
            raise RuntimeError('Capture already started')
        self.thread = threading.Thread(target=self._run, name='zed-preview-capture', daemon=True)
        self.thread.start()

    def latest(self, after=0):
        with self._lock:
            sample = self._latest
        return sample if sample is not None and sample.sequence > after else None

    def close(self):
        self._stop.set()
        if self.thread is not None:
            self.thread.join(10)
            if self.thread.is_alive():
                raise RuntimeError('Camera worker did not finish closing')

    def _run(self):
        import fcntl
        import os
        camera = None
        try:
            self.lock_path.parent.mkdir(parents=True, exist_ok=True)
            with self.lock_path.open('a') as lockfile:
                fcntl.flock(lockfile, fcntl.LOCK_EX | fcntl.LOCK_NB)
                # A cooperating lock alone does not detect another SDK/USB owner.
                for proc in Path('/proc').iterdir():
                    if not proc.name.isdigit() or int(proc.name) == os.getpid():
                        continue
                    try:
                        for fd in (proc/'fd').iterdir():
                            target = os.readlink(fd)
                            if target in ('/dev/video0', '/dev/video1'):
                                raise RuntimeError('Camera video nodes already owned by PID '+proc.name)
                    except (FileNotFoundError, PermissionError):
                        continue
                import pyzed.sl as sl
                camera = sl.Camera()
                params = sl.InitParameters()
                params.camera_resolution = sl.RESOLUTION.HD720
                params.camera_fps = self.fps
                params.depth_mode = sl.DEPTH_MODE.NONE
                params.coordinate_units = sl.UNIT.METER
                params.optional_settings_path = str(self.settings_path.resolve())+'/'
                params.set_from_serial_number(self.serial)
                result = camera.open(params)
                if result != sl.ERROR_CODE.SUCCESS:
                    raise RuntimeError('ZED open: '+str(result))
                info, resolution = scaled_camera_information(camera, sl, self.width)
                cfg = info.camera_configuration
                intr = cfg.calibration_parameters.left_cam
                intrinsics = tuple(float(v) for v in (intr.fx, intr.fy, intr.cx, intr.cy))
                if not all(math.isfinite(v) for v in intrinsics) or min(intrinsics[:2]) <= 0:
                    raise RuntimeError('Invalid rectified ZED intrinsics')
                width, height = self.width, self.height
                right_intrinsics, baseline = None, None
                if self.stereo:
                    right = cfg.calibration_parameters.right_cam
                    right_intrinsics = tuple(float(v) for v in (right.fx, right.fy, right.cx, right.cy))
                    baseline = float(cfg.calibration_parameters.get_camera_baseline())
                    if (not all(math.isfinite(v) for v in right_intrinsics) or min(right_intrinsics[:2]) <= 0
                            or not math.isfinite(baseline) or not .02 <= baseline <= .3):
                        raise RuntimeError('Invalid rectified stereo calibration in metres')
                mat, right_mat, runtime = sl.Mat(), sl.Mat(), sl.RuntimeParameters()
                runtime.enable_depth = False
                def retrieve(destination, view):
                    return (camera.retrieve_image(destination, view, sl.MEM.CPU, resolution) if resolution is not None
                            else camera.retrieve_image(destination, view, sl.MEM.CPU))
                sequence, previous_ns = 0, 0
                while not self._stop.is_set():
                    if camera.grab(runtime) != sl.ERROR_CODE.SUCCESS:
                        raise RuntimeError('ZED grab failed')
                    image_ns = int(camera.get_timestamp(sl.TIME_REFERENCE.IMAGE).get_nanoseconds())
                    if image_ns <= previous_ns:
                        raise RuntimeError('ZED image timestamp repeated or regressed')
                    before = time.monotonic()
                    sdk_now = int(sl.get_current_timestamp().get_nanoseconds())
                    after = time.monotonic()
                    captured, uncertainty = map_sdk_timestamp(image_ns, sdk_now, before, after)
                    if retrieve(mat, sl.VIEW.LEFT) != sl.ERROR_CODE.SUCCESS:
                        raise RuntimeError('ZED rectified image retrieval failed')
                    pixels = mat.get_data()
                    if pixels.shape != (height, width, 4):
                        raise RuntimeError('Unexpected ZED BGRA raster')
                    if self.stereo:
                        # Both retrieved views belong to this one successful grab.
                        # No second grab or independent eye queue is permitted.
                        if retrieve(right_mat, sl.VIEW.RIGHT) != sl.ERROR_CODE.SUCCESS:
                            raise RuntimeError('ZED rectified right image retrieval failed')
                        pixels_bgra = pack_stereo_pixels(pixels, right_mat.get_data())
                    else:
                        pixels_bgra = pixels.tobytes()
                    sequence += 1
                    if sequence > 0xffffffff:
                        raise RuntimeError('Frame identity exhausted, create a new preview session')
                    sample = CameraSample(sequence, image_ns, captured, uncertainty,
                                          time.monotonic(), width, height, intrinsics, pixels_bgra,
                                          right_intrinsics, baseline)
                    with self._lock:
                        self._latest = sample
                    previous_ns = image_ns
        except Exception as exc:
            self.error = type(exc).__name__+': '+str(exc)
        finally:
            if camera is not None:
                camera.close()
