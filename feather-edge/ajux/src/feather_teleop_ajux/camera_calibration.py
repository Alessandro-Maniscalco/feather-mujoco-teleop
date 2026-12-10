"""Offline rectified camera geometry. No SDK, networking or device access."""
from dataclasses import dataclass
import math
from numbers import Real

import numpy as np


def finite_number(value, name):
    if isinstance(value, bool) or not isinstance(value, Real) or not math.isfinite(value):
        raise ValueError(name+' must be a finite number')
    return float(value)


@dataclass(frozen=True)
class PinholeLens:
    """Top-left continuous image-edge pixels; optical x-right/y-down/z-forward."""
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float

    def __post_init__(self):
        if any(isinstance(v, bool) or not isinstance(v, int) or not 0 < v <= 8192
               for v in (self.width, self.height)):
            raise ValueError('Image dimensions must be integer pixels in 1..8192')
        for name in ('fx', 'fy', 'cx', 'cy'):
            finite_number(getattr(self, name), name)
        if self.fx <= 0 or self.fy <= 0:
            raise ValueError('Focal lengths must be positive pixels')

    def ray(self, x, y):
        ray = np.array([(finite_number(x, 'x')-self.cx)/self.fx,
                        (finite_number(y, 'y')-self.cy)/self.fy, 1.])
        return ray/np.linalg.norm(ray)

    def project(self, point):
        point = np.asarray(point, float)
        if point.shape != (3,) or not np.isfinite(point).all() or point[2] <= 0:
            raise ValueError('Optical point must be finite and in front of camera')
        return np.array([self.fx*point[0]/point[2]+self.cx,
                         self.fy*point[1]/point[2]+self.cy])

    def coverage_degrees(self):
        # Angles are signed: a valid cropped view may exclude the optical axis.
        return dict(left=math.degrees(math.atan(self.cx/self.fx)),
                    right=math.degrees(math.atan((self.width-self.cx)/self.fx)),
                    up=math.degrees(math.atan(self.cy/self.fy)),
                    down=math.degrees(math.atan((self.height-self.cy)/self.fy)))

    def crop_resize(self, x, y, width, height, out_width, out_height):
        """Continuous image-edge convention, not an implicit half-pixel shift."""
        if any(isinstance(v, bool) or not isinstance(v, int) for v in (x,y,width,height)):
            raise ValueError('Crop must use integer pixel boundaries')
        if x < 0 or y < 0 or width <= 0 or height <= 0 or x+width > self.width or y+height > self.height:
            raise ValueError('Crop lies outside source image')
        # Construct the output first to validate integer dimensions.
        PinholeLens(out_width, out_height, 1., 1., 0., 0.)
        sx, sy = out_width/width, out_height/height
        return PinholeLens(out_width, out_height, self.fx*sx, self.fy*sy,
                           (self.cx-x)*sx, (self.cy-y)*sy)


def optical_to_parent(value):
    """T_parent_optical: p_parent = R_parent_optical p_optical + t, metres."""
    matrix = np.asarray(value, float)
    if matrix.shape != (4,4) or not np.isfinite(matrix).all():
        raise ValueError('Extrinsics must be a finite 4x4 transform')
    rotation = matrix[:3,:3]
    if not np.allclose(matrix[3], [0,0,0,1], atol=1e-9, rtol=0):
        raise ValueError('Invalid homogeneous transform row')
    if not np.allclose(rotation.T@rotation, np.eye(3), atol=1e-6, rtol=0) or not math.isclose(np.linalg.det(rotation), 1., abs_tol=1e-6):
        raise ValueError('Extrinsics require a proper right-handed rotation')
    if np.linalg.norm(matrix[:3,3]) > 5:
        raise ValueError('Camera mount translation exceeds 5 metres; check units')
    return matrix.copy()


def validate_profile(profile):
    """Validate declared data structure, never certify physical calibration."""
    if profile.get('schema') != 'rectified-camera-profile-v1':
        raise ValueError('Unknown camera profile schema')
    source = profile.get('source')
    if source not in ('simulation_reference', 'device_export'):
        raise ValueError('Source must explicitly distinguish reference from device export')
    if profile.get('units') != 'metres_pixels' or profile.get('optical_axes') != 'right_down_forward':
        raise ValueError('Expected metres/pixels and right-down-forward optical axes')
    if profile.get('projection') != 'rectified_pinhole':
        raise ValueError('Raw/distorted images cannot use rectified pinhole rays')
    if profile.get('pixel_coordinates') != 'continuous_image_edges':
        raise ValueError('Declare/convert pixel coordinates to continuous image edges')
    if profile.get('eye') not in ('mono','left','right'):
        raise ValueError('Declare the image eye explicitly')
    camera = profile.get('camera', {})
    if not isinstance(camera.get('model'), str) or not camera['model'].strip():
        raise ValueError('Camera model/unknown reference label is required')
    if source == 'device_export' and (not isinstance(camera.get('serial'), str) or not camera['serial'].strip()):
        raise ValueError('Device export requires its camera serial')
    intrinsics = profile['intrinsics']
    lens = PinholeLens(**{k:intrinsics[k] for k in ('width','height','fx','fy','cx','cy')})
    extrinsics = profile['extrinsics']
    if extrinsics.get('parent_frame') != 'head_link_1':
        raise ValueError('This robot mount must name head_link_1 as parent')
    optical_to_parent(extrinsics['T_parent_optical'])
    if extrinsics.get('provenance') not in ('cad_reference', 'measured'):
        raise ValueError('Declare CAD reference versus measured mount provenance')
    timestamp = profile['timestamp_contract']
    if timestamp.get('domain') != 'robot_monotonic_seconds' or timestamp.get('meaning') not in ('scene_snapshot','sdk_image','exposure_midpoint'):
        raise ValueError('Capture timestamps require explicit robot clock domain/meaning')
    if source == 'device_export':
        if timestamp['meaning'] == 'scene_snapshot':
            raise ValueError('Device imagery requires an image timestamp, not scene-snapshot timing')
        if finite_number(timestamp.get('mapping_uncertainty_s'), 'clock mapping uncertainty') < 0:
            raise ValueError('Clock mapping uncertainty cannot be negative')
    baseline = profile.get('stereo_baseline_m')
    if baseline is not None and not 0 < finite_number(baseline, 'baseline') < 1:
        raise ValueError('Stereo baseline must be in metres between 0 and 1')
    angles = lens.coverage_degrees()
    return dict(structurally_valid=True, declared_source=source, declared_eye=profile['eye'],
                physical_calibration_verified=False, legacy_symmetric_rays_compatible=math.isclose(lens.cx,lens.width/2,abs_tol=1e-6) and math.isclose(lens.cy,lens.height/2,abs_tol=1e-6)
                    and 10 < angles['left']+angles['right'] < 170 and 10 < angles['up']+angles['down'] < 150,
                coverage_degrees=angles, fovx_deg=angles['left']+angles['right'],
                fovy_deg=angles['up']+angles['down'],
                note='Offline geometry only. Device identity, mount, clock synchronization and headset integration require independent validation.')
