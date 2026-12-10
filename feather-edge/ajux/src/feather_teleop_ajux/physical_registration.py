"""Source-timed camera/wrist FK registration, with no SDK or hardware I/O.

The mount, encoder uncertainty, timing envelope and velocity limits must come
from an approved owner. A computed record never authorizes robot execution.
Camera readout time is not silently relabelled as exposure midpoint.
"""
from dataclasses import dataclass
from collections import deque, OrderedDict
import copy
import hashlib
import json
import math
from types import MappingProxyType
from .camera_contract import TimeInterval, finite, identity


def fingerprint(value):
    if not isinstance(value, str) or len(value) != 64 or any(c not in '0123456789abcdef' for c in value):
        raise ValueError('An explicit SHA256 fingerprint is required')
    return value


def pose(position, rotation):
    p, q = tuple(map(finite, position)), tuple(map(finite, rotation))
    if len(p) != 3 or len(q) != 4 or abs(sum(v*v for v in q)-1) > 1e-6:
        raise ValueError('Base-frame metres and unit XYZW pose required')
    return p, q


@dataclass(frozen=True)
class MountBinding:
    model_sha256: str
    parent_link: str
    optical_frame: str
    position_m: tuple
    rotation_xyzw: tuple
    position_uncertainty_m: float
    rotation_uncertainty_rad: float
    qualification_id: str
    qualified: bool

    def __post_init__(self):
        fingerprint(self.model_sha256);identity(self.parent_link);identity(self.qualification_id)
        if self.optical_frame not in ('rectified_left_optical', 'rectified_stereo_midpoint'):
            raise ValueError('Identify the qualified rectified optical reference explicitly')
        p, q = pose(self.position_m, self.rotation_xyzw)
        object.__setattr__(self, 'position_m', p);object.__setattr__(self, 'rotation_xyzw', q)
        if type(self.qualified) is not bool or self.qualified is not True:
            raise ValueError('Unknown or unqualified camera mount cannot register physical wrists')
        if min(finite(self.position_uncertainty_m), finite(self.rotation_uncertainty_rad)) < 0:
            raise ValueError('Mount uncertainty must be explicit and nonnegative')

    @property
    def sha256(self):
        values = dict(model_sha256=self.model_sha256, parent_link=self.parent_link,
                      optical_frame=self.optical_frame, position_m=self.position_m,
                      rotation_xyzw=self.rotation_xyzw, position_uncertainty_m=self.position_uncertainty_m,
                      rotation_uncertainty_rad=self.rotation_uncertainty_rad, qualification_id=self.qualification_id)
        return hashlib.sha256(json.dumps(values, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()).hexdigest()


@dataclass(frozen=True)
class JointSnapshot:
    runtime_epoch: str
    model_sha256: str
    sequence: int
    observed: TimeInterval
    positions: dict
    position_uncertainty: dict
    source: str

    def __post_init__(self):
        identity(self.runtime_epoch);fingerprint(self.model_sha256)
        if type(self.sequence) is not int or self.sequence < 0 or not isinstance(self.observed, TimeInterval):
            raise ValueError('Source sequence and source-time interval are required')
        if self.observed.lower <= 0 or self.source != 'measured_joint_feedback':
            raise ValueError('Publication times or desired joints are not measurements')
        if not self.positions or set(self.positions) != set(self.position_uncertainty):
            raise ValueError('Every measured joint needs explicit encoder uncertainty')
        p = {identity(k): finite(v) for k, v in self.positions.items()}
        u = {k: finite(v) for k, v in self.position_uncertainty.items()}
        if min(u.values()) < 0:
            raise ValueError('Invalid encoder uncertainty')
        object.__setattr__(self, 'positions', MappingProxyType(p))
        object.__setattr__(self, 'position_uncertainty', MappingProxyType(u))


class FullModelFK:
    """Independent Pinocchio data, reusing the approved complete arm model.

    No mutation of the existing IK data/model or any actuator occurs. Geometry
    bounds use ancestor lever lengths, giving global triangle-inequality bounds
    rather than calling a point Jacobian a swept uncertainty guarantee.
    """
    def __init__(self, kinematics, mount, tool_uncertainty):
        import pinocchio as pin
        if kinematics.profile.model_sha256 != mount.model_sha256:
            raise ValueError('Camera mount and FK model fingerprints disagree')
        if set(tool_uncertainty) != {'left', 'right'}:
            raise ValueError('Both real TCP calibration uncertainties are required')
        self.pin, self.kinematics, self.mount = pin, kinematics, mount
        self.model, self.data = kinematics.model, kinematics.model.createData()
        fid = self.model.getFrameId(mount.parent_link)
        if fid >= self.model.nframes:
            raise ValueError('Camera mount parent is absent from the actual model')
        self.frame_ids = dict(camera=fid, **kinematics.frames)
        self.calibration_uncertainty = dict(camera=(mount.position_uncertainty_m, mount.rotation_uncertainty_rad))
        for side, values in tool_uncertainty.items():
            if len(values) != 2 or min(map(finite, values)) < 0:
                raise ValueError('Invalid TCP calibration uncertainty')
            self.calibration_uncertainty[side] = tuple(map(finite, values))
        self.joint_names = frozenset(kinematics.joints)
        self.continuous_joints = frozenset(name for name,joint in kinematics.joints.items()
            if joint.nq == 2 and joint.nv == 1 and joint.shortname().startswith('JointModelRUB'))
        self.coefficients = {key: self._coefficients(fid, key == 'camera') for key, fid in self.frame_ids.items()}

    def _coefficients(self, fid, camera):
        frame = self.model.frames[fid]
        lever = float(self.pin.SE3(frame.placement).translation.dot(self.pin.SE3(frame.placement).translation))**.5
        if camera: lever += math.sqrt(sum(v*v for v in self.mount.position_m))
        coefficients = dict.fromkeys(self.joint_names, (0., 0.))
        joint_id = frame.parentJoint
        while joint_id:
            name = self.model.names[joint_id]
            kind = self.model.joints[joint_id].shortname()
            if kind.startswith('JointModelP'):
                coefficients[name] = (1., 0.)
                joint = self.model.joints[joint_id]
                limit = max(abs(float(self.model.lowerPositionLimit[joint.idx_q])),
                            abs(float(self.model.upperPositionLimit[joint.idx_q])))
                if not math.isfinite(limit):
                    raise ValueError('Unknown prismatic travel cannot bound camera/wrist uncertainty')
                lever += limit
            elif kind.startswith('JointModelR'):
                coefficients[name] = (lever, 1.)
            else:
                raise ValueError('Unsupported uncertainty geometry for joint '+name)
            translation = self.model.jointPlacements[joint_id].translation
            lever += float(translation.dot(translation))**.5
            joint_id = self.model.parents[joint_id]
        return coefficients

    def evaluate(self, positions, joint_radii):
        from .arm_kinematics import transform
        if set(joint_radii) != self.joint_names:
            raise ValueError('Complete model-joint uncertainty radii required')
        joint_radii = {name: finite(value) for name,value in joint_radii.items()}
        if min(joint_radii.values()) < 0:
            raise ValueError('Negative model uncertainty radius')
        q = self.kinematics.configuration(dict(positions))
        self.pin.forwardKinematics(self.model, self.data, q)
        self.pin.updateFramePlacements(self.model, self.data)
        result = {}
        for key, fid in self.frame_ids.items():
            value = self.data.oMf[fid].copy()
            if key == 'camera':
                value = value * transform(dict(position_m=self.mount.position_m, quaternion_xyzw=self.mount.rotation_xyzw))
            pu, ru = self.calibration_uncertainty[key]
            for name, (p_scale, r_scale) in self.coefficients[key].items():
                pu += p_scale * joint_radii[name];ru += r_scale * joint_radii[name]
            result[key] = dict(position_m=value.translation.tolist(),
                               quaternion_xyzw=self.pin.Quaternion(value.rotation).coeffs().tolist(),
                               position_uncertainty_m=pu, rotation_uncertainty_rad=ru)
        return result


class RegistrationProducer:
    """One runtime/model/mount epoch, bounded measured history and ID cache.

    fk must evaluate complete measured-model positions plus uncertainty radii.
    capture_pose_interval must include clock, exposure/readout and rolling-row
    timing uncertainty, supplied explicitly by a qualified timing path.
    """
    def __init__(self, *, runtime_epoch, registration_epoch, mount, fk, joint_velocity_limits,
                 maximum_position_uncertainty_m, maximum_rotation_uncertainty_rad,
                 history_capacity=128, registration_capacity=32):
        identity(runtime_epoch);identity(registration_epoch)
        if not isinstance(mount, MountBinding) or not callable(getattr(fk, 'evaluate', None)):
            raise ValueError('Actual mount and full-model FK provider are required')
        if (type(history_capacity) is not int or not 2 <= history_capacity <= 256 or
                type(registration_capacity) is not int or not 2 <= registration_capacity <= 64):
            raise ValueError('Registration/history capacity must be bounded')
        limits = {k: finite(v) for k, v in joint_velocity_limits.items()}
        if set(limits) != set(fk.joint_names) or not limits or min(limits.values()) < 0:
            raise ValueError('Actual velocity bounds for every model joint are required')
        if not 0 < finite(maximum_position_uncertainty_m) <= .020 or not 0 < finite(maximum_rotation_uncertainty_rad) <= math.radians(5):
            raise ValueError('Explicit pose uncertainty budgets exceed existing finite travel bounds')
        self.runtime_epoch, self.mount, self.fk = runtime_epoch, mount, fk
        self.registration_epoch = registration_epoch
        self.velocity_limits = MappingProxyType(limits)
        self.maximum_position_uncertainty_m = maximum_position_uncertainty_m
        self.maximum_rotation_uncertainty_rad = maximum_rotation_uncertainty_rad
        self.history = deque(maxlen=history_capacity)
        self.records = OrderedDict();self.capacity = registration_capacity
        self.references = {}
        self.last_frame_id = 0;self.last_capture_s = 0.

    @property
    def binding(self):
        return dict(version=1, runtime_epoch=self.runtime_epoch, registration_epoch=self.registration_epoch,
                    model_sha256=self.mount.model_sha256, mount_sha256=self.mount.sha256)

    def append(self, snapshot):
        if not isinstance(snapshot, JointSnapshot) or (snapshot.runtime_epoch, snapshot.model_sha256) != (self.runtime_epoch, self.mount.model_sha256):
            raise ValueError('Retired runtime/model cannot replace measured history')
        if set(snapshot.positions) != set(self.velocity_limits):
            raise ValueError('Full measured torso/head/base/arm joint state required')
        if self.history:
            old = self.history[-1]
            if snapshot.sequence <= old.sequence or snapshot.observed.lower <= old.observed.lower or snapshot.observed.upper <= old.observed.upper:
                raise ValueError('New sequence cannot rejuvenate repeated/regressed observations')
        self.history.append(snapshot)

    def register(self, frame, capture_pose_interval, *, now):
        now = finite(now)
        if not isinstance(capture_pose_interval, TimeInterval):
            raise ValueError('Unknown exposure/readout pose timing cannot be registered')
        frame_id, captured = frame.get('frame_id'), finite(frame.get('capture_time_s'))
        if type(frame_id) is not int or not 0 < frame_id < 2**32:
            raise ValueError('Explicit decoded frame identity required')
        if (not capture_pose_interval.lower <= captured <= capture_pose_interval.upper or
                capture_pose_interval.upper > now or now-capture_pose_interval.lower > .5):
            raise ValueError('Capture timing is stale, future or omits the source readout reference')
        expected_optical = 'rectified_stereo_midpoint' if frame.get('stereo_layout') == 'side_by_side' else 'rectified_left_optical'
        if frame.get('stereo_layout') not in (None,'mono','side_by_side'):
            raise ValueError('Unknown pixel layout cannot choose an optical reference')
        if self.mount.optical_frame != expected_optical:
            raise ValueError('Mono/stereo optical reference cannot be silently shifted')
        try:
            descriptor = hashlib.sha256(json.dumps(frame,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()
        except (TypeError,ValueError) as exc:
            raise ValueError('Finite serializable pixel metadata required') from exc
        reference = (descriptor,capture_pose_interval.lower,capture_pose_interval.upper)
        if frame_id in self.records:
            previous = self.records[frame_id]
            if previous['frame']['capture_time_s'] != captured or self.references[frame_id] != reference:
                raise ValueError('Repeated ID cannot change source pixels, calibration or timing')
            return copy.deepcopy(previous)
        if frame_id <= self.last_frame_id or captured <= self.last_capture_s:
            raise ValueError('Retired/reordered pixels need a new camera registration epoch')
        before = next((v for v in reversed(self.history) if v.observed.upper <= capture_pose_interval.lower), None)
        after = next((v for v in self.history if v.observed.lower >= capture_pose_interval.upper), None)
        if before is None or after is None or before is after:
            raise ValueError('No complete measured model bracket for this image')
        if after.observed.upper > now or after.observed.upper-before.observed.lower > .05:
            raise ValueError('Measured model bracket is future or exceeds 50 ms')
        positions, radii = {}, {}
        for name, velocity in self.velocity_limits.items():
            centers, bounds = [], []
            for observation in (before, after):
                dt = max(abs(capture_pose_interval.lower-observation.observed.upper),
                         abs(capture_pose_interval.upper-observation.observed.lower))
                radius = observation.position_uncertainty[name] + velocity*dt
                centers.append(observation.positions[name]);bounds.append(radius)
            if name in getattr(self.fk,'continuous_joints',()):
                if sum(bounds) >= math.pi:
                    raise ValueError('Continuous wrap is ambiguous within approved velocity/uncertainty envelope')
                delta = finite(centers[1]-centers[0])
                centers[1] = centers[0]+math.atan2(math.sin(delta),math.cos(delta))
            intervals = [(center-radius,center+radius) for center,radius in zip(centers,bounds)]
            lower, upper = max(v[0] for v in intervals), min(v[1] for v in intervals)
            if lower > upper:
                raise ValueError('Measured movement violates the approved velocity/uncertainty envelope')
            positions[name], radii[name] = (lower+upper)/2, (upper-lower)/2
        poses = self.fk.evaluate(positions, radii)
        if set(poses) != {'camera', 'left', 'right'}:
            raise ValueError('Full camera and both actual wrist FK poses required')
        for value in poses.values():
            pose(value['position_m'], value['quaternion_xyzw'])
            pu, ru = finite(value['position_uncertainty_m']), finite(value['rotation_uncertainty_rad'])
            if not 0 <= pu <= self.maximum_position_uncertainty_m or not 0 <= ru <= self.maximum_rotation_uncertainty_rad:
                raise ValueError('Measured-pose uncertainty exceeds accepted registration budget')
        def rotate(q, v):
            x, y, z, w = q
            return [(1-2*(y*y+z*z))*v[0]+2*(x*y-z*w)*v[1]+2*(x*z+y*w)*v[2],
                    2*(x*y+z*w)*v[0]+(1-2*(x*x+z*z))*v[1]+2*(y*z-x*w)*v[2],
                    2*(x*z-y*w)*v[0]+2*(y*z+x*w)*v[1]+(1-2*(x*x+y*y))*v[2]]
        camera = poses['camera'];registered_frame = copy.deepcopy(frame)
        registered_frame['camera'] = dict(position=list(camera['position_m']),
            forward=rotate(camera['quaternion_xyzw'], (0., 0., 1.)),
            up=rotate(camera['quaternion_xyzw'], (0., -1., 0.)))
        for side in ('left', 'right'):
            registered_frame[side] = dict(position=list(poses[side]['position_m']),rotation_xyzw=list(poses[side]['quaternion_xyzw']),
                                          center=[.5, .5],size=[0.,0.],visible=False)
        record = dict(version=1, runtime_epoch=self.runtime_epoch, registration_epoch=self.registration_epoch, model_sha256=self.mount.model_sha256,
            mount_sha256=self.mount.sha256, sample_before_s=before.observed.lower, sample_after_s=after.observed.upper,
            capture_pose_interval_s=[capture_pose_interval.lower,capture_pose_interval.upper],
            pose_uncertainty={side:dict(position_m=value['position_uncertainty_m'],rotation_rad=value['rotation_uncertainty_rad']) for side,value in poses.items()},
            source='measured_model_fk_interval', execution_authorized=False, frame=registered_frame)
        self.records[frame_id] = copy.deepcopy(record)
        self.references[frame_id] = reference
        self.last_frame_id, self.last_capture_s = frame_id, captured
        while len(self.records) > self.capacity:
            expired,_=self.records.popitem(last=False);self.references.pop(expired,None)
        return record

    def cached(self, frame_id, *, now):
        record = self.records.get(frame_id)
        if record is None or finite(now)-record['capture_pose_interval_s'][0] > .5 or finite(now)<record['capture_pose_interval_s'][1]:
            return None
        return copy.deepcopy(record)
