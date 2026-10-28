"""Dimensioned finite motion limits; this descriptor enables no capability."""
from dataclasses import asdict, dataclass
import hashlib
import json
import math
from pathlib import Path
from functools import cached_property
from types import MappingProxyType
import numpy as np

BODY_NAMES = tuple(prefix+side for side in ('L','R')
    for prefix in ('Sp','Sr','Sw','Ep','Ww','Wr','Wp')) + ('NwC','NpC','TwC','BwR','BwL','BwC')


@dataclass(frozen=True)
class AxisLimits:
    name: str
    unit: str
    effort_unit: str
    source_lower: float
    source_upper: float
    lower: float
    upper: float
    reserve: float
    velocity: float
    acceleration: float
    jerk: float
    effort: float
    reference_velocity: float
    reference_acceleration: float
    reference_jerk: float
    tracking_error: float
    max_brake_time_s: float
    max_brake_travel: float

    def __post_init__(self):
        if (type(self.name) is not str or not self.name or
                self.unit not in ('radians','metres') or
                self.effort_unit != ('newtons' if self.unit=='metres' else 'newton_metres')):
            raise ValueError('explicit_axis_and_effort_units_required')
        fields = asdict(self)
        numbers = {k:v for k,v in fields.items() if k not in ('name','unit','effort_unit')}
        if any(type(v) not in (int,float) or not math.isfinite(v) for v in numbers.values()):
            raise ValueError('finite_dimensioned_axis_limits_required')
        if (self.reserve <= 0 or self.unit=='radians' and self.reserve < math.pi/180-1e-12 or
                not self.source_lower+self.reserve <= self.lower < self.upper <= self.source_upper-self.reserve):
            raise ValueError('source_range_and_internal_reserve_required')
        positive = set(numbers)-{'source_lower','source_upper','lower','upper'}
        if any(numbers[k] <= 0 for k in positive):
            raise ValueError('positive_axis_motion_bounds_required')
        if (self.reference_velocity > self.velocity or self.reference_acceleration > self.acceleration or
                self.reference_jerk > self.jerk or
                self.reference_velocity+self.reference_acceleration**2/(2*self.reference_jerk) > self.velocity+1e-12):
            raise ValueError('reference_and_cancellation_reserve_required')
        if self.tracking_error*2 >= self.upper-self.lower:
            raise ValueError('infeasible_axis_tracking_bound')


@dataclass(frozen=True)
class BodyMotionProfile:
    axes: tuple[AxisLimits, ...]
    physics_period_s: float = .002
    executor_period_s: float = .03
    max_candidate_s: float = .2

    def __post_init__(self):
        if (type(self.axes) is not tuple or any(type(a) is not AxisLimits for a in self.axes) or
                tuple(a.name for a in self.axes) != BODY_NAMES):
            raise ValueError('exact_typed_twenty_axis_profile_required')
        if (self.physics_period_s != .002 or self.executor_period_s not in(.03,.04) or
                type(self.max_candidate_s) not in (int,float) or not 0 < self.max_candidate_s <= .2):
            raise ValueError('declared_body_time_bounds_required')
        if any(a.unit != ('metres' if a.name=='TwC' else 'radians') for a in self.axes):
            raise ValueError('named_body_units_must_match_source_joint_kind')

    @classmethod
    def load(cls, path):
        raw = json.loads(Path(path).read_text())
        expected = {'schema','qualification','axes','physics_period_s','executor_period_s','max_candidate_s'}
        if (type(raw) is not dict or set(raw) != expected or raw['schema']!='dimensioned-body-motion-v1' or
                raw['qualification']!='PROSPECTIVE_MATH_DESCRIPTOR_NOT_RUNTIME_PROFILE'):
            raise ValueError('explicit_prospective_body_descriptor_required')
        if type(raw['axes']) is not list or len(raw['axes']) != 20:
            raise ValueError('exact_typed_twenty_axis_profile_required')
        try:
            return cls(tuple(AxisLimits(**a) for a in raw['axes']),raw['physics_period_s'],
                       raw['executor_period_s'],raw['max_candidate_s'])
        except (TypeError,KeyError) as error:
            raise ValueError('strict_dimensioned_axis_fields_required') from error

    @property
    def names(self): return tuple(a.name for a in self.axes)

    @cached_property
    def _arrays(self):
        result={}
        for name in AxisLimits.__dataclass_fields__:
            if name in('name','unit','effort_unit'):continue
            a=np.array([getattr(axis,name)for axis in self.axes],dtype=float)
            a.flags.writeable=False;result[name]=a
        return MappingProxyType(result)

    def array(self, name):
        if name in self._arrays:return self._arrays[name]
        a=np.array([getattr(axis,name)for axis in self.axes],dtype=float)
        a.flags.writeable=False;return a

    @property
    def lower(self): return self.array('lower')
    @property
    def upper(self): return self.array('upper')
    @property
    def motion_velocity(self): return self.array('velocity')
    @property
    def reference_velocity(self): return self.array('reference_velocity')
    @property
    def reference_acceleration(self): return self.array('reference_acceleration')
    @property
    def reference_jerk(self): return self.array('reference_jerk')
    @property
    def tracking_error(self): return self.array('tracking_error')
    @property
    def max_brake_time(self): return self.array('max_brake_time_s')
    @property
    def max_brake_travel(self): return self.array('max_brake_travel')
    @cached_property
    def raw(self):
        # Shared trajectory algebra needs seconds and a braking algorithm,
        # never an angular label for the prismatic coordinate.
        return MappingProxyType(dict(physics_period_s=self.physics_period_s,executor_period_s=self.executor_period_s,
            max_candidate_s=self.max_candidate_s,max_brake_s=max(self.max_brake_time),
            brake_enclosure_policy='absolute_then_signed_cartesian_v2'))
    @cached_property
    def identity(self):
        return hashlib.sha256(json.dumps(asdict(self),sort_keys=True,separators=(',',':')).encode()).hexdigest()
