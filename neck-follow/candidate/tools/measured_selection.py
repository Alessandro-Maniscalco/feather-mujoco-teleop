"""Trusted synthetic capture-ring selection for the native MuJoCo fixture.

This uses actual capture/measured transforms. It does not establish a physical
controller ray, headset eye alignment, occlusion behavior or operator comfort.
"""
import math
import numpy as np

from teleop_v2.actions import SelectionEvidence, SelectionWitness, DirectSelectionWitness
from teleop_v2.mapping import Pose, matrix_quaternion


class MeasuredSelection:
    witness_type = SelectionWitness
    def __init__(self, runtime, profile_hash, *, radius_m=.025,
                 max_translation_drift_m=.005, max_rotation_drift_rad=math.radians(2)):
        if not all(math.isfinite(v) and v > 0 for v in (radius_m,max_translation_drift_m,max_rotation_drift_rad)):
            raise ValueError("finite synthetic selection bounds required")
        self.runtime, self.profile_hash = runtime, profile_hash
        self.radius_m, self.translation_bound, self.rotation_bound = radius_m,max_translation_drift_m,max_rotation_drift_rad
        self.last = {}

    def __call__(self, channel, witness, frame, observation, now_ns):
        runtime = self.runtime
        capture = runtime.registry.capture(frame.reference)
        measured = runtime.last_observation
        reason = None
        if type(witness) is not self.witness_type or channel not in ('left','right'):
            reason = "selection_policy"
        elif (capture is None or capture.model_hash != runtime.model.identity or
            capture.reference.profile_hash != self.profile_hash or not capture.wrists_world):
            reason = "capture_geometry_unqualified"
        elif (observation is None or observation.sequence != runtime.observation_sequence or
              not 0 <= now_ns-measured.sample_ns <= 250_000_000):
            reason = "current_measurement_unqualified"
        elif witness.coordinate_frame != "world":
            reason = "selection_frame"
        if reason:
            self.last[channel] = {"qualified":False,"reason":reason}
            return None
        wrists = {side:(np.asarray(position),np.asarray(rotation).reshape(3,3))
                  for side,position,rotation in capture.wrists_world}
        old_position, old_rotation = wrists[channel]
        current_position, current_rotation = measured.wrists[channel]
        drift = float(np.linalg.norm(old_position-current_position))
        angle = float(np.arccos(np.clip((np.trace(old_rotation.T@current_rotation)-1)/2,-1,1)))
        selected, detail = self._selected(channel, witness, wrists)
        qualified = (selected and drift <= self.translation_bound and angle <= self.rotation_bound)
        self.last[channel] = {"qualified":qualified,"frame_id":frame.reference.frame_id,
            "measured_capture_drift_m":drift,"measured_capture_rotation_drift_rad":angle,
            "radius_m":self.radius_m,"translation_bound_m":self.translation_bound,
            "rotation_bound_rad":self.rotation_bound,**detail,
            "scope":"RGB measured geometry; asserted operator grip point is not independent optical proof"}
        if not qualified:
            return None
        position,rotation = measured.wrist_in_base(channel)
        return SelectionEvidence(Pose(tuple(position),matrix_quaternion(rotation)),
                                 observation.sequence,frame.reference)

    def _selected(self, channel, witness, wrists):
        origin, direction = np.asarray(witness.ray_origin),np.asarray(witness.ray_direction)
        hits = []
        for side,(position,_) in wrists.items():
            delta = position-origin
            along = float(np.dot(delta,direction))
            perpendicular2 = float(np.dot(delta,delta)-along*along)
            if along > 0 and perpendicular2 <= self.radius_m**2:
                hits.append((along-math.sqrt(max(0.,self.radius_m**2-perpendicular2)),side))
        return bool(hits) and min(hits)[1] == channel, {"ray_frame":"world"}


class DirectMeasuredSelection(MeasuredSelection):
    witness_type = DirectSelectionWitness

    def __init__(self, runtime, profile_hash, *, radius_m=.06, **kwargs):
        if radius_m > .1:raise ValueError('bounded direct selection radius required')
        super().__init__(runtime, profile_hash, radius_m=radius_m, **kwargs)

    def _selected(self, channel, witness, wrists):
        point = np.asarray(witness.point_world)
        distance = float(np.linalg.norm(point-wrists[channel][0]))
        valid = (witness.mode == 'direct_proximity_v1' and point.shape == (3,) and
                 np.isfinite(point).all() and distance <= self.radius_m)
        return bool(valid), {'mode':'direct_proximity_v1','point_frame':'world','point_distance_m':distance}


def capture_ray(capture, channel):
    """Scripted client ray from the exact virtually presented left-eye capture."""
    origin = np.asarray(capture.left_world).reshape(4,4)[:3,3]
    target = np.asarray(next(row[1] for row in capture.wrists_world if row[0] == channel))
    direction = target-origin
    length = float(np.linalg.norm(direction))
    if length <= 0:
        raise ValueError("degenerate scripted selection ray")
    return tuple(origin),tuple(direction/length)
