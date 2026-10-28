"""Predeclared synthetic controller course; no plant or authority access."""
import math
from teleop_v2.mapping import Pose


def controller_pose_at(seconds):
    if not isinstance(seconds, (int, float)) or isinstance(seconds, bool) or not math.isfinite(seconds) or seconds < 0:
        raise ValueError('finite nonnegative original elapsed time required')
    angle = 0.
    if seconds < 2:
        position = (0., 0., .002 * seconds)
    elif seconds < 4:
        phase = math.pi * (seconds-2) / 2
        position = (.002*(1-math.cos(phase)), 0., .004+.002*math.sin(phase))
        angle = .05*math.sin(phase)
    elif seconds < 6:
        position = (.004-.002*(seconds-4), 0., .004)
    else:
        position = (0., 0., .004)
    return Pose(position, (0., 0., math.sin(angle/2), math.cos(angle/2)))
