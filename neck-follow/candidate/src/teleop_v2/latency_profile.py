"""Explicit local and experimental MuJoCo WAN original-time budgets.

Selection alone does not grant admission or change other policy limits.
"""
from dataclasses import dataclass

@dataclass(frozen=True)
class LatencyProfile:
    name: str
    input_ns: int
    video_ns: int
    operator_status_ns: int
    receipt_ms: int
    startup_ms: int
    held_y_ns: int = 200_000_000
    feedback_ns: int = 250_000_000
    collision_ns: int = 120_000_000
    endpoint_fit_ns: int = 350_000_000

_LOCAL = LatencyProfile('local-v1',200_000_000,500_000_000,250_000_000,1000,150)
_WAN = LatencyProfile('wan-mujoco-v1',400_000_000,1_000_000_000,1_000_000_000,1000,2000,endpoint_fit_ns=500_000_000)
_WAN2 = LatencyProfile('wan-mujoco-v2',500_000_000,1_000_000_000,1_000_000_000,1000,2000,endpoint_fit_ns=500_000_000)

def latency_profile(name='local-v1'):
    if name=='local-v1':return _LOCAL
    if name=='wan-mujoco-v1':return _WAN
    if name=='wan-mujoco-v2':return _WAN2
    raise ValueError('explicit_known_latency_profile_required')
