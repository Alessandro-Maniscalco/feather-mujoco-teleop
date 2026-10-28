"""Six exact live-worker failures: preserve native curves, repair lineage."""
import json
import pytest
from teleop_v2.model import PROJECT
from teleop_v2.body_limits import BodyMotionProfile
from teleop_v2.body_groups import GroupProfile
from teleop_v2.body_polynomial_codec import encode,exact_phase_prefix
from teleop_v2.motion import JointState,MotionGenerator,PolynomialTrajectory
from teleop_v2.rate_policy import rate_components,rate_path


@pytest.mark.parametrize('case',range(6))
def test_original_live_rate_curves_are_bit_identical_with_an_exact_ordinary_prefix(case):
    k=PROJECT.parents[1]/'qualification/evidence/control-extension-20261019'
    row=json.loads((k/'body-rate-lineage-replay-v1.json').read_text())['results'][case]
    assert row['exact_old_scheduled_match']
    args=row['rate_input'];body=BodyMotionProfile.load(PROJECT/'profiles/body-motion-rounded-interval-prospective.json')
    generator=MotionGenerator(GroupProfile(body,args['group'],args['scale']))
    initial=JointState.create(**args['state'])
    ordinary,scheduled=rate_components(generator,initial,args['target'],args['horizon'])
    old=PolynomialTrajectory.from_dict(row['old_scheduled'])
    broken=PolynomialTrajectory.from_dict(row['old_sliced_ordinary'])
    assert encode(scheduled)==encode(old)
    assert encode(rate_path(generator,initial,args['target'],args['horizon']))==encode(old)
    assert not exact_phase_prefix(old,broken)  # Original accepted worker coefficients reproduce the defect.
    assert exact_phase_prefix(scheduled,ordinary)
    assert ordinary.duration==pytest.approx(args['horizon'],abs=1e-16)
