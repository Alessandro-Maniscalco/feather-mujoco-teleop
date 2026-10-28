"""Independent rigid-body oracles for R10-R12/R26, T13-T15."""
import math

import numpy as np
import pytest

from teleop_v2.mapping import GrabMapping, Pose, angular_error, matrix_quaternion, quaternion_matrix

IDENTITY = ((1., 0., 0.), (0., 1., 0.), (0., 0., 1.))
ORIGIN = Pose((0., 0., 0.), (0., 0., 0., 1.))


def axis_angle(axis, angle):
    axis = np.asarray(axis, dtype=float)
    axis /= np.linalg.norm(axis)
    return tuple(axis * math.sin(angle/2)) + (math.cos(angle/2),)


@pytest.mark.parametrize("axis", range(3))
@pytest.mark.parametrize("sign", (-1, 1))
def test_gain_two_signed_axes_and_lost_middle_sample(axis, sign):
    rotation = ((0., -1., 0.), (0., 0., -1.), (1., 0., 0.))
    anchor = Pose((.3, -.2, .7), axis_angle((1, 2, 3), .6))
    mapping = GrabMapping(anchor, ORIGIN, rotation)
    for displacement in (.010, .070):  # Missing .040 does not lose or accumulate motion.
        vector = np.zeros(3)
        vector[axis] = sign * displacement
        goal = mapping.goal(Pose(tuple(vector), ORIGIN.orientation))
        expected = np.asarray(anchor.position) + 2 * np.asarray(rotation)[:, axis] * sign * displacement
        assert np.max(np.abs(np.asarray(goal.position)-expected)) < 1e-12
        assert angular_error(goal, anchor) < 1e-7


@pytest.mark.parametrize("angle", (0.0, .3, math.pi-1e-8, math.pi))
def test_rotation_unscaled_in_calibrated_frame_and_quaternion_sign(angle):
    mapping = GrabMapping(ORIGIN, ORIGIN, IDENTITY)
    positive = Pose((0, 0, 0), axis_angle((0, 0, 1), angle))
    negative = Pose((0, 0, 0), tuple(-q for q in positive.orientation))
    a, b = mapping.goal(positive), mapping.goal(negative)
    expected = np.array(((math.cos(angle), -math.sin(angle), 0),
                         (math.sin(angle), math.cos(angle), 0), (0, 0, 1)))
    np.testing.assert_allclose(quaternion_matrix(a.orientation), expected, atol=1e-12)
    np.testing.assert_allclose(quaternion_matrix(b.orientation), expected, atol=1e-12)
    assert a.position == pytest.approx((0, 0, 0), abs=1e-12)


def test_nonzero_dynamic_attachment_fixed_point_vs_fixed_origin():
    mapping = GrabMapping(ORIGIN, ORIGIN, IDENTITY, attachment=(.10, 0, 0))
    orientation = axis_angle((0, 0, 1), math.pi/2)
    # A fixed grip origin rotates the selected local point from (.1,0) to (0,.1).
    origin_fixed = mapping.goal(Pose((0, 0, 0), orientation))
    assert origin_fixed.position == pytest.approx((-.2, .2, 0), abs=1e-12)
    # Translate the grip by (.1,-.1) to hold that attachment point fixed in XR.
    point_fixed = mapping.goal(Pose((.1, -.1, 0), orientation))
    assert point_fixed.position == pytest.approx((0, 0, 0), abs=1e-12)
    assert angular_error(point_fixed, origin_fixed) < 1e-7


def test_noncommuting_rotation_conjugation_matches_vector_oracle():
    r_bx = ((0., -1., 0.), (1., 0., 0.), (0., 0., 1.))
    initial = Pose((.1, .2, .3), axis_angle((0, 1, 0), .7))
    anchor = Pose((.4, -.2, .6), axis_angle((1, 0, 0), -.5))
    current = Pose(initial.position, axis_angle((0, 0, 1), .4))
    mapping = GrabMapping(anchor, initial, r_bx)
    goal = mapping.goal(current)
    # Rotate a test vector from anchor wrist to XR, undo initial controller,
    # apply current controller, then return it to base coordinates.
    v = np.array((.2, -.8, .3))
    expected = np.asarray(r_bx) @ quaternion_matrix(current.orientation) @ quaternion_matrix(initial.orientation).T @ np.asarray(r_bx).T @ quaternion_matrix(anchor.orientation) @ v
    np.testing.assert_allclose(quaternion_matrix(goal.orientation) @ v, expected, atol=1e-12)


def test_grab_and_regrab_anchor_continuity_with_far_controller():
    controller = Pose((10, -3, 7), axis_angle((1, 2, 3), 2.4))
    anchor = Pose((.3, -.7, .9), axis_angle((3, -2, 1), 1.2))
    mapping = GrabMapping(anchor, controller, IDENTITY, (.1, -.2, .3))
    goal = mapping.goal(controller)
    assert goal.position == pytest.approx(anchor.position, abs=1e-12)
    assert angular_error(goal, anchor) < 1e-7


@pytest.mark.parametrize("bad", (
    ((-1, 0, 0), (0, 1, 0), (0, 0, 1)),
    ((2, 0, 0), (0, 1, 0), (0, 0, 1)),
    ((float("nan"), 0, 0), (0, 1, 0), (0, 0, 1)),
))
def test_rejects_reflection_scaled_or_nonfinite_frame(bad):
    with pytest.raises(ValueError):
        GrabMapping(ORIGIN, ORIGIN, bad)


@pytest.mark.parametrize("orientation", ((0, 0, 0, 0), (0, 0, 0, 2), (float("nan"), 0, 0, 1)))
def test_rejects_malformed_quaternion(orientation):
    with pytest.raises(ValueError):
        Pose((0, 0, 0), orientation)


def test_mapping_freezes_mutable_input_and_does_not_alias_output():
    rotation = np.eye(3)
    attachment = [.1, .2, .3]
    mapping = GrabMapping(ORIGIN, ORIGIN, rotation, attachment)
    rotation[0, 0] = 100
    attachment[0] = 10
    assert mapping.goal(ORIGIN).position == (0., 0., 0.)
