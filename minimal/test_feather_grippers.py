"""Exercise the exact generated tool model and bilateral authorized jaw motion."""
from pathlib import Path
import time

import numpy as np
import pytest

from demo import Fixture
from runtime import MinimalRuntime, configuration
from teleop_v2.body_inputs import BodyControls
from teleop_v2.body_physics_record import GRIPPER_WAN_SCHEMA, decode
from records import StreamMinimalPhysics


@pytest.fixture
def owner():
    root = Path(__file__).resolve().parents[1]
    config = root / 'local-model/configuration.json'
    if not config.is_file():
        pytest.skip('Generate the local 4310 model first')
    rt = MinimalRuntime(configuration(root / 'neck-follow/candidate', config,
                                      latency_profile_name='wan-mujoco-v2'), workers=False)
    try:
        yield rt, Fixture(rt)
    finally:
        rt.close()


def gripper_data(rt):
    plant = rt.plant
    return (plant.data.qpos[plant.gripper_qids].reshape(2, 2).sum(axis=1),
            plant.data.actuator_force[plant.gripper_actuators])


def cycle(rt, fixture, triggers=None):
    started = time.monotonic()
    fixture.health()
    if triggers is not None:
        action = fixture.action('body', presented_frame=fixture.shown(),
                                body_controls=BodyControls((0., 0.), (0., 0.), False, False, triggers))
        assert action.accepted, action
    rt.step()
    time.sleep(max(0, .04 - (time.monotonic() - started)))


def enable(rt, fixture):
    for _ in range(6):
        cycle(rt, fixture)
    assert rt.collision_result.accepted
    assert not rt.plant.support_enabled
    assert fixture.state('y', False).accepted
    ack = fixture.state('y', True)
    assert ack.accepted and ack.reason == 'enable_acknowledged', ack
    fixture.state('y', False)
    fixture.health()
    assert fixture.action('calibrate').accepted
    fixture.health()
    assert fixture.state('y', False).accepted


def test_native_grippers_follow_proportional_triggers_and_hold_on_loss(owner):
    rt, fixture = owner
    assert rt.model.mj.nu == 27
    np.testing.assert_allclose(gripper_data(rt)[0], [.095, .095], atol=1e-6)
    enable(rt, fixture)
    for triggers in ((0., 1.), (.5, .25), (1., 0.), (0., 0.)):
        for _ in range(32):
            cycle(rt, fixture, triggers)
        measured, effort = gripper_data(rt)
        expected = .095 * (1 - np.asarray(triggers))
        np.testing.assert_allclose(measured, expected, atol=0.001)
        assert max(abs(effort)) <= 2 + 1e-8
        assert rt.collision_result.accepted
        assert not rt.faults

    for _ in range(32):
        cycle(rt, fixture, (.5, 1.))
    for _ in range(22):
        cycle(rt, fixture, (None, .25))
    np.testing.assert_allclose(gripper_data(rt)[0], [.0475, .07125], atol=0.001)
    for _ in range(15):
        cycle(rt, fixture)
    np.testing.assert_allclose(gripper_data(rt)[0], [.0475, .07125], atol=0.001)
    assert fixture.state('b', True).accepted
    for _ in range(12):
        cycle(rt, fixture)
    assert rt.supervisor.stop_latched
    np.testing.assert_allclose(gripper_data(rt)[0], [.0475, .07125], atol=0.001)


def test_gripper_full_stroke_and_neck_follow_rate(owner):
    from math import sin, cos
    rt, fixture = owner
    enable(rt, fixture)
    assert fixture.action('head', presented_frame=fixture.shown(), head_orientation=(0., 0., 0., 1.)).accepted
    closed_at = None
    peak_neck_rate = 0.
    begin = rt.plant.data.time
    for _ in range(32):
        fixture.health()
        assert fixture.action('head', presented_frame=fixture.shown(), head_orientation=(0., sin(.275), 0., cos(.275))).accepted
        cycle(rt, fixture, (1., 1.))
        peak_neck_rate = max(peak_neck_rate, abs(rt.body.state.velocity[14]))
        if closed_at is None and max(gripper_data(rt)[0]) < .001:
            closed_at = rt.plant.data.time - begin
        assert not rt.faults
    assert closed_at is not None and .96 <= closed_at <= 1.12
    assert .45 <= peak_neck_rate <= .5 + 1e-9


def test_headset_profile_uses_unit_gain_and_hides_only_wrist_debug_geometry(owner):
    rt, _ = owner
    import mujoco

    assert rt.configuration.operator_translation_gain == rt.supervisor.translation_gain == 1.0
    model = rt.model.mj
    for side in ('left', 'right'):
        tip = model.site(f'hand_{side}_tcp').id
        vendor_grasp = model.site(f'tool_{side}_grasp_site').id
        np.testing.assert_allclose(rt.plant.data.site_xpos[tip], rt.plant.data.site_xpos[vendor_grasp], atol=1e-9)
        for axis in ('x','y','z'):
            geom = model.geom(f'{side}_tcp_{axis}')
            assert geom.type[0] == mujoco.mjtGeom.mjGEOM_CAPSULE
            assert geom.rgba[3] == 0 and geom.contype[0] == geom.conaffinity[0] == 0


def test_native_stop_freezes_an_inflight_gripper_target(owner):
    rt, fixture = owner
    enable(rt, fixture)
    for _ in range(5):
        cycle(rt, fixture, (1., 1.))
    before = gripper_data(rt)[0].copy()
    assert np.all((.015 < before) & (before < .085))
    rt.native.driver.run(steps=20, inject_step=0, inject_stop=True)
    after = gripper_data(rt)[0]
    np.testing.assert_allclose(after, before, atol=.004)


def test_attended_recorder_captures_the_four_extra_jaw_measurements(owner):
    rt, fixture = owner
    streams, samples = {}, {}

    class Recorder:
        def stream(self, name, metadata):
            streams[name] = metadata
            return name

        def offer(self, stream, raw):
            samples[stream] = raw
            return True

    records = StreamMinimalPhysics(rt, Recorder())
    enable(rt, fixture)
    fixture.action('body', presented_frame=fixture.shown(),
                   body_controls=BodyControls((0., 0.), (0., 0.), False, False, (.5, 1.)))
    rt.step(sink=records.record)
    assert records.receipt()['complete']
    assert streams[records.stream]['encoding'] == GRIPPER_WAN_SCHEMA
    readback = decode(samples[records.stream], schema=GRIPPER_WAN_SCHEMA,
                      latency_profile_name='wan-mujoco-v2')
    np.testing.assert_array_equal(readback['qpos'][rt.plant.gripper_qids],
                                  rt.last_observation.qpos[rt.plant.gripper_qids])
    assert readback['actuator_force'].shape == (27,)
