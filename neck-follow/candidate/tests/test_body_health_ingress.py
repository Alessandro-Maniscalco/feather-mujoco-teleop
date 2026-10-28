"""Owned health is observed before each real physics acquisition, not control work."""
import threading
import time
import pytest
from teleop_v2.body_runtime import BodyRuntime
from test_body_runtime import configuration, inputs


@pytest.mark.parametrize('death_step', [0, 7, 14])
def test_health_loss_is_fenced_before_the_next_acquisition(configuration, death_step):
    with BodyRuntime(configuration, workers=False) as runtime:
        s = runtime.supervisor
        assert s.connect('operator', 'health-test', time.monotonic_ns(), authenticated=True)
        seen, samples = [], []
        revision = runtime.plant.revision
        owner = threading.get_ident()

        def health(now):
            assert threading.get_ident() == owner
            assert now >= s._last_now_ns
            seen.append(runtime.plant.revision)
            if len(seen) == death_step + 1:
                runtime.external_fault('owned_health_test', now)

        runtime.substep_sink = lambda o, *args: samples.append(
            (o.original.revision, s.stop_latched))
        runtime.step(health_ingress=health)
        assert seen == list(range(revision, revision + runtime.physics_steps))
        assert samples == [(revision + i + 1, i >= death_step)
                           for i in range(runtime.physics_steps)]
        assert runtime.stats['substeps'] == runtime.physics_steps
        assert runtime._guard_latched == {'owned_health_test'}


@pytest.mark.parametrize('callback', [False, 7, object()])
def test_health_callback_requires_an_explicit_callable(configuration, callback):
    with BodyRuntime(configuration, workers=False) as runtime:
        with pytest.raises(ValueError, match='realtime_owner_health_ingress_required'):
            runtime.step(health_ingress=callback)
        assert runtime.plant.revision == 0


def test_virtual_time_cannot_invoke_live_health_callback(configuration):
    with BodyRuntime(configuration, workers=False) as runtime:
        with pytest.raises(ValueError, match='realtime_owner_health_ingress_required'):
            runtime.step(runtime.last_observation.sample_ns,
                         health_ingress=lambda _: pytest.fail('virtual callback'))
        assert runtime.plant.revision == 0
