"""Exercise the direct-frame tool's actual fault callback without launching its route."""
import ast
import copy
import os
from pathlib import Path

from teleop_v2.domain import MotionMode, Supervisor


def test_route_fault_records_details_and_fences_supervisor():
    source = Path(os.environ.get('DIRECT_FRAMES_SOURCE',
        Path(__file__).resolve().parents[1] / 'tools' / 'qualify_direct_frames.py'))
    tree = ast.parse(source.read_text(), filename=str(source))
    main = next(node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == 'main')
    callbacks = [node for node in main.body if isinstance(node, ast.FunctionDef) and node.name == 'fault']
    assert len(callbacks) == 1
    supervisor = Supervisor(robot_id='sim', config_hash='config', model_hash='model',
        source_clock_epoch='browser', plant_clock_epoch='plant', resolve_capture=lambda _: None)
    assert supervisor.connect('operator', 'session', 1000, authenticated=True)
    supervisor.calibrated = True
    channel = supervisor.channels['left']
    channel.mode = MotionMode.ACTIVE
    channel.grabbed = True
    generation = channel.generation
    loss_revision = supervisor.input_loss_revision
    faults = []
    namespace = {'supervisor': supervisor, 'faults': faults}
    callback = ast.Module(body=[copy.deepcopy(callbacks[0])], type_ignores=[])
    exec(compile(ast.fix_missing_locations(callback), str(source), 'exec'), namespace)
    details = {'source': 'transport'}
    namespace['fault']('owned_data_failure', 1100, details)
    assert faults == [{'reason': 'owned_data_failure', 'at_ns': 1100, 'details': details}]
    assert not supervisor.healthy and supervisor._common_reason() == 'health_lost'
    assert supervisor._last_now_ns == 1100
    assert supervisor.input_loss_revision == loss_revision + 1
    assert channel.mode == MotionMode.BRAKING and channel.reason == 'health_lost'
    assert not channel.grabbed and channel.generation == generation + 1
