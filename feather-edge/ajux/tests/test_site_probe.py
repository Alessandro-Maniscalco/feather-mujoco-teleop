import importlib.util
from pathlib import Path
from types import SimpleNamespace
import hashlib

spec=importlib.util.spec_from_file_location('probe_site',Path(__file__).parents[2]/'handoff/probe_site.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)


def test_probe_parses_source_without_importing_or_exposing_config(tmp_path,monkeypatch):
    source=tmp_path/'arms_system.py'
    source.write_text("raise AssertionError('Never execute source')\nclass Robstride7MArm:\n def set_targets(self, positions=None, max_velocities=None): pass\n def freeze(self): pass\napply_gravity_compensation=True\n")
    dist=SimpleNamespace(version='0.2.0',files=['feathersdk/robot/actuator_systems/arms_system.py'],locate_file=lambda _:source)
    monkeypatch.setattr(m.importlib.metadata,'distribution',lambda _:dist)
    config=tmp_path/'private.json';config.write_text('{"credential":"do-not-expose"}')
    result=m.probe(config)
    assert result['hardware_initialized'] is False and result['execution_authorized'] is False
    assert result['config_sha256']==hashlib.sha256(config.read_bytes()).hexdigest()
    assert 'do-not-expose' not in str(result) and str(config) not in str(result)
    methods=result['source'][0]['methods']
    assert methods[0]['method']=='set_targets' and 'max_velocities' in methods[0]['arguments']


def test_missing_sdk_is_reported_without_import(monkeypatch):
    def absent(_):raise m.importlib.metadata.PackageNotFoundError('feathersdk')
    monkeypatch.setattr(m.importlib.metadata,'distribution',absent)
    result=m.probe()
    assert not result['sdk_installed'] and result['blockers'] and not result['hardware_initialized']


def test_wrong_installed_version_is_not_claimed_compatible(monkeypatch):
    dist=SimpleNamespace(version='0.1.7',files=[])
    monkeypatch.setattr(m.importlib.metadata,'distribution',lambda _:dist)
    result=m.probe()
    assert result['sdk_version']=='0.1.7' and len(result['blockers'])==2


def test_stop_signatures_and_calls_are_inspected_without_execution(tmp_path):
    p=tmp_path/'arms_system.py'
    p.write_text("raise AssertionError('No source execution')\nclass Robstride7MArm:\n def freeze(self, clean_parameters=True, key='secret-value'):\n  self.clean_parameters()\n def disable(self):\n  self.home()\n  motor.disable()\n def set_control_mode(self, control_mode='targets'): pass\n def _abort_impl(self):\n  self.disable()\n")
    result=m.inspect_source(p);methods={x['method']:x for x in result['methods']}
    assert methods['freeze']['defaults']['clean_parameters'] is True
    assert 'self.home' in methods['disable']['direct_calls']
    assert methods['set_control_mode']['defaults']['control_mode']=='targets'
    assert 'self.disable' in methods['_abort_impl']['direct_calls']
    assert 'secret-value' not in str(result)


def test_camera_probe_is_static_and_never_runs_reset_or_capture(tmp_path,monkeypatch):
    source=tmp_path/'camera_service.py'
    source.write_text("raise AssertionError('No camera opening')\nclass ZedCameraService:\n def capture_image(self):\n  self.camera.grab()\n  self.camera.get_timestamp(IMAGE)\n def reset_camera(self, password='camera-secret'):\n  self.camera.close()\n  self.camera.open()\n def detect_broken_pipeline(self, apply_fix=True):\n  self.reset_camera()\n")
    dist=SimpleNamespace(version='0.2.0',files=['feathersdk/robot/services/camera_service.py'],locate_file=lambda _:source)
    monkeypatch.setattr(m.importlib.metadata,'distribution',lambda _:dist)
    result=m.probe();methods={x['method']:x for x in result['source'][0]['methods']}
    assert 'self.camera.get_timestamp' in methods['capture_image']['direct_calls']
    assert methods['detect_broken_pipeline']['defaults']['apply_fix'] is True
    assert 'camera-secret' not in str(result)
    assert not result['hardware_initialized'] and not result['execution_authorized']


def test_clock_and_buffer_audit_does_not_execute_methods(tmp_path):
    p=tmp_path/'circular_buffer.py'
    p.write_text("raise AssertionError('No source execution')\ndef currtime():\n return time.monotonic()\nclass TimedCircularBuffer:\n def append(self, item, timestamp=None):\n  self.buffer.append(item)\n  self.timestamps.append(timestamp)\n def get_latest(self):\n  return self.get_latest_value(), self.get_latest_timestamp()\n")
    result=m.inspect_source(p)
    assert result['clock_functions'][0]['direct_calls']==['time.monotonic']
    methods={x['method']:x for x in result['methods']}
    assert methods['append']['direct_calls']==['self.buffer.append','self.timestamps.append']
    assert methods['get_latest']['direct_calls']==['self.get_latest_timestamp','self.get_latest_value']


def test_robot_lifecycle_is_parsed_without_constructor_or_initializer(tmp_path,monkeypatch):
    p=tmp_path/'robot.py'
    p.write_text("raise AssertionError('No SDK execution')\nclass FeatherRobot:\n def __init__(self, config=None):\n  self._init_comms_manager()\n  self._create_services_and_actuator_systems()\n def _initialize(self):\n  self.home()\ndef initialize_feather_system(config):\n return FeatherRobot(config)\n")
    dist=SimpleNamespace(version='0.2.0',files=['feathersdk/robot/robot.py'],locate_file=lambda _:p)
    monkeypatch.setattr(m.importlib.metadata,'distribution',lambda _:dist)
    result=m.probe();methods={x['method']:x for x in result['source'][0]['methods']}
    assert 'self._init_comms_manager' in methods['__init__']['direct_calls']
    assert result['source'][0]['lifecycle_functions'][0]['direct_calls']==['FeatherRobot']
    assert not result['source'][0]['clock_functions']
    assert not result['hardware_initialized'] and not result['execution_authorized']


def test_numeric_sensitive_signature_defaults_are_omitted(tmp_path):
    p=tmp_path/'robot.py'
    p.write_text('class FeatherRobot:\n def __init__(self, passcode=918273645, api_token=827364510, rate=50): pass\n')
    result=m.inspect_source(p)
    assert result['methods'][0]['defaults']['passcode']=='<default omitted>'
    assert result['methods'][0]['defaults']['api_token']=='<default omitted>'
    assert result['methods'][0]['defaults']['rate']==50
    assert '918273645' not in str(result) and '827364510' not in str(result)
