"""Regression: a Rhoda probe readback never passes when the owner declares incomplete evidence.

rhoda_readback is imported from PYTHONPATH; CHECKOUT env var names the checkout root (for pinned files).
Heavy oracles are stubbed with passing results so only the verdict assembly is exercised.
"""
import hashlib, json, os, sys, types
from pathlib import Path
import pytest
import rhoda_readback as rr

CHECKOUT = Path(os.environ.get('CHECKOUT', Path(__file__).resolve().parents[1])).resolve()


def run_probe(tmp_path, monkeypatch, close_overrides):
    run = tmp_path / 'run'; (run / 'originals').mkdir(parents=True)
    for name in ('producer-result.json', 'writer-result.json'):
        (run / 'originals' / name).write_text('{}\n')
    sha = lambda p: hashlib.sha256(Path(p).read_bytes()).hexdigest()
    pinned = [CHECKOUT / 'minimal/rhoda_guard.py', CHECKOUT / 'neck-follow/candidate/src/teleop_v2/target_rejection.py']
    (run / 'qualification-manifest.json').write_text(json.dumps(dict(
        source_files_sha256={str(p): sha(p) for p in pinned}, model_identity='m', configuration_identity='c')))
    close = dict(rest_at_close=True, cleanup_errors=[], evidence_incomplete=False, faults=[],
                 minimal_records=dict(complete=True, event_loss=False, event_drops=0,
                                      physics=dict(complete=True, drops=0, guard_rejected=0)))
    for key, value in close_overrides.items():
        if key.startswith('records.'):close['minimal_records'][key[8:]] = value
        else:close[key] = value
    (run / 'preview-result.json').write_text(json.dumps(close))
    samples = [dict(original_ns=1_000_000_000 + 2_000_000 * i, simulation_time_ns=2_000_000 * i, physics_revision=i + 1)
               for i in range(3)]
    descriptor = {1: dict(name='complete-body-physics-substeps',
                          metadata=dict(encoding='complete-body-physics-fixed-layout-v1', motion_policy='policy'))}
    monkeypatch.setattr(rr, 'load_originals', lambda d, **k: (samples, [], [], [], [{}], dict(records=4, physics_steps=3, stream_descriptors=descriptor)))
    monkeypatch.setattr(rr, 'joint_checks', lambda *a, **k: dict(all_states_finite=True))
    monkeypatch.setattr(rr, 'interval_checks', lambda *a, **k: (dict(every_authorized_interval_original200ms=True), {}))
    monkeypatch.setattr(rr, 'timing_checks', lambda *a, **k: (dict(supported_work_p99=True), {}))
    cfg = types.SimpleNamespace(motion_policy='policy', load=lambda: (types.SimpleNamespace(raw={}), None, None, None), plant=lambda: None)
    monkeypatch.setitem(sys.modules, 'runtime', types.SimpleNamespace(configuration=lambda *a, **k: cfg))
    monkeypatch.setenv('TELEOP_REQUIREMENTS_PATH', str(CHECKOUT / 'REQUIREMENTS_and_SPECS.md'))
    return rr.read(run, CHECKOUT / 'neck-follow/candidate', None, None, probe=True)


def test_complete_owner_receipts_still_pass(tmp_path, monkeypatch):
    assert run_probe(tmp_path, monkeypatch, {})['verdict'] == 'Pass current scoped checks'


@pytest.mark.parametrize('override', [{'evidence_incomplete': True}, {'records.complete': False},
    {'records.event_loss': True}, {'records.event_drops': 17}, {'minimal_records': None}])
def test_owner_declared_incomplete_evidence_never_passes_probe(tmp_path, monkeypatch, override):
    assert run_probe(tmp_path, monkeypatch, override)['verdict'] != 'Pass current scoped checks'
