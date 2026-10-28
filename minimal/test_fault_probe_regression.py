"""Regression checks for the synthetic fault fixture, not qualification."""
import json
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parent))
from fault_probes import enabled_probe, dataclass_json
from teleop_v2.domain import SourceTime
import pytest


def test_enable_release_native_intervals_and_original_json(tmp_path):
    with enabled_probe() as p:
        rt=p.rt
        assert not rt.collision_recovery
        assert rt.actions._leases['y:global'].pressed is False
        assert len(p.intervals)==120
        assert all(row['authority']['left']['mode']=='passive' for row in p.intervals)
        intent=p.target('left')
        deadline=rt.body.deadline('left')
        before=len(p.intervals)
        assert rt.native is not None
        p.cycle()
        native=p.intervals[before:]
        assert len(native)==20
        assert [row['revision'] for row in native]==list(range(native[0]['revision'],native[0]['revision']+20))
        assert all(row['before_ns']<=row['sample_ns'] for row in native)
        pursuit=[row for row in native if row['authority']['left']['mode']=='pursuit']
        assert pursuit and all(row['authority']['left']['deadline_ns']==deadline and
            row['before_ns']+2_000_000<deadline for row in pursuit)
        original=SourceTime('local-monotonic',11,12,30,original_ns=11)
        rt.events.append(dict(kind='serialization_regression',source=original))
        p.save(tmp_path/'saved')
        summary=json.loads((tmp_path/'saved'/'summary.json').read_text())
        assert next(e['source'] for e in summary['events'] if e['kind']=='serialization_regression') == {
            'clock_epoch':'local-monotonic','earliest_ns':11,'latest_ns':12,
            'proof_expires_ns':30,'original_ns':11}
        assert summary['intervals']==before+20
        assert rt.arm_intents['left'] is intent
    with pytest.raises(TypeError):dataclass_json(object())
