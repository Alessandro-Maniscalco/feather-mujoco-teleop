"""Enable arriving inside a row needs geometry before its first supported step."""
import json,time
from test_runtime import CANDIDATE,MinimalRuntime,configuration,Fixture

def test_first_supported_interval_is_checked_when_enable_arrives_midcycle(tmp_path):
    rt=MinimalRuntime(configuration(CANDIDATE),workers=False);f=Fixture(rt);seen=[];admission=[]
    try:
        for _ in range(6):
            start=time.monotonic();f.health();rt.step();time.sleep(max(0,.04-(time.monotonic()-start)))
        f.health();assert f.state('y',False).accepted;base=rt.stats['substeps']
        def ingress(_):
            if not admission and rt.stats['substeps']-base==7:
                f.health();ack=f.state('y',True)
                assert ack.accepted and ack.reason=='enable_acknowledged'
                admission.append(rt.last_observation.revision)
        def sink(o,*_):
            if o.support_enabled:seen.append({'revision':o.original.revision,'sample_ns':o.original.sample_ns,
                'collision_revision':None if rt.collision_sample is None else rt.collision_sample['revision']})
        rt.step(health_ingress=ingress,sink=sink)
        (tmp_path/'midcycle-originals.json').write_text(json.dumps({'base':base,'admission':admission,'supported':seen},indent=2)+'\n')
        assert admission and seen and seen[0]['revision']==admission[0]+1
        assert seen[0]['collision_revision']==admission[0],seen[0]
        assert not rt.faults
    finally:rt.close()
