"""Run unchanged normal assertions and timing assertions on one shared original decode."""
from pathlib import Path
import argparse,gzip,json,resource,sys
import route_endurance as pins
import route_qualification as route
import qualify_record as normal
from read_endurance import originals,timing_checks


def analyze(directory,candidate,course,browser,*,rhoda=False,latency_profile_name="local-v1"):
    if not rhoda and latency_profile_name!="local-v1":raise ValueError("wan_requires_explicit_rhoda_reader")
    if rhoda:
        from rhoda_readback import read
        report=read(directory,candidate,course,browser,latency_profile_name=latency_profile_name)
        return dict(schema='minimal-g34-Rhoda-course-readback-v1',passed=report['verdict']=='Pass current scoped checks' and all(report['checks'].values()),checks=report['checks'],normal=report,bound_input_files=report['original_inputs'],composition_reader=pins.reference(__file__),shared_decoder=pins.reference(Path(__file__).parent/'rhoda_readback.py'),admission=False,scope='Explicit current Rhoda scoped motion/timing/media/source readback; no legacy certified stopping predicates, route/G1/G4 admission or WAN claim.'),{}

    directory=Path(directory);sys.path.insert(0,str(Path(candidate)/'src'));samples,actions,events,boundaries,cycles,inventory=originals(directory);saved=normal.originals
    def decoded(requested):
        pins.need(Path(requested).resolve()==directory.resolve(),'exact shared decode directory')
        return samples,actions,events,dict(inventory,_boundaries=boundaries)
    try:
        normal.originals=decoded;report,intervals=normal.analyze(directory,candidate,course,browser)
    finally:normal.originals=saved
    timing,detail=timing_checks(cycles,samples,json.loads((directory/'preview-result.json').read_text()));checks=dict(report['checks'],**{'timing_'+k:v for k,v in timing.items()});passed=report['verdict']=='Pass scoped components'and all(timing.values())
    bound=dict(report['bound_input_files']);bound[str(directory/'preview-result.json')]=pins.digest(directory/'preview-result.json')
    return dict(schema='minimal-g34-course-readback-v1',passed=passed,checks=checks,normal=report,timing=detail,bound_input_files=bound,composition_reader=pins.reference(__file__),shared_decoder=pins.reference(Path(__file__).parent/'read_endurance.py'),admission=False,scope='One immutable original decode, unchanged normal-reader assertions plus independent complete-cycle/CPU assertions; no G1/G3/G4 admission.'),intervals


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('directory');p.add_argument('--candidate',required=True);p.add_argument('--course',required=True);p.add_argument('--browser',required=True);p.add_argument('--output',required=True);p.add_argument('--rhoda',action='store_true');p.add_argument('--latency-profile',choices=('local-v1','wan-mujoco-v1','wan-mujoco-v2'),default='local-v1');a=p.parse_args();resource.setrlimit(resource.RLIMIT_AS,(3*1024**3,3*1024**3))
    try:report,intervals=analyze(a.directory,a.candidate,a.course,a.browser,rhoda=a.rhoda,latency_profile_name=a.latency_profile)
    except Exception as error:report=dict(schema='minimal-g34-course-readback-v1',passed=False,error=repr(error),admission=False);intervals={}
    route.write(a.output,report)
    with gzip.open(str(a.output)+'.intervals.json.gz','xt',compresslevel=1)as f:json.dump(intervals,f,separators=(',',':'))
    print(json.dumps(dict(passed=report['passed'],failed=[k for k,v in report.get('checks',{}).items()if not v],error=report.get('error'))));return int(not report['passed'])
if __name__=='__main__':raise SystemExit(main())
