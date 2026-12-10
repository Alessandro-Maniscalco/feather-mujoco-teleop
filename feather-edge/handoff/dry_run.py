"""Dependency-free offline contract rehearsal, not a simulator or hardware driver."""
import dataclasses,json,sys
from pathlib import Path
base=Path(__file__).resolve().parents[1]
for candidate in [base/'ajux/src',base/'src']:
 if candidate.exists():sys.path.insert(0,str(candidate))
from feather_teleop_ajux.site_contract import JointMap,SiteProfile,JointSample,FeedbackFrame,FeedbackGate

def fixture():
    names=['Sp','Sr','Sw','Ep','Ww','Wr','Wp']
    joints=tuple(JointMap(name+letter,f'fake_{side}_{i}',side,-1 if side=='right' else 1,.1 if i==0 else 0.,-1.,1.,.5,2.,20.,10.)
                 for side,letter in [('left','L'),('right','R')] for i,name in enumerate(names))
    profile=SiteProfile('0.2.0','0'*64,joints,.25,.002,maximum_field_skew_s=.005,maximum_joint_skew_s=.010)
    samples={j.motor:JointSample(j.to_motor(0.),0.,0.,100.,1) for j in joints}
    frame=FeedbackFrame(1,'robot-monotonic',.001,True,True,False,(),samples,dict(left='targets',right='targets'),
                        coherence_source='atomic_snapshot')
    return profile,frame

def run():
    profile,frame=fixture();gate=FeedbackGate(profile);measured=gate.observe(frame,100.01)
    plan=gate.sdk_target_plan({j.name:.01 for j in profile.joints},100.01)
    checks=[]
    def check(name,value):
        assert value,name;checks.append(dict(name=name,passed=True))
    check('Synthetic plans never authorize hardware',plan['execution_authorized'] is False)
    check('No duplicate gravity torque',all(t==0 for arm in plan['arms'].values() for t in arm['additional_torques'].values()))
    check('Mapped left target includes configured zero',plan['arms']['left']['positions']['fake_left_0']==.11)
    check('Mirrored right target includes configured zero',abs(plan['arms']['right']['positions']['fake_right_0']-.09)<1e-12)
    gate.observe(dataclasses.replace(frame,sequence=2),100.10)
    check('Repeated cached samples retain their original time',gate.samples['fake_left_0'].observed_s==100.)
    check('Recent frame cannot rejuvenate stale motor data',not gate.motion_ready(100.251))
    try:gate.sdk_target_plan({j.name:0. for j in profile.joints},100.251)
    except ValueError:checks.append(dict(name='Stale state blocks plan',passed=True))
    else:raise AssertionError('Stale state authorized a plan')
    return dict(scope='Pure fake contract, no SDK import/hardware/simulation/network',checks=checks,measured=measured,plan=plan)

if __name__=='__main__':print(json.dumps(run(),indent=2))
