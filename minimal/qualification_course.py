"""Detached controller stimulus for one current32s G1 course; never actuation."""
from pathlib import Path
import argparse, hashlib, json, math, sys
import numpy as np

DURATION_S = 32.
SOURCE_HZ = 60
RECENTER_S = (6., 13., 21.)
HELD_BEGIN_S = 26.


def posture(q0, t):
    # Same inspected feasible joint family as the existing minimal diagnostic.
    t = min(max(float(t), 0.), HELD_BEGIN_S)
    phase = .5 - .5 * math.cos(2 * math.pi * t / 10.)
    bend = .65 * (.5 - .5 * math.cos(math.pi * min(t / 2., 1.)))
    q = np.asarray(q0, dtype=float).copy()
    q[:7] += phase * np.array([.45, .12, 0., -.35, 0., .06, 0.])
    q[7:14] += phase * np.array([-.45, -.12, 0., .35, 0., -.06, 0.])
    q[3] -= bend
    q[10] += bend
    return q


def controls(t):
    # Separate signed segments permit physical direction and neutral-rest checks.
    forward = -.65 if .5 <= t < 4. else .65 if 5. <= t < 8. else 0.
    turn = .65 if 10.5 <= t < 15. else -.65 if 16. <= t < 20.5 else 0.
    lift = -.7 if 3. <= t < 6. else .7 if 7. <= t < 10. else 0.
    moving = t < HELD_BEGIN_S
    return dict(left_stick=[turn, forward], right_stick=[0., lift], l3=False, r3=False,
                x=any(begin <= t < begin + .1 for begin in RECENTER_S),
                head_yaw_rad=.24 * math.sin(t) if moving else .24 * math.sin(HELD_BEGIN_S),
                head_pitch_rad=.15 * math.sin(.7 * t) if moving else .15 * math.sin(.7 * HELD_BEGIN_S))


def build(candidate,*,latency_profile_name="local-v1"):
    candidate = Path(candidate).resolve()
    sys.path[:0] = [str(Path(__file__).parent), str(candidate / 'src')]
    from runtime import configuration
    from teleop_v2.mapping import matrix_quaternion
    cfg = configuration(candidate,latency_profile_name=latency_profile_name)
    plant = cfg.plant()  # Disabled initialization only; no owner/workers/physics.
    initial = plant.data.qpos.copy()
    q0 = initial[plant.body_qids].copy()
    rows = []
    for i in range(round(DURATION_S * SOURCE_HZ) + 1):
        t = i / SOURCE_HZ
        scratch = initial.copy()
        scratch[plant.body_qids] = posture(q0, t)
        wrists = plant.model.wrist_poses(scratch)
        rows.append(dict(time_s=t, phase='held_goal' if t >= HELD_BEGIN_S else 'moving',
            goals={side:dict(position=wrists[side].translation.tolist(),
                orientation=list(matrix_quaternion(wrists[side].rotation))) for side in ('left','right')}, **controls(t)))
    spans = {side:float(np.linalg.norm(np.ptp([r['goals'][side]['position'] for r in rows], axis=0))) for side in ('left','right')}
    return dict(schema='minimal-qualification-course-v1', duration_s=DURATION_S, source_hz=SOURCE_HZ,
        scope='Synthetic source over actual browser/native RGB route. Not Quest, optical, cloud, hardware or qualification evidence.',
        coordinate_frame='robot_base_at_acquisition', translation_gain=2., rotation_gain=1.,
        configuration_identity=cfg.identity, model_identity=plant.model.identity,
        generator_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        source_spans_m=spans, held_goal_begin_s=HELD_BEGIN_S, recenter_s=list(RECENTER_S),
        body_axis_windows_s=dict(turn_clockwise=[13.5,14.8],turn_counterclockwise=[19.,20.3],base_neutral=[10.05,10.3]),
        workflow=dict(startup_disabled_min_s=.25,startup_disabled_min_cycles=3,startup_max_s=20.,
            enable='fresh Y, ACK, release, automatic initial calibration; no startup X',
            acquisition='current measured capture wrist sphere, fresh grip, authoritative direct-grab ACK',
            after_course='both release, measured arm rest; Y hold3s then release; observe parked_disabled and motor-off within original20s',
            moving_stop='fresh Y/release/calibration/direct grips/neutral arming; <=6s commands then B while moving; measured rest',
            park_max_s=20.,moving_stop_command_max_s=6.,moving_stop_arm_delay_s=3.3,moving_stop_lift_delay_s=4.3),samples=rows)


def validate(course):
    if course.get('schema') != 'minimal-qualification-course-v1' or course.get('duration_s') != DURATION_S or course.get('source_hz') != SOURCE_HZ:
        raise ValueError('exact_current32s60Hz_course_required')
    rows = course['samples']
    if len(rows) != 1921 or any(abs(r['time_s'] - i / 60) > 1e-12 for i,r in enumerate(rows)):
        raise ValueError('complete_source_samples_required')
    if 'body_axis_windows_s' in course and course['body_axis_windows_s']!=dict(turn_clockwise=[13.5,14.8],turn_counterclockwise=[19.,20.3],base_neutral=[10.05,10.3]):
        raise ValueError('exact_prospective_source_windows_required')
    for row in rows:
        if row['l3'] is not False or row['r3'] is not False:
            raise ValueError('direct_sticks_without_clicks_required')
        for side in ('left','right'):
            goal=row['goals'][side]
            if len(goal['position']) != 3 or len(goal['orientation']) != 4 or not np.isfinite([*goal['position'],*goal['orientation']]).all() or abs(np.linalg.norm(goal['orientation'])-1)>1e-6:
                raise ValueError('finite_unit_goals_required')
    return True


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--candidate',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--latency-profile',choices=('local-v1','wan-mujoco-v1','wan-mujoco-v2'),default='local-v1');a=p.parse_args()
    course=build(a.candidate,latency_profile_name=a.latency_profile);validate(course)
    with a.output.open('x') as f:json.dump(course,f,separators=(',',':'));f.write('\n')
    print(json.dumps({k:v for k,v in course.items() if k!='samples'}))

if __name__=='__main__':main()
