"""Bounded offline source, quota, fixed-window and corruption controls; no owner/socket/GPU."""
from pathlib import Path
import copy,json,os,pickle,struct,sys,tempfile,unittest,zlib
from unittest.mock import patch
from argparse import Namespace
import numpy as np
import moving_endurance as m
import read_endurance as reader
import route_endurance as pins
import route_qualification as route
from teleop_v2.body_physics_record import dtype_for,SCHEMA

class G34Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        p=Path('/home/alessandro/teleop-rebuild-2026-10-16/teleop-v2/orchestration/20261021-wave2/requirements-completion-root-v1/full-route-v5/course.json')
        cls.original=json.loads(p.read_text());cls.course=m.build_course(cls.original)
    def test_exact180s_source_preserves_original(self):
        original=copy.deepcopy(self.original);self.assertTrue(m.validate_course(self.course));self.assertEqual(self.original,original);self.assertEqual(len(self.course['samples']),10801);self.assertIsNone(self.course['held_goal_begin_s'])
    def test_every_window_has_simultaneous_nonvacuous_demand(self):
        for a,b in m.WINDOWS:
            rows=[r for r in self.course['samples']if a<=r['time_s']<=b]
            for side in ('left','right'):
                self.assertGreater(np.linalg.norm(np.ptp([r['goals'][side]['position']for r in rows],axis=0)),.25)
            self.assertTrue(any(r['left_stick'][1]for r in rows));self.assertTrue(any(r['left_stick'][0]for r in rows));self.assertTrue(any(r['right_stick'][1]>0 for r in rows));self.assertTrue(any(r['right_stick'][1]<0 for r in rows))
    def test_no_source_pose_jump_at_period_boundary(self):
        for side in ('left','right'):
            p=np.array([r['goals'][side]['position']for r in self.course['samples']]);self.assertLess(max(np.linalg.norm(np.diff(p,axis=0),axis=1)),.025)
    def test_missing_original_source_row_rejected(self):
        course=copy.deepcopy(self.course);course['samples'].pop(7000)
        with self.assertRaisesRegex(ValueError,'complete180'):m.validate_course(course)
    def test_nonunit_or_nonfinite_source_rejected(self):
        course=copy.deepcopy(self.course);course['samples'][6000]['goals']['left']['orientation']=[0,0,0,2]
        with self.assertRaisesRegex(ValueError,'unit'):m.validate_course(course)
    def test_endurance_browser_changes_only_declared_length_and_cap(self):
        with tempfile.TemporaryDirectory()as directory:
            original=Path(m.__file__).parent/'qualification_browser.mjs';out=Path(directory)/'browser.mjs';binding=m.adapt_browser(original,out);raw=out.read_text()
            for before,after in reversed(binding['replacements']):raw=raw.replace(after,before,1)
            self.assertEqual(raw,original.read_text());self.assertIn('await pump(180000)',out.read_text());self.assertIn('written>256*1024**2',out.read_text())
    def test_every_live_case_preflights_full_retention_caps(self):
        self.assertEqual(route.ROUTE_RETAINED_CAP_BYTES,914*1024**2);self.assertEqual(route.COLD_RETAINED_CAP_BYTES,144*1024**2)
    def test_exact_quota_and_worstcase_browser_storage(self):
        value=pins.moving_retention();self.assertEqual(pins.moving_storage_bytes(value),688914432);self.assertGreater(value['browser_retained_allowance_bytes'],value['browser_uncompressed_limit_bytes'])
        with tempfile.TemporaryDirectory()as directory:
            p=Path(directory)/'retention.json';p.write_text(json.dumps(value));self.assertEqual(pins.load_moving_retention(p,pins.digest(p),session_seconds=240),value)
    def test_quota_corruption_and_duration_refused(self):
        with tempfile.TemporaryDirectory()as directory:
            p=Path(directory)/'retention.json';value=pins.moving_retention();p.write_text(json.dumps(value));sha=pins.digest(p)
            with self.assertRaisesRegex(ValueError,'240'):pins.load_moving_retention(p,sha,session_seconds=1800)
            value['originals_quota_bytes']+=1;p.write_text(json.dumps(value))
            with self.assertRaises(ValueError):pins.load_moving_retention(p,sha,session_seconds=240)
            with self.assertRaisesRegex(ValueError,'declaration'):pins.load_moving_retention(p,pins.digest(p),session_seconds=240)
    def test_float_quota_is_not_exact_integer_declaration(self):
        with tempfile.TemporaryDirectory()as directory:
            p=Path(directory)/'retention.json';value=pins.moving_retention();value['originals_quota_bytes']=float(value['originals_quota_bytes']);p.write_text(json.dumps(value))
            with self.assertRaisesRegex(ValueError,'declaration'):pins.load_moving_retention(p,pins.digest(p),session_seconds=240)
    def interval_fixture(self,poor=0):
        course=dict(samples=[dict(time_s=float(i),goals={'left':dict(position=[i*.2,0,0])})for i in range(181)])
        intervals=[dict(source_time_bounds_s=[120+i*.05,120+(i+1)*.05],wall_ns=50_000_000,measured_wall_speed_m_s=0. if i<poor else .2)for i in range(600)]
        return intervals,course
    def test_continuity_past_old32s_boundary_is_measured(self):
        intervals,course=self.interval_fixture();report,rows=reader.continuity(intervals,course,'left',(120,150));self.assertTrue(all(report['checks'].values()));self.assertEqual(report['eligible_ns'],30_000_000_000);self.assertEqual(len(rows),600)
    def test_hidden300ms_motion_hole_fails_selected250ms_limit(self):
        intervals,course=self.interval_fixture(6);report,_=reader.continuity(intervals,course,'left',(120,150));self.assertFalse(report['checks']['maximum_low_speed250ms']);self.assertEqual(report['longest_below20pct_ns'],300_000_000)
    def test_selected250ms_hole_is_allowed_with_three_percent_total(self):
        intervals,course=self.interval_fixture(5);report,_=reader.continuity(intervals,course,'left',(120,150))
        self.assertTrue(report['checks']['maximum_low_speed250ms'])
        self.assertTrue(report['checks']['low_speed_fraction3pct'])
        self.assertEqual(report['longest_below20pct_ns'],250_000_000)
    def test_missing_demand_cannot_vacuously_pass(self):
        _,course=self.interval_fixture();report,_=reader.continuity([],course,'left',(120,150));self.assertFalse(report['checks']['eligible_at_least2s'])
    def test_resource_observer_reads_only_current_owned_process(self):
        row=m.resource_snapshot([os.getpid()]);self.assertGreater(row['rss_bytes'],0);self.assertLessEqual(row['count'],64);self.assertTrue(all(r['pid']>0 and r['start_ticks']>0 for r in row['processes']))
    def test_missing_preview_hook_refuses_before_any_process(self):
        with tempfile.TemporaryDirectory()as directory:
            root=Path(directory);minimal=root/'minimal';minimal.mkdir();(minimal/'preview.py').write_text('no retention hook')
            a=Namespace(output=str(root/'case'),minimal=str(minimal),candidate=str(root/'candidate'),python=sys.executable,node='unused',owner_cpu=None)
            with patch.object(pins,'storage_preflight',return_value={}),patch.object(m.subprocess,'Popen')as launch:
                result=m.run(a);launch.assert_not_called();self.assertFalse(result['scoped_pass']);self.assertIn('retention hook required',result['error'])
    def test_course_composition_rejects_missing_execution(self):
        with self.assertRaisesRegex(ValueError,'count'):route.audit_courses([],count=3)
    def timing_fixture(self):
        import gzip
        with gzip.open(Path(__file__).parent/'fault_fixtures/timing_pacing_original_v1.json.gz','rt')as f:fixture=json.load(f)
        samples=[]
        for row in fixture['rows']:
            for revision in range(row['first_revision']+1,row['final_revision']+1):
                samples.append(dict(physics_revision=revision,original_ns=row['final_sample_ns']-(row['final_revision']-revision)*2_000_000,simulation_time_ns=round(row['simulation_s']*1e9)-(row['final_revision']-revision)*2_000_000,flags=dict(acquired_support_enabled=True,owner_support_enabled=True,operator_enabled=True,stop_latched=False),actuator_force=np.zeros(23),qvel=np.zeros(29),qacc=np.zeros(29),authority=[]))
        return fixture,samples,dict(cycles=len(fixture['rows']),shutdown_cycles=[],final_pacing_tail=fixture['final_tail'])
    def test_composed_reader_preserves_actual_integer_CPU_accounting(self):
        fixture,samples,close=self.timing_fixture();checks,_=reader.timing_checks(fixture['rows'],samples,close);self.assertTrue(checks['original_integer_CPU_credit']);self.assertTrue(checks['exact_twenty_step_cycle_binding'])
    def test_composed_reader_rejects_hidden_actual_publication_CPU(self):
        fixture,samples,close=self.timing_fixture();close['final_pacing_tail']['publication_tail_cpu_ns']+=1;checks,_=reader.timing_checks(fixture['rows'],samples,close);self.assertFalse(checks['original_integer_CPU_credit'])
    def test_whole_original_loader_rejects_truncated_archive(self):
        with tempfile.TemporaryDirectory()as directory:
            out=Path(directory)/'originals';out.mkdir();(out/'000.tv2r').write_bytes(b'TV2R')
            with self.assertRaisesRegex(ValueError,'truncated'):reader.originals(directory)
if __name__=='__main__':unittest.main()
