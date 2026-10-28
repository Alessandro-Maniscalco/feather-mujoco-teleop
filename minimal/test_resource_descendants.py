"""Fake-filesystem checks only: this module never reads live /proc."""
import ast
import io
import json
import os
from pathlib import Path
import shutil
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

SOURCE=Path(__file__).with_name('moving_endurance.py')
if os.environ.get('RESOURCE_TEST_SOURCE'):SOURCE=Path(os.environ['RESOURCE_TEST_SOURCE'])


def load_snapshot(root):
    tree=ast.parse(SOURCE.read_text())
    node=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='resource_snapshot')
    def path(value):
        return root if value=='/proc' else Path(value)
    def need(value,message):
        if not value:raise ValueError(message)
    clock=iter(range(1_000_000,10_000_000))
    namespace=dict(Path=path,time=SimpleNamespace(monotonic_ns=lambda:next(clock)),
        pins=SimpleNamespace(need=need),json=json)
    exec(compile(ast.Module(body=[node],type_ignores=[]),str(SOURCE),'exec'),namespace)
    return namespace['resource_snapshot']


def stat(pid,ticks=100,threads=1):
    fields=['S']+['0']*18+[str(ticks)]+['0']*5;fields[17]=str(threads)
    return f'{pid} (name with ) parentheses) '+' '.join(fields)+'\n'


class ResourceDescendants(unittest.TestCase):
    def setUp(self):
        self.temporary=tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root=Path(self.temporary.name)
        self.snapshot=load_snapshot(self.root)

    def process(self,pid,*,tasks=None,threads=None,rss=8,ticks=None):
        tasks={pid:[]} if tasks is None else tasks
        base=self.root/str(pid);base.mkdir(parents=True,exist_ok=True)
        (base/'stat').write_text(stat(pid,ticks or pid*100))
        (base/'status').write_text(f'Pid:\t{pid}\nTgid:\t{pid}\nThreads:\t{threads if threads is not None else len(tasks)}\nVmRSS:\t{rss} kB\n')
        for tid,children in tasks.items():
            task=base/'task'/str(tid);task.mkdir(parents=True,exist_ok=True)
            (task/'stat').write_text(stat(tid,tid*100))
            (task/'children').write_text(' '.join(map(str,children)))
        return base

    def incomplete(self,seeds,reason):
        with self.assertRaises(ValueError) as caught:self.snapshot(seeds)
        self.assertIn(reason,str(caught.exception))
        sample=caught.exception.sample
        self.assertEqual(sample['count'],len(sample['processes']))
        self.assertEqual(sample['threads'],sum(p['threads'] for p in sample['processes']))
        self.assertEqual(sample['rss_bytes'],sum(p['rss_bytes'] for p in sample['processes']))
        self.assertEqual(json.loads(str(caught.exception).split(':',1)[1]),sample)
        return sample

    def intercept(self,target,action):
        original=Path.open;count=0
        def opened(path,*args,**kwargs):
            nonlocal count
            if path==target:
                count+=1
                replacement=action(count)
                if replacement is not None:return replacement
            return original(path,*args,**kwargs)
        return patch.object(Path,'open',opened)

    def test_nonmain_thread_child_and_thread_created_grandchild(self):
        self.process(1,tasks={1:[],11:[2]})
        self.process(2,tasks={2:[],22:[3]})
        self.process(3)
        row=self.snapshot([1])
        self.assertEqual({p['pid'] for p in row['processes']},{1,2,3})
        self.assertEqual((row['count'],row['threads'],row['rss_bytes']),(3,5,24*1024))
        self.assertEqual(row['observed_tasks'],5)
        self.assertLess(row['collection_started_ns'],row['original_ns'])

    def test_duplicate_roots_children_and_cycles_are_counted_once(self):
        self.process(1,tasks={1:[2,2],11:[2]});self.process(2,tasks={2:[1]})
        row=self.snapshot([1,1,2])
        self.assertEqual(row['count'],2)
        self.assertEqual(len({(p['pid'],p['start_ticks']) for p in row['processes']}),2)
        self.assertEqual((row['threads'],row['rss_bytes']),(3,16384))

    def test_unrelated_process_is_never_scanned(self):
        self.process(1);self.process(999)
        with self.intercept(self.root/'999/stat',lambda _:(_ for _ in ()).throw(AssertionError('unrelated read'))):
            self.assertEqual([p['pid'] for p in self.snapshot([1])['processes']],[1])

    def test_proved_process_exit_is_churn_without_zero_row(self):
        self.process(1,tasks={1:[2]})
        row=self.snapshot([1])
        self.assertEqual(row['count'],1);self.assertEqual(row['rss_bytes'],8192)
        self.assertEqual(row['churn'][0]['kind'],'process_path_gone')
        self.assertIsNone(row['churn'][0]['start_ticks'])

    def test_process_exiting_during_acquisition_retains_identity_in_churn(self):
        base=self.process(1)
        def remove(_):shutil.rmtree(base)
        with self.intercept(base/'status',remove):row=self.snapshot([1])
        self.assertEqual(row['count'],0)
        self.assertEqual(row['churn'][0]['start_ticks'],100)

    def test_proved_task_exit_preserves_process_rss_and_threads(self):
        base=self.process(1,tasks={1:[],11:[]})
        def remove(_):shutil.rmtree(base/'task/11')
        with self.intercept(base/'task/11/children',remove):row=self.snapshot([1])
        self.assertEqual((row['count'],row['threads'],row['rss_bytes']),(1,2,8192))
        self.assertEqual(row['churn'][0]['kind'],'task_path_gone')
        self.assertEqual(row['churn'][0]['task_start_ticks'],1100)
        self.assertLess(row['churn'][0]['observed_ns'],row['original_ns'])

    def test_missing_live_process_field_is_incomplete(self):
        base=self.process(1);(base/'stat').unlink()
        self.incomplete([1],'missing_file_in_present_directory')

    def test_missing_live_task_field_is_incomplete(self):
        base=self.process(1);(base/'task/1/children').unlink()
        self.incomplete([1],'missing_file_in_present_directory')

    def test_permission_denied_is_not_churn(self):
        base=self.process(1)
        def denied(_):raise PermissionError('fake denied')
        with self.intercept(base/'status',denied):
            row=self.incomplete([1],'PermissionError')
        self.assertEqual(row['churn'],[])

    def test_identity_check_permission_failure_is_not_proved_exit(self):
        self.process(1,tasks={1:[2]})
        original=Path.stat
        def denied(path,*args,**kwargs):
            if path==self.root/'2':raise PermissionError('fake denied')
            return original(path,*args,**kwargs)
        with patch.object(Path,'stat',denied):self.incomplete([1],'PermissionError')

    def test_changed_process_lifetime_is_incomplete(self):
        base=self.process(1)
        with self.intercept(base/'stat',lambda n:io.StringIO(stat(1,101)) if n==2 else None):
            self.incomplete([1],'start_ticks_changed')

    def test_changed_task_lifetime_is_incomplete(self):
        base=self.process(1)
        with self.intercept(base/'task/1/stat',lambda n:io.StringIO(stat(1,101)) if n==2 else None):
            self.incomplete([1],'task_identity')

    def test_missing_rss_is_never_substituted_with_zero(self):
        base=self.process(1);(base/'status').write_text('Pid: 1\nTgid: 1\nThreads: 1\n')
        row=self.incomplete([1],'missing_VmRSS')
        self.assertEqual(row['processes'],[])

    def test_malformed_status_fields_are_explicit(self):
        for field,value in [('Pid','2'),('Tgid','2'),('Threads','0'),
                ('Threads','-1'),('VmRSS','nan kB'),('VmRSS','8 MB'),
                ('VmRSS','-1 kB'),('VmRSS','1'*100+' kB')]:
            with self.subTest(field=field,value=value):
                base=self.process(1)
                fields=dict(Pid='1',Tgid='1',Threads='1',VmRSS='8 kB');fields[field]=value
                (base/'status').write_text(''.join(k+': '+v+'\n' for k,v in fields.items()))
                self.incomplete([1],'resource_observation_incomplete')

    def test_duplicate_status_key_is_incomplete(self):
        base=self.process(1)
        with (base/'status').open('a') as stream:stream.write('VmRSS: 8 kB\n')
        self.incomplete([1],'duplicate_or_malformed_field')

    def test_malformed_stat_and_identity_are_explicit(self):
        for content in ('broken',stat(2),stat(1,0),stat(1,-1)):
            with self.subTest(content=content):
                base=self.process(1);(base/'stat').write_text(content)
                self.incomplete([1],'resource_observation_incomplete')

    def test_malformed_child_is_incomplete(self):
        base=self.process(1);(base/'task/1/children').write_text('invalid')
        self.incomplete([1],'child_id')

    def test_empty_live_task_list_is_incomplete(self):
        base=self.process(1);shutil.rmtree(base/'task/1')
        self.incomplete([1],'empty_live_task_list')

    def test_directory_permission_error_is_incomplete(self):
        self.process(1)
        with patch.object(os,'scandir',side_effect=PermissionError('fake task access')):
            self.incomplete([1],'PermissionError')

    def test_sixty_four_processes_and_exact_sums_are_accepted(self):
        for pid in range(1,65):self.process(pid,rss=pid)
        row=self.snapshot(range(1,65))
        self.assertEqual((row['count'],row['threads'],row['observed_tasks']),(64,64,64))
        self.assertEqual(row['rss_bytes'],sum(range(1,65))*1024)

    def test_sixty_fifth_process_is_bounded_before_read(self):
        self.process(1,tasks={1:list(range(2,66))})
        self.incomplete([1],'process_bound')

    def test_five_hundred_twelve_observed_tasks_are_accepted(self):
        self.process(1,tasks={tid:[] for tid in range(1,513)})
        row=self.snapshot([1])
        self.assertEqual((row['threads'],row['observed_tasks']),(512,512))

    def test_five_hundred_thirteenth_task_is_bounded_before_read(self):
        self.process(1,tasks={tid:[] for tid in range(1,514)})
        self.incomplete([1],'task_bound')

    def test_reported_thread_sum_overage_is_incomplete(self):
        self.process(1,threads=513)
        self.incomplete([1],'thread_bound')

    def test_large_and_invalid_inputs_are_bounded(self):
        for seeds in ([],[0],[True],[-1],[2**40],list(range(1,66))):
            with self.subTest(seeds=seeds):
                self.incomplete(seeds,'resource_observation_incomplete')
        base=self.process(1);(base/'task/1/children').write_text('2 '*65)
        self.incomplete([1],'children_bound')
        (base/'task/1/children').write_text('2'*16385)
        self.incomplete([1],'field_size_bound')

    def test_original_stat_status_reads_are_not_overwritten_or_renewed(self):
        self.process(1,rss=123,ticks=456)
        row=self.snapshot([1])
        self.assertEqual(row['processes'],[dict(pid=1,start_ticks=456,rss_bytes=123*1024,threads=1)])
        self.assertEqual(row['scope'],'bounded_all_task_children_sample_non_atomic')
        self.assertNotIn('observation_error',row)

    def test_task_exiting_before_identity_read_is_explicit_unknown(self):
        base=self.process(1,tasks={1:[],11:[]})
        def remove(_):shutil.rmtree(base/'task/11')
        with self.intercept(base/'task/11/stat',remove):row=self.snapshot([1])
        self.assertEqual(row['rss_bytes'],8192)
        self.assertIsNone(row['churn'][0]['task_start_ticks'])

    def test_process_exit_during_task_scan_is_not_mistaken_for_task_only_exit(self):
        base=self.process(1)
        def remove(_):shutil.rmtree(base)
        with self.intercept(base/'task/1/children',remove):row=self.snapshot([1])
        self.assertEqual(row['processes'],[])
        self.assertEqual(row['churn'][0]['kind'],'process_path_gone')

    def test_enoent_without_proved_directory_exit_is_incomplete(self):
        base=self.process(1)
        def missing(_):raise FileNotFoundError('fake unproved file loss')
        with self.intercept(base/'status',missing):
            self.incomplete([1],'missing_file_in_present_directory')

    def test_malformed_task_directory_is_incomplete(self):
        base=self.process(1);(base/'task/not-an-id').mkdir()
        self.incomplete([1],'task_id')

    def test_non_utf8_original_is_incomplete(self):
        base=self.process(1);(base/'status').write_bytes(b'\xff')
        self.incomplete([1],'UnicodeDecodeError')

    def test_changed_lifetime_preserves_both_witnesses(self):
        base=self.process(1)
        with self.intercept(base/'stat',lambda n:io.StringIO(stat(1,101)) if n==2 else None):
            row=self.incomplete([1],'start_ticks_changed')
        self.assertEqual(row['observation_error']['before_ticks'],100)
        self.assertEqual(row['observation_error']['after_ticks'],101)

    def test_error_receipt_is_bounded_and_partial_sums_are_exact(self):
        for pid in range(1,65):self.process(pid)
        (self.root/'1/status').unlink()
        row=self.incomplete(range(1,65),'missing_file_in_present_directory')
        self.assertEqual(row['count'],63)
        self.assertLess(len(json.dumps(row)),16384)

    def test_seed_iterator_and_oversized_status_have_finite_bounds(self):
        self.process(1)
        import itertools
        self.incomplete(itertools.repeat(1),'seed_bound')
        (self.root/'1/status').write_text('x'*65537)
        self.incomplete([1],'field_size_bound')

    def test_existing_g4_validator_keeps_six_gib_and_inclusive_caps(self):
        path=SOURCE.with_name('g4_runner.py')
        tree=ast.parse(path.read_text())
        node=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='validate_resource_sample')
        def need(value,message):
            if not value:raise ValueError(message)
        namespace=dict(pins=SimpleNamespace(need=need))
        exec(compile(ast.Module(body=[node],type_ignores=[]),str(path),'exec'),namespace)
        validate=namespace['validate_resource_sample']
        limits=dict(max_processes=64,max_threads=512,max_rss_bytes=6*1024**3,period_s=1)
        self.process(1,rss=6*1024**2,threads=512)
        row=self.snapshot([1])
        self.assertTrue(validate(row,limits))
        row['processes'][0]['rss_bytes']+=1;row['rss_bytes']+=1
        with self.assertRaisesRegex(ValueError,'declared_g4_resource_limit_exceeded'):
            validate(row,limits)

    def test_initial_zombie_or_dead_process_is_witnessed_churn(self):
        for state in ('Z','X','x'):
            with self.subTest(state=state):
                base=self.process(1)
                (base/'stat').write_text(stat(1,100).replace(') S ',') '+state+' '))
                (base/'status').write_text(f'Pid: 1\nTgid: 1\nState: {state}\nThreads: 1\n')
                row=self.snapshot([1])
                self.assertEqual(row['processes'],[])
                self.assertEqual(row['churn'][0]['kind'],'process_state_exited')
                self.assertEqual(row['churn'][0]['state'],state)
                self.assertEqual(row['churn'][0]['start_ticks'],100)

    def test_live_to_zombie_without_rss_uses_same_lifetime_state_witness(self):
        base=self.process(1)
        (base/'status').write_text('Pid: 1\nTgid: 1\nState: Z (zombie)\nThreads: 1\n')
        with self.intercept(base/'stat',lambda n:io.StringIO(stat(1,100).replace(') S ',') Z ')) if n==2 else None):
            row=self.snapshot([1])
        self.assertEqual(row['processes'],[])
        self.assertEqual(row['churn'][0]['stage'],'status')
        self.assertEqual(row['churn'][0]['state'],'Z')

    def test_status_exit_claim_without_stat_exit_witness_is_incomplete(self):
        base=self.process(1)
        (base/'status').write_text('Pid: 1\nTgid: 1\nState: Z (zombie)\nThreads: 1\n')
        self.incomplete([1],'unproved_exit')

    def test_reused_pid_cannot_borrow_zombie_exit_state(self):
        base=self.process(1)
        (base/'status').write_text('Pid: 1\nTgid: 1\nState: Z\nThreads: 1\n')
        with self.intercept(base/'stat',lambda n:io.StringIO(stat(1,101).replace(') S ',') Z ')) if n==2 else None):
            self.incomplete([1],'start_ticks_changed')

    def test_zombie_task_preserves_parent_measured_memory(self):
        base=self.process(1,tasks={1:[],11:[]})
        (base/'task/11/stat').write_text(stat(11,1100).replace(') S ',') Z '))
        (base/'task/11/children').unlink()
        row=self.snapshot([1])
        self.assertEqual((row['threads'],row['rss_bytes']),(2,8192))
        self.assertEqual(row['churn'][0]['kind'],'task_state_exited')
        self.assertEqual(row['churn'][0]['task_start_ticks'],1100)

    def test_exit_at_final_process_witness_is_churn(self):
        base=self.process(1)
        with self.intercept(base/'stat',lambda n:io.StringIO(stat(1,100).replace(') S ',') X ')) if n==2 else None):
            row=self.snapshot([1])
        self.assertEqual(row['processes'],[])
        self.assertEqual(row['churn'][0]['stage'],'process_close')

    def test_zombie_leader_with_other_group_threads_is_not_a_proved_process_exit(self):
        base=self.process(1,tasks={1:[],11:[]})
        (base/'stat').write_text(stat(1,100,threads=2).replace(') S ',') Z '))
        (base/'status').write_text('Pid: 1\nTgid: 1\nState: Z\nThreads: 2\n')
        self.incomplete([1],'unproved_exit')



if __name__=='__main__':unittest.main()
