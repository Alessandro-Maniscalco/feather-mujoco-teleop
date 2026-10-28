"""Corruption controls on retained actual timing originals; no timing claims."""
from pathlib import Path
import copy,gzip,json,unittest
import timing_record as t
class TimingTests(unittest.TestCase):
    def setUp(self):
        with gzip.open(Path(__file__).parent/'fault_fixtures/timing_pacing_original_v1.json.gz','rt')as f:self.fixture=json.load(f)
    def audit(self):return t.audit_pacing(self.fixture['rows'],self.fixture['final_tail'])['original_integer_accounting']
    def test_original_actual_accounting(self):self.assertTrue(self.audit())
    def test_hidden_cpu_carry_fails(self):
        self.fixture['rows'][1]['carried_tail_cpu_ns']+=1;self.assertFalse(self.audit())
    def test_forged_finite_credit_fails(self):
        self.fixture['rows'][1]['pacing']['cpu_credit_after_work_units']+=1;self.assertFalse(self.audit())
    def test_catch_up_fails(self):
        self.fixture['rows'][1]['loop_started_ns']=self.fixture['rows'][1]['previous_wait']['next_start_ns']-1;self.assertFalse(self.audit())
    def test_unaccounted_publication_cpu_fails(self):
        self.fixture['final_tail']['publication_tail_cpu_ns']+=1;self.assertFalse(self.audit())
    def test_wrong_original_thread_counter_fails(self):
        self.fixture['rows'][1]['thread_cpu_at_complete_ns']+=1;self.assertFalse(self.audit())
if __name__=='__main__':unittest.main()
