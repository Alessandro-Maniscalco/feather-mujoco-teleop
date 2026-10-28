"""Offline checks for original startup endpoints and single-course identity binding."""
from pathlib import Path
import json,sys,unittest
sys.path.insert(0, str(Path(__file__).resolve().parent))
from rhoda_readback import startup_identity_checks

def bootstrap(session='session-1'):
    return {'raw_utf8':json.dumps({'bootstrap':{'stamp':{'session_epoch':session}}})}

class StartupIdentity(unittest.TestCase):
    def setUp(self):
        self.owner={'at_ns':10};self.ready={'original_ns':20};self.bootstrap=bootstrap();self.samples=[{'session':'session-1'},{'session':'session-1'}]
    def check(self):return startup_identity_checks(self.samples,self.owner,self.ready,self.bootstrap)
    def test_original_endpoints_and_all_samples(self):
        checks,detail=self.check();self.assertTrue(all(checks.values()));self.assertEqual(detail['elapsed_ns'],10);self.assertEqual(detail['physics_samples'],2)
    def test_owner_ready_is_reported_without_claiming_display_startup(self):
        for delta,expected in ((0,True),(20_000_000_000,True),(-1,False),(20_000_000_001,False)):
            with self.subTest(delta=delta):
                self.ready['original_ns']=10+delta;checks,detail=self.check();self.assertTrue(checks['physics_session_matches_bootstrap']);self.assertIs(detail['owner_ready_within20s'],expected)
    def test_mixed_or_wrong_physics_session_fails(self):
        self.samples[-1]['session']='retired';self.assertFalse(self.check()[0]['physics_session_matches_bootstrap'])
        self.bootstrap=bootstrap('retired');self.assertFalse(self.check()[0]['physics_session_matches_bootstrap'])
    def test_missing_and_malformed_evidence_is_not_success(self):
        self.samples=[]
        with self.assertRaisesRegex(ValueError,'nonempty_original_bootstrap_and_physics_session_required'):self.check()
        self.samples=[{'session':'session-1'}];self.bootstrap=bootstrap('')
        with self.assertRaisesRegex(ValueError,'nonempty_original_bootstrap_and_physics_session_required'):self.check()
        self.bootstrap=bootstrap();self.ready['original_ns']=True
        with self.assertRaisesRegex(ValueError,'integer_original_owner_ready_timestamps_required'):self.check()
        self.ready['original_ns']=20;self.bootstrap={'raw_utf8':'x'*65537}
        with self.assertRaisesRegex(ValueError,'bounded_original_bootstrap_required'):self.check()
        self.bootstrap={'raw_utf8':'{'}
        with self.assertRaises(json.JSONDecodeError):self.check()

if __name__=='__main__':unittest.main()
