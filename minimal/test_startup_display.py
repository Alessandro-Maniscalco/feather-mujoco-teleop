"""Synthetic offline boundary and failure controls for launch/display readback."""
import json,os,tempfile,unittest
from types import SimpleNamespace
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch
import startup_display as s
import route_qualification as r

class DisplayStartup(unittest.TestCase):
 def setUp(self):
  self.token='a'*32;self.origin={'schema':'minimal-owner-launch-witness-v1','clock_domain':'host-monotonic','host_boot_id':'boot','runner_started_ns':10,'started_ns':20,'source_before_sha256':'source'}
  self.owner={'at_ns':30,'scope_id':self.token,'owner_pid':99};self.ready={'original_ns':40};self.service={'scope_id':self.token,'unit':'teleop-v2-owner-'+self.token+'.service'}
 def test_exact_inclusive_20s_and_order(self):
  self.assertTrue(s.display_bounds(100,200,20_000_000_100));self.assertFalse(s.display_bounds(100,200,20_000_000_101))
  with self.assertRaisesRegex(ValueError,'launch_display_order'):s.display_bounds(100,99,200)
 def test_live_original_witness_binding_and_corruption(self):
  s.check_launch(self.origin,self.owner,self.service,self.ready,'source',boot_id='boot')
  for key,value in [('host_boot_id','other'),('source_before_sha256','wrong'),('runner_started_ns',21),('started_ns',31)]:
   with self.subTest(key=key):
    old=self.origin[key];self.origin[key]=value
    with self.assertRaises(ValueError):s.check_launch(self.origin,self.owner,self.service,self.ready,'source',boot_id='boot')
    self.origin[key]=old
 def test_historical_replay_uses_retained_runner_identity(self):
  old={'clock_domain':'host-monotonic','host_boot_id':'boot','started_ns':10,'scope_id':self.token,'process':{'pid':99}}
  s.check_launch(old,self.owner,self.service,self.ready,'ignored',historical=True)
  old['process']['pid']=100
  with self.assertRaisesRegex(ValueError,'historical_runner_owner_identity'):s.check_launch(old,self.owner,self.service,self.ready,'ignored',historical=True)
 def test_duplicate_retry_keeps_original_identity_and_sequence(self):
  a=SimpleNamespace(action_id='a',sequence=1,source_time_ns=100);b=SimpleNamespace(action_id='b',sequence=2,source_time_ns=200)
  rows=[(100,1,None,a,None),(100,2,None,a,None),(200,3,None,b,None)]
  s.check_presentation_history(rows)
  changed=SimpleNamespace(action_id='a',sequence=1,source_time_ns=101)
  with self.assertRaisesRegex(ValueError,'presentation_action_identity_conflict'):s.check_presentation_history(rows+[(101,4,None,changed,None)])
  with self.assertRaisesRegex(ValueError,'presentation_action_sequence_loss'):s.check_presentation_history(rows[:2]+[(200,3,None,SimpleNamespace(action_id='c',sequence=3),None)])
 def test_only_exact_unoffered_original_can_account_for_a_sequence_gap(self):
  a=SimpleNamespace(action_id='a',sequence=1,source_time_ns=100);b=SimpleNamespace(action_id='b',sequence=2,source_time_ns=200);c=SimpleNamespace(action_id='c',sequence=3,source_time_ns=300)
  actions=[(100,1,None,a,None),(300,2,None,c,None)]
  s.check_presentation_history(actions,[b])
  for bad in ([a],[b,b],[SimpleNamespace(action_id='c',sequence=2,source_time_ns=200)]):
   with self.subTest(bad=bad),self.assertRaisesRegex(ValueError,'presentation_refusal_conflict'):s.check_presentation_history(actions,bad)
 def test_browser_history_loss_is_incomplete(self):
  row={'frameHistory':{'dropped':0},'frameRequests':{'dropped':0},'http':{'counts':{'historyDropped':0}},'clocks':{'dropped':0},'sessions':{'eventsDropped':0}}
  s.check_browser_loss(row);row['frameHistory']['dropped']=1
  with self.assertRaisesRegex(ValueError,'browser_history_loss'):s.check_browser_loss(row)
 def test_corrupt_receipt_is_incomplete(self):
  with tempfile.TemporaryDirectory() as d:
   root=Path(d);runtime=root/'runtime';(runtime/'originals').mkdir(parents=True);(runtime/'journal-archive').mkdir();(root/'browser').mkdir()
   for p in (root/'source-before.json',root/'bootstrap-original.json',root/'browser/browser-originals.jsonl.gz',root/'browser/browser-result.json',runtime/'owner-start.json',runtime/'ready.json',runtime/'service-command.json',runtime/'preview-result.json',runtime/'originals/producer-result.json',runtime/'originals/writer-result.json',runtime/'journal-archive/manifest.json'):p.write_text('{}')
   (root/'owner-launch.json').write_text('{')
   with self.assertRaises(json.JSONDecodeError):s.read_course(root)
 def test_unjoinable_originals_remain_incomplete(self):
  fixture=os.environ.get('TELEOP_HISTORICAL_COURSE')
  if not fixture:self.skipTest('set TELEOP_HISTORICAL_COURSE to the retained historical course')
  root=Path(fixture)
  original=s.decode_action
  def wrong_reference(raw):
   wire=original(raw)
   if wire.action_type!='presentation' or wire.presented_frame is None:return wire
   ref=wire.presented_frame.reference;return replace(wire,presented_frame=replace(wire.presented_frame,reference=replace(ref,frame_id=ref.frame_id+100000)))
  with patch.object(s,'decode_action',side_effect=wrong_reference):
   with self.assertRaisesRegex(ValueError,'no_complete_joinable_qualified_display_original'):s.read_course(root,historical=True)
 def test_missing_receipt_is_incomplete(self):
  with tempfile.TemporaryDirectory() as d:
   with self.assertRaises(FileNotFoundError):s.read_course(Path(d))
 def test_witness_create_once_and_interrupted_fsync_preserves_partial(self):
  with tempfile.TemporaryDirectory() as d:
   root=Path(d);(root/'source-before.json').write_text('{}')
   with patch.object(r.time,'monotonic_ns',return_value=20):
    row=r.write_owner_launch_witness(root,10,'boot',root);self.assertEqual(row['started_ns'],20)
   self.assertEqual(json.loads((root/'owner-launch.json').read_text()),row)
   with self.assertRaises(FileExistsError):r.write_owner_launch_witness(root,10,'boot',root)
  with tempfile.TemporaryDirectory() as d:
   root=Path(d);(root/'source-before.json').write_text('{}')
   with patch.object(r.os,'fsync',side_effect=OSError('injected interruption')):
    with self.assertRaisesRegex(OSError,'injected interruption'):r.write_owner_launch_witness(root,10,'boot',root)
   self.assertTrue((root/'owner-launch.json').exists())
   with self.assertRaises(FileExistsError):r.write_owner_launch_witness(root,10,'boot',root)

if __name__=='__main__':unittest.main()
