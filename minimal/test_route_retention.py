"""Offline quota, preflight and complete-original controls; no services."""
import json,tempfile,unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import route_qualification as route
import route_endurance as pins
from teleop_v2.stream_recording import _SegmentSink,read_records
from teleop_v2.journal_archive import Segments,read_rows
import zlib

class RouteRetention(unittest.TestCase):
 def test_exact_existing_profile_and_storage_cap(self):
  p=pins.moving_retention();self.assertEqual((p['originals_quota_bytes'],p['journals_quota_bytes']),(256*1024**2,128*1024**2))
  self.assertEqual(route.ROUTE_RETAINED_CAP_BYTES,(256+128+257+257+16)*1024**2)
  with tempfile.TemporaryDirectory() as d:
   file=Path(d)/'retention.json';file.write_text(json.dumps(p));sha=pins.digest(file)
   self.assertEqual(pins.load_moving_retention(file,sha,session_seconds=240),p)
   with self.assertRaisesRegex(ValueError,'240'):pins.load_moving_retention(file,sha,session_seconds=110)
   p['originals_quota_bytes']=128*1024**2;file.write_text(json.dumps(p))
   with self.assertRaisesRegex(ValueError,'declaration'):pins.load_moving_retention(file,pins.digest(file),session_seconds=240)
 def test_preflight_includes_reserve_full_declaration_proxy_and_safety(self):
  need=pins.RESERVE_BYTES+route.ROUTE_RETAINED_CAP_BYTES+16*1024**2
  with tempfile.TemporaryDirectory() as d:
   with patch.object(pins.shutil,'disk_usage',return_value=SimpleNamespace(free=need-1)):
    with self.assertRaisesRegex(ValueError,'8 GiB'):pins.storage_preflight(d,route.ROUTE_RETAINED_CAP_BYTES)
   with patch.object(pins.shutil,'disk_usage',return_value=SimpleNamespace(free=need)):
    self.assertEqual(pins.storage_preflight(d,route.ROUTE_RETAINED_CAP_BYTES)['retained_additional_bytes'],route.ROUTE_RETAINED_CAP_BYTES)
 def test_journal_overflow_and_incomplete_receipt_fail(self):
  with tempfile.TemporaryDirectory() as d:
   archive=Segments(d,quota=1,segment_bytes=1024,min_free=0)
   with self.assertRaisesRegex(RuntimeError,'journal_storage_exhausted'):archive.write(1,1,b'payload',zlib.crc32(b'payload'))
   with self.assertRaisesRegex(ValueError,'incomplete_streamed_journal'):list(read_rows({'schema':'streamed-original-journal-v1','complete':False},d))
 def test_writer_overflow_and_truncated_readback_fail(self):
  with tempfile.TemporaryDirectory() as d:
   sink=_SegmentSink(d,0,'raw')
   try:
    with self.assertRaisesRegex(RuntimeError,'diagnostic_storage_exhausted'):sink.write_block(b'xx',1,0)
   finally:sink.stream.close()
   Path(d,'000000.tv2r').write_bytes(b'TV2R')
   with self.assertRaisesRegex(ValueError,'truncated'):list(read_records(d))

if __name__=='__main__':unittest.main()
