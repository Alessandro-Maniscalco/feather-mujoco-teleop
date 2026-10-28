import sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
from test_read_g4_campaign import OriginalDrawTests

class StageReaderCompatibility(unittest.TestCase):
 def test_optional_detail_does_not_modify_original_gap_or_gates(self):
  results=[]
  for detail in (False,True):
   b=OriginalDrawTests().browser();o=b.start_ns
   for frame,offset in ((1,10_000_000),(2,400_000_000)):
    key=("frame",frame,"profile");b.capture_ring[key]={};draw=dict(finished_ns=o+offset,displayed=True,reference=list(key))
    if detail: draw["render_stages"]={"schema":"g4-render-stages-v1","status":"observed","events":[{"stage":"getError","begin_ns":str(o),"end_ns":str(o+1)}]}
    b._draw(draw)
   results.append((b.full_draw_count,b.full_gap_max,b.last_draw_ns,b.checks.copy(),list(b.parent.window(0).draw_times)))
  self.assertEqual(results[0],results[1]);self.assertEqual(results[0][1],390_000_000)
if __name__=="__main__":unittest.main()
