import json,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
import g1_fault_readback as g

def test_head_reversal_does_not_substitute_for_both_clips(tmp_path,monkeypatch):
 browser=tmp_path/'browser';browser.mkdir();(browser/'browser-result.json').write_text(json.dumps(dict(scenario='head-saturation',commanded_motion_bound_s=6)));(browser/'browser-originals.jsonl.gz').write_bytes(b'fake pinned original')
 rows=[dict(kind='browser_snapshot',frameHistory=dict(dropped=0),http=dict(counts=dict(historyDropped=0)),clocks=dict(dropped=0),markers=[dict(name='head_saturation_start',original_ns=1),dict(name='b_pressed',original_ns=100)])]
 samples=[]
 for t,pitch,velocity in [(2,.1,.1),(3,.2,-.1)]:
  q=[0.]*20;v=q.copy();q[15]=pitch;v[15]=velocity;samples.append(dict(original_ns=t,body_measured=[q,v],body_reference=[q],flags=dict(stop_latched=True)))
 monkeypatch.setattr(g,'originals',lambda p:(samples,[],[],{}));monkeypatch.setattr(g,'read_browser',lambda p:rows);monkeypatch.setattr(g,'inverse_marker',lambda m:(int(m['original_ns']),int(m['original_ns'])));monkeypatch.setattr(g,'cleanup',lambda p:dict(verdict='Pass fixture'))
 r=g.read(tmp_path,browser,dict(head_pitch_limits_rad=[-1,1],head_clip_tolerance_rad=.01));c=r['components']['scoped_fault']['checks'];assert c['useful_measured_reversal_both_directions'] and not c['both_measured_clips_reached']
 r=g.read(tmp_path,browser);assert not r['components']['scoped_fault']['checks']['explicit_pinned_head_limits_and_tolerance']
