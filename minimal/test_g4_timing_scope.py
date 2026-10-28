"""Prospective G4 timing scope: legacy fail-closed, global p99 and local ceilings."""
from types import SimpleNamespace
import pytest
import g4_campaign as course
import read_g4_campaign as reader
from test_g4_campaign import motif

LIMITS=dict(period_ns=40_000_000,work_ns=100_000_000,p99_ns=50_000_000,start_gap_ns=100_000_000)

def window(scope,work=51_000_000,gap=60_000_000):
 w=reader.WindowState(0,0,{'left':.3,'right':.3},LIMITS,scope)
 w.owner_cycles=1;w.collision_cycles=1;w.add_timing(work,gap)
 return w.finalize({'left':0,'right':0})

def test_new_course_explicitly_selects_global_scope_and_absent_is_legacy():
 c=course.build_course(motif(),motif_ref={'path':'/sealed/motif.json','sha256':'a'*64})
 assert c['timing_scope']==course.FULL_SUPPORTED_P99 and course.validate_course(c)
 c.pop('timing_scope');assert course.validate_course(c)
 assert course.timing_scope(c)==course.LEGACY_WINDOW_P99

@pytest.mark.parametrize('value',[None,'legacy_window_p99_v1','global','',False,1,{},[]])
def test_unrecognized_or_malformed_explicit_policy_fails(value):
 c=course.build_course(motif(),motif_ref={'path':'/sealed/motif.json','sha256':'a'*64})
 c['timing_scope']=value
 with pytest.raises(ValueError,match='unknown_g4_timing_scope'):course.validate_course(c)

def test_only_new_scope_reports_local_exceedance_without_waiving_maxima():
 new=window(course.FULL_SUPPORTED_P99);old=window(course.LEGACY_WINDOW_P99)
 assert new['supported_work_p99_ns']==old['supported_work_p99_ns']==51_000_000
 assert new['supported_work_p99_within_limit'] is False
 assert 'supported_work_p99_50ms' not in new['checks']
 assert old['checks']['supported_work_p99_50ms'] is False
 assert new['checks']['supported_work_max100ms'] and new['checks']['supported_start_spacing100ms']
 for args,key in [((100_000_001,60_000_000),'supported_work_max100ms'),((49_000_000,100_000_001),'supported_start_spacing100ms')]:
  assert window(course.FULL_SUPPORTED_P99,*args)['checks'][key] is False

def test_new_scope_local_p99_excludes_passive_but_maxima_do_not():
 w=reader.WindowState(0,0,{'left':.3,'right':.3},LIMITS,course.FULL_SUPPORTED_P99)
 w.owner_cycles=1;w.collision_cycles=1;w.add_timing(49_000_000,40_000_000,True);w.add_timing(99_000_000,40_000_000,False)
 r=w.finalize({'left':0,'right':0})
 assert r['supported_work_p99_ns']==49_000_000 and r['supported_work_p99_within_limit']
 assert r['supported_work_max_ns']==99_000_000 and r['checks']['supported_work_max100ms']

class Parent:
 online=None
 timing_limits=LIMITS
 def __init__(self):self.seen=[]
 def add_cycle_timing(self,*args):self.seen.append(args)

def audit_original_cycles(durations,supported):
 """Real TimingAudit with valid finite no-catchup/credit-bound originals."""
 parent=Parent();audit=reader.TimingAudit(parent);tail=None
 for i,(duration,active) in enumerate(zip(durations,supported)):
  start=1_000_000_000+i*100_000_000;end=start+duration
  pacing=dict(started_ns=start,completed_ns=end,thread_cpu_ns=0,work_ns=duration,
   pacing_policy='cpu_reserve_burst_without_catchup_v2',cpu_burst_ns=5_000_000,
   cpu_credit_after_work_units=audit.CAP,reserve_wait_ns=0,next_start_ns=end,
   cpu_reserve_interval_ns=0,capacity_exceeded=False)
  row=dict(loop_started_ns=start,loop_completed_ns=end,thread_cpu_at_start_ns=0,
   thread_cpu_at_complete_ns=0,loop_thread_cpu_ns=0,loop_measured_thread_cpu_ns=0,
   carried_tail_cpu_ns=0,loop_start_gap_ns=None if i==0 else 100_000_000,
   pacing=pacing,previous_wait=tail)
  audit.push(row,None,active,not active,True)
  tail=dict(observed_ns=end,thread_cpu_ns=0,publication_tail_cpu_ns=0,
   cpu_credit_units=audit.CAP,next_start_ns=end,capacity_exceeded=False)
 return audit.finish(tail,dict(cycles=len(durations))),parent

def test_complete_original_supported_cycles_global_p99_still_gates():
 timing,parent=audit_original_cycles([55_000_000]*3+[99_000_000],[True]*3+[False])
 assert timing['supported_cycles']==3 and timing['supported_work_p99_ns']==55_000_000
 assert len(parent.seen)==4 and timing['passive_work_max_ns']==99_000_000
 assert not reader.selected_timing_accounting(timing,4,LIMITS)
 timing,parent=audit_original_cycles([49_000_000]*3+[99_000_000],[True]*3+[False])
 assert reader.selected_timing_accounting(timing,4,LIMITS)
 for field in ('passive_work_max_ns','passive_start_max_ns','supported_work_max_ns','supported_start_max_ns'):
  original=timing[field];timing[field]=100_000_001
  assert not reader.selected_timing_accounting(timing,4,LIMITS)
  timing[field]=original
 assert not reader.selected_timing_accounting(timing,5,LIMITS)  # incomplete owner accounting
 timing,_=audit_original_cycles([40_000_000]*3,[False]*3)
 assert not reader.selected_timing_accounting(timing,3,LIMITS)  # nonvacuous supported cycles


def online_close(report):
 """Use the real online close with non-timing fixtures declared satisfied."""
 timing_keys={'supported_work_p99_50ms','supported_work_max100ms','supported_start_spacing100ms'}
 report['checks']={key:(value if key in timing_keys else True) for key,value in report['checks'].items()}
 campaign=object.__new__(reader.CampaignReader)
 campaign.origin_ns=0;campaign.next_window_to_finalize=0;campaign.window_reports=[]
 campaign.windows={0:SimpleNamespace(finalize=lambda _:report)}
 campaign.global_low_run_max={'left':0,'right':0};campaign.online=object()
 campaign._flush_motion_intervals=lambda _:None
 campaign._finalize_windows(reader.WINDOW_NS+2_000_000_000)
 return campaign.window_reports

def test_online_window_closure_applies_new_scope_and_preserves_legacy_failure():
 assert online_close(window(course.FULL_SUPPORTED_P99))[0]['supported_work_p99_ns']==51_000_000
 with pytest.raises(ValueError,match='failed_online_motion_window:0'):
  online_close(window(course.LEGACY_WINDOW_P99))
 with pytest.raises(ValueError,match='failed_online_motion_window:0'):
  online_close(window(course.FULL_SUPPORTED_P99,100_000_001))
