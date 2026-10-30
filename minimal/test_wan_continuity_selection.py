"""Original-time WAN continuity allowance keeps independent eligibility/dip caps."""
import pytest
from rhoda_readback import continuity_fraction_for
from qualify_record import continuity

def fixture(n,bad):
 course={'samples':[{'time_s':i/60,'goals':{'left':{'position':[.2*i/60,0,0]}}} for i in range(1921)]}
 intervals=[dict(source_time_bounds_s=[1+i*.1,1+(i+1)*.1],wall_ns=100_000_000,measured_wall_speed_m_s=0 if i in bad else .2) for i in range(n)]
 return intervals,course

def test_selected_wan_allows_brief_ten_percent_while_local_still_rejects():
 intervals,course=fixture(20,{2,9})
 for profile,accepted in [('local-v1',False),('wan-mujoco-v1',True),('wan-mujoco-v2',True)]:
  result,_=continuity(intervals,course,'left',fraction_limit=continuity_fraction_for(profile))
  assert all(result['checks'].values()) is accepted
  assert result['longest_below20pct_ns']==100_000_000
 with pytest.raises(ValueError):continuity_fraction_for('unknown')

@pytest.mark.parametrize('n,bad,accepted',[(20,{2,7,12},True),(20,{2,7,12,17},False),(40,{2,3,4},False),(10,set(),False)])
def test_wan_fraction_boundary_does_not_exempt_long_dips_or_missing_eligibility(n,bad,accepted):
 intervals,course=fixture(n,bad)
 result,_=continuity(intervals,course,'left',fraction_limit=continuity_fraction_for('wan-mujoco-v1'))
 assert all(result['checks'].values()) is accepted

@pytest.mark.parametrize('profile,limit',[
 ('local-v1',.03),('wan-mujoco-v1',.15),('wan-mujoco-v2',.20)])
def test_each_explicit_profile_selects_its_own_fraction(profile,limit):
 assert continuity_fraction_for(profile)==limit


def test_wan_v2_twenty_percent_boundary_is_inclusive_but_one_ns_more_fails():
 intervals,course=fixture(20,{2,7,12,17})
 result,_=continuity(intervals,course,'left',fraction_limit=continuity_fraction_for('wan-mujoco-v2'))
 assert result['eligible_ns']==2_000_000_000
 assert result['below20pct_ns']==400_000_000
 assert result['checks']['low_speed_fraction_at_most20pct']
 assert all(result['checks'].values())
 intervals[2]['wall_ns']+=1
 intervals[0]['wall_ns']-=1
 result,_=continuity(intervals,course,'left',fraction_limit=continuity_fraction_for('wan-mujoco-v2'))
 assert result['eligible_ns']==2_000_000_000
 assert result['below20pct_ns']==400_000_001
 assert not result['checks']['low_speed_fraction_at_most20pct']
 for profile in ('local-v1','wan-mujoco-v1'):
  result,_=continuity(intervals,course,'left',fraction_limit=continuity_fraction_for(profile))
  assert not all(result['checks'].values())


def test_wan_v2_long_dip_limit_is_inclusive_and_independent_of_fraction():
 intervals,course=fixture(20,{2,3,4})
 intervals[4]['wall_ns']=50_000_000
 intervals[0]['wall_ns']=150_000_000
 result,_=continuity(intervals,course,'left',fraction_limit=continuity_fraction_for('wan-mujoco-v2'))
 assert result['longest_below20pct_ns']==250_000_000
 assert all(result['checks'].values())
 intervals[4]['wall_ns']+=1
 intervals[0]['wall_ns']-=1
 result,_=continuity(intervals,course,'left',fraction_limit=continuity_fraction_for('wan-mujoco-v2'))
 assert result['checks']['low_speed_fraction_at_most20pct']
 assert not result['checks']['low_speed_maximum250ms']


def test_wan_v2_requires_two_seconds_of_eligible_original_time():
 intervals,course=fixture(20,set())
 result,_=continuity(intervals,course,'left',fraction_limit=continuity_fraction_for('wan-mujoco-v2'))
 assert all(result['checks'].values())
 intervals[0]['wall_ns']-=1
 result,_=continuity(intervals,course,'left',fraction_limit=continuity_fraction_for('wan-mujoco-v2'))
 assert result['eligible_ns']==1_999_999_999
 assert not result['checks']['eligible_at_least2s']
 assert result['checks']['low_speed_fraction_at_most20pct']
