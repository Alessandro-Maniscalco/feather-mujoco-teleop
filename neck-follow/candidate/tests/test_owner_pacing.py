import copy,json
import pytest
from teleop_v2.owner_pacing import OwnerPacer,validate
from teleop_v2.model import PROJECT,SimulationProfile

def test_normal_cycles_keep_30ms_and_busy_cycles_reserve_cpu_without_catchup():
    p=OwnerPacer(30_000_000,50_000_000)
    normal=p.complete(100_000_000,123_000_000,18_000_000)
    assert normal['next_start_ns']==130_000_000 and not normal['capacity_exceeded']
    busy=p.complete(130_000_000,166_000_000,36_000_000)
    assert busy['next_start_ns']==170_000_000 and busy['cpu_reserve_interval_ns']==40_000_000
    following=p.complete(170_000_000,193_000_000,18_000_000)
    assert following['next_start_ns']==200_000_000  # no old phase debt or fast replay

def test_non_cpu_wait_never_gets_hidden_or_added_as_cpu_work():
    p=OwnerPacer(30_000_000,50_000_000);v=p.complete(100,80_000_100,20_000_000)
    assert v['work_ns']==80_000_000 and v['thread_cpu_ns']==20_000_000
    assert v['next_start_ns']==80_000_100 and v['capacity_exceeded']

def test_cpu_that_cannot_fit_existing_50ms_gap_is_a_capacity_failure():
    p=OwnerPacer(30_000_000,50_000_000);assert not p.complete(0,45_000_000,45_000_000)['capacity_exceeded']
    assert p.complete(0,45_000_001,45_000_001)['capacity_exceeded']

def test_long_busy_schedule_uses_at_most_90_percent_and_preserves_every_work_measurement():
    p=OwnerPacer(30_000_000,50_000_000);now=used=0;measurements=[]
    for _ in range(200):
        v=p.complete(now,now+36_000_000,36_000_000);measurements.append(v['work_ns']);used+=v['thread_cpu_ns'];now=v['next_start_ns']
    assert used*10==now*9 and measurements==[36_000_000]*200
    assert all(x>30_000_000 for x in measurements)  # still FAIL the 30ms work target

def test_paced_profile_changes_only_explicit_pacing_configuration():
    old=SimulationProfile.load(PROJECT/'profiles/normal-teleop-zed-floor-hb50-shared-frames-prospective.json').raw
    new=SimulationProfile.load(PROJECT/'profiles/normal-teleop-zed-floor-hb50-paced-prospective.json').raw
    assert {k for k in old.keys()|new.keys()if old.get(k)!=new.get(k)}=={'identity','owner_pacing_policy','owner_cpu_limit_ppm'}
    assert validate(new)and not validate(old)

@pytest.mark.parametrize('changes',[{'owner_pacing_policy':None},{'owner_cpu_limit_ppm':True},{'owner_cpu_limit_ppm':950000},{'owner_ipc_policy':None}])
def test_implicit_or_inconsistent_policy_rejects_before_model_initialization(tmp_path,changes):
    raw=copy.deepcopy(SimulationProfile.load(PROJECT/'profiles/normal-teleop-zed-floor-hb50-paced-prospective.json').raw);raw.update(changes)
    p=tmp_path/'profile.json';p.write_text(json.dumps(raw))
    with pytest.raises(ValueError,match='explicit_owner_cpu_reserve_policy'):SimulationProfile.load(p)

@pytest.mark.parametrize('measurements',[(10,9,1),(0,10,-1),(0,10,True)])
def test_bad_cycle_measurements_never_create_a_schedule(measurements):
    with pytest.raises(ValueError,match='monotonic_owner_cycle'):OwnerPacer(30,50).complete(*measurements)
