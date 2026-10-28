"""A finite CPU credit absorbs rare collection, never sustained overload."""
import copy
import pytest
from teleop_v2.owner_pacing import OwnerPacer, validate
from teleop_v2.model import PROJECT, SimulationProfile


def pacer():
    return OwnerPacer(40_000_000, 50_000_000, burst_cpu_ns=5_000_000)


def test_exact_v301_collection_cycle_keeps_hard50ms_without_forgiving_v294():
    old = OwnerPacer(40_000_000, 50_000_000)
    assert old.complete(0,48_785_790,46_755_271)['capacity_exceeded']
    p=pacer();row=p.complete(0,48_785_790,46_755_271)
    assert row['next_start_ns']==48_785_790
    assert not row['capacity_exceeded']
    assert row['work_ns']==48_785_790 and row['thread_cpu_ns']==46_755_271
    assert pacer().complete(0,53_820_877,51_819_287)['capacity_exceeded']


@pytest.mark.parametrize('cpu,wall', [(48_000_000,48_000_000),(50_000_000,50_000_000)])
def test_burst_credit_cannot_make_sustained_overload_admissible(cpu,wall):
    p=pacer();now=0;rows=[]
    for _ in range(10):
        row=p.complete(now,now+wall,cpu);rows.append(row);now=row['next_start_ns']
    assert not rows[0]['capacity_exceeded']
    assert any(r['capacity_exceeded'] for r in rows[1:])


def test_integer_reserve_inequality_and_no_catchup_over_long_adversarial_schedule():
    p=pacer();now=used=0
    for i in range(1000):
        cpu=(18_000_001,36_000_003,47_000_007,25_000_011)[i%4]
        wall=cpu+100_000
        row=p.complete(now,now+wall,cpu);used+=cpu
        assert row['next_start_ns']>=max(now+40_000_000,now+wall)
        now=row['next_start_ns']
        assert used*1_000_000<=900_000*now+5_000_000*1_000_000
        assert not row['capacity_exceeded']


def test_rest_replenishes_only_the_fixed_credit_and_exact_ceiling_still_binds():
    p=pacer();a=p.complete(0,50_000_000,50_000_000)
    assert not a['capacity_exceeded']
    b=p.complete(10_000_000_000,10_050_000_000,50_000_000)
    assert not b['capacity_exceeded']
    assert b['cpu_credit_after_work_units']==0
    assert pacer().complete(0,50_000_001,50_000_001)['capacity_exceeded']


def test_new_policy_is_explicit_and_old_policy_cannot_silently_get_burst():
    old=copy.deepcopy(SimulationProfile.load(PROJECT/'profiles/normal-teleop-zed-floor-hb50-paced-prospective.json').raw)
    old['owner_cpu_burst_ns']=5_000_000
    with pytest.raises(ValueError,match='explicit_owner_cpu_reserve_policy'):
        validate(old)
    new=dict(old,owner_pacing_policy='cpu_reserve_burst_without_catchup_v2',executor_period_s=.04)
    assert validate(new)
    for changes in ({'owner_cpu_limit_ppm':950_000},{'owner_cpu_burst_ns':True},
                    {'owner_cpu_burst_ns':5_000_001},{'executor_period_s':.03},
                    {'owner_ipc_policy':None}):
        with pytest.raises(ValueError,match='explicit_owner_cpu_reserve_policy'):
            validate(dict(new,**changes))


def test_new_state_cannot_accept_overlapping_cycles():
    p=pacer();p.complete(100,1_000_100,500_000)
    with pytest.raises(ValueError,match='monotonic_owner_cycle'):
        p.complete(1_000_099,2_000_000,500_000)
