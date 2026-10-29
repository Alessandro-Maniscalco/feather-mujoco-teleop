"""Motion before native Stop must not be measured after braking has started."""
import numpy as np
from qualify_record import pre_stop_cycle_pair


def test_post_receipt_and_equal_timestamp_cycles_are_excluded():
    t=np.array([20,60,100,140],dtype=np.int64)*1_000_000
    finals=np.arange(4)
    assert pre_stop_cycle_pair(t,finals,95_000_000)==(0,1)
    assert pre_stop_cycle_pair(t,finals,100_000_000)==(0,1)
    # A later Python dispatch would have selected the already-braking row100.
    assert pre_stop_cycle_pair(t,finals,145_000_000)==(2,3)


def test_missing_or_duplicate_original_cycles_stay_unknown():
    assert pre_stop_cycle_pair(np.array([10]),np.array([0]),20) is None
    assert pre_stop_cycle_pair(np.array([10,10]),np.array([0,1]),20) is None
    assert pre_stop_cycle_pair(np.array([10,20]),np.array([0,1]),True) is None


def test_original_sample_age_is_bounded_without_refresh():
    t=np.array([0,40_000_000]);finals=np.arange(2)
    assert pre_stop_cycle_pair(t,finals,140_000_000)==(0,1)
    assert pre_stop_cycle_pair(t,finals,140_000_001) is None


def test_original_cycle_gap_is_bounded():
    finals=np.arange(2)
    assert pre_stop_cycle_pair(np.array([0,100_000_000]),finals,100_000_001)==(0,1)
    assert pre_stop_cycle_pair(np.array([0,100_000_001]),finals,100_000_002) is None
