"""Adversarial numerical-brake reader checks using preserved actual MuJoCo rows."""
from pathlib import Path
import sys,gzip,json,copy
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parent))
from fault_probes import read_brake_intervals

def fixture():
    with gzip.open(Path(__file__).with_name("fault_fixtures")/"moving-stop-v1.json.gz","rt") as f:return json.load(f)

@pytest.mark.parametrize("side",["left","right"])
def test_original_numerical_stop_readback(side):
    f=fixture();r=read_brake_intervals(f["rows"],trigger_ns=f["trigger_source_ns"],side=side)
    assert 0<r["max_travel_rad"]<.10 and r["rest_wall_ns"]>=100_000_000

@pytest.mark.parametrize("corruption",["missing","duplicate","pursuit","nonfinite","velocity","acceleration","effort","tracking","travel","rest"])
def test_brake_reader_rejects_corrupted_actual_originals(corruption):
    f=fixture();rows=copy.deepcopy(f["rows"]);trigger=f["trigger_source_ns"]
    selected=[i for i,r in enumerate(rows) if r["before_ns"]>=trigger];index=selected[5]
    if corruption=="missing":rows=[]
    elif corruption=="duplicate":rows.insert(index,copy.deepcopy(rows[index]))
    elif corruption=="pursuit":rows[index]["authority"]["left"]["mode"]="pursuit"
    elif corruption=="nonfinite":rows[index]["q"][0]=float("nan")
    elif corruption=="velocity":rows[index]["v"][0]=1.21
    elif corruption=="acceleration":rows[index]["a"][0]=12.1
    elif corruption=="effort":rows[index]["effort"][0]=101.
    elif corruption=="tracking":rows[index]["q"][0]=rows[index]["reference_q"][0]+.003
    elif corruption=="travel":
        for key in ("q","reference_q"):rows[index][key][0]+=.11
    else:
        for i in selected:rows[i]["reference_v"][0]=.001
    with pytest.raises(ValueError):read_brake_intervals(rows,trigger_ns=trigger)
