from pathlib import Path
import json,sys
sys.path.insert(0,str(Path(__file__).resolve().parent))
from g1_bind_current import exact_files,hashes,pin
from g1_coverage import pointer

def test_reuse_requires_every_original_byte_and_no_missing_leaf(tmp_path):
 p=tmp_path/'original';p.write_bytes(b'original identity');ref=pin(p,'/checks/x')
 assert exact_files({str(p):ref['sha256']})
 p.write_bytes(b'forged identity');assert not exact_files({str(p):ref['sha256']})
 p.unlink();assert not exact_files({str(p):ref['sha256']})
 assert not exact_files({})
def test_nested_component_booleans_are_distinct_from_verdicts():
 d={'components':{'native':{'verdict':'Pass','checks':{'ack_loss':False}}}}
 assert pointer(d,'/components/native/checks/ack_loss') is False
 import pytest
 with pytest.raises(ValueError,match='scalar_boolean_check_pointer_required'):pointer(d,'/components/native/verdict')
def test_evidence_pointer_escaping_is_exact():
 assert pointer({'checks':{'arm/left~original':False}},'/checks/arm~1left~0original') is False
