"""Fault-only flags forward exactly; invalid combinations never launch an owner."""
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import sys
import pytest
import attended,preview

def test_feedback_plan_reaches_both_finite_parents(tmp_path):
 a=SimpleNamespace(seconds=30,output=tmp_path/'out',record_qualification=True,course=tmp_path/'course',feedback_plan=tmp_path/'plan',feedback_plan_sha256='a'*64)
 for args in (attended.owner_arguments(a,Path('/candidate'),Path('/preview.py')),attended.parent_command(a,Path('/candidate'),Path('/preview.py'),'parent')):
  assert args[args.index('--feedback-plan')+1]==str(a.feedback_plan.resolve())
  assert args[args.index('--feedback-plan-sha256')+1]=='a'*64

@pytest.mark.parametrize('extras',[['--feedback-plan','/tmp/plan'],['--feedback-plan-sha256','a'*64],['--feedback-plan','/tmp/plan','--feedback-plan-sha256','a'*64]])
def test_invalid_fault_flags_reject_before_external_launch(tmp_path,extras):
 candidate=Path(__file__).resolve().parents[1]/'neck-follow/candidate'
 with patch.object(sys,'argv',['preview.py','--candidate',str(candidate),'--output',str(tmp_path/'out'),'--seconds','10',*extras]),patch.object(preview.subprocess,'run') as run:
  with pytest.raises(ValueError,match='feedback_fault_requires'):preview.main()
  assert not run.called
