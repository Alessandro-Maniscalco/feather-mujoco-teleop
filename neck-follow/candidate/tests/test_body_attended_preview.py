"""Explicit unqualified preview cannot inherit an unbounded finite-test route."""
import json,subprocess,sys
from pathlib import Path
from types import SimpleNamespace
import pytest
from teleop_v2.model import PROJECT
sys.path.insert(0,str(PROJECT.parents[1]/'operator-app'))
import body_entry

TOKEN='a'*32
UNIT='teleop-v2-owner-'+TOKEN+'.service'
PARENT='teleop-v2-operator-parent-'+'b'*32+'.service'

@pytest.fixture
def preview(tmp_path,monkeypatch):
    scope=SimpleNamespace(output=tmp_path,token=TOKEN)
    receipt=dict(scope_id=TOKEN,unit=UNIT,parent_unit=PARENT,lifetime_policy='operator_parent_bound_v1')
    (tmp_path/'service-command.json').write_text(json.dumps(receipt))
    properties=dict(BindsTo=PARENT,PartOf=PARENT,RuntimeMaxUSec='infinity')
    def manager(command,**kwargs):
        assert command[:4]==['systemctl','--user','show',UNIT]
        return SimpleNamespace(stdout='\n'.join(k+'='+v for k,v in properties.items()))
    monkeypatch.setattr(body_entry.subprocess,'run',manager)
    return scope,receipt,properties

def test_explicit_parent_preview_keeps_unqualified_identity(preview):
    scope,_,_=preview
    assert body_entry.validate_launch_mode(Path('body.json'),None,True,scope)=='unqualified_attended_body_preview'

@pytest.mark.parametrize('field,value',[
    ('scope_id','c'*32),('unit','other.service'),('parent_unit','teleop-quest-ready.service'),
    ('parent_unit',None),('lifetime_policy','finite_test')])
def test_preview_requires_exact_non_autostart_parent_receipt(preview,field,value):
    scope,receipt,_=preview;receipt[field]=value
    (scope.output/'service-command.json').write_text(json.dumps(receipt))
    with pytest.raises(ValueError,match='parent_receipt'):
        body_entry.validate_launch_mode(Path('body.json'),None,True,scope)

@pytest.mark.parametrize('field,value',[('BindsTo',''),('PartOf','other.service'),('RuntimeMaxUSec','145000000')])
def test_receipt_cannot_replace_actual_manager_binding(preview,field,value):
    scope,_,properties=preview;properties[field]=value
    with pytest.raises(ValueError,match='parent_binding'):
        body_entry.validate_launch_mode(Path('body.json'),None,True,scope)

@pytest.mark.parametrize('configuration,seconds,flag,expected',[
    ('body.json',145,False,'finite_qualification'),
    (None,None,False,'operator_parent'),(None,10,False,'finite_qualification')])
def test_previous_modes_stay_explicit(configuration,seconds,flag,expected):
    assert body_entry.validate_launch_mode(configuration,seconds,flag,None)==expected

@pytest.mark.parametrize('configuration,seconds,flag',[
    ('body.json',None,False),('body.json',146,False),('body.json',True,False),
    (None,None,True),('body.json',145,True),('body.json',None,True),('body.json',None,1)])
def test_implicit_unbounded_or_conflicting_mode_refuses(configuration,seconds,flag):
    with pytest.raises(ValueError):body_entry.validate_launch_mode(configuration,seconds,flag,None)
