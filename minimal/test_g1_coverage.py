from pathlib import Path
import copy,json,sys
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parent))
from g1_coverage import compose,template,sha

@pytest.fixture
def binding(tmp_path):
 # Self-contained format fixture; no private output directory or live owner.
 rows={};checks=[]
 for i in range(248):
  count=11 if i<103 else 10;t='format'+str(count)
  rows['role'+str(i%23)+'/'+str(i)]=dict(role='role'+str(i%23),label=str(i),template=t,checks=['clause'+str(j) for j in range(count)])
 for n in (10,11):
  checks.extend(dict(location='templates/format'+str(n),check='clause'+str(j),current_applicability='retained format fixture',replacement=[]) for j in range(n))
 audit=tmp_path/'audit.json';app=tmp_path/'app.json'
 audit.write_text(json.dumps(dict(rows=rows)));app.write_text(json.dumps(dict(checks=checks)))
 return template(audit,app)

def offer(binding,tmp_path,value=True,pointer='/checks/actual'):
 key=next(iter(binding['rows']));check=next(iter(binding['rows'][key]['checks']))
 p=tmp_path/'evidence.json';p.write_text(json.dumps(dict(verdict='Pass',checks=dict(actual=value,identity=True))))
 binding['identity']={'configuration':'exact-test'}
 binding['rows'][key]['checks'][check]=dict(identity=binding['identity'],references=[dict(path=str(p),sha256=sha(p),pointer=pointer)],identity_references=[dict(path=str(p),sha256=sha(p),pointer='/checks/identity')],replacement=[])
 return key,check,p

def test_original248rows_and_all_scalar_clauses_retained(binding):
 r=compose(binding)
 assert (r['row_count'],r['role_count'],r['scalar_count'])==(248,23,2583)
 assert r['counts']==dict(Pass=0,Fail=0,Incomplete=248) and not r['g1_admission']
def test_explicit_false_cannot_be_hidden_by_pass_component_verdict(binding,tmp_path):
 k,c,p=offer(binding,tmp_path,False);assert compose(binding)['rows'][k]['checks'][c]['status']=='Fail'
 p.write_text('{}');assert compose(binding)['rows'][k]['checks'][c]['error']=='evidence_hash_changed'
def test_missing_original_row_or_scalar_rejected(binding):
 b=copy.deepcopy(binding);b['rows'].pop(next(iter(b['rows'])))
 with pytest.raises(ValueError,match='original_role_label_set_changed'):compose(b)
 k=next(iter(binding['rows']));binding['rows'][k]['checks'].pop(next(iter(binding['rows'][k]['checks'])))
 with pytest.raises(ValueError,match='original_scalar_check_set_changed'):compose(binding)
def test_component_verdict_is_not_scalar_boolean(binding,tmp_path):
 k,c,p=offer(binding,tmp_path,pointer='/verdict');assert compose(binding)['rows'][k]['checks'][c]['error']=='scalar_boolean_check_pointer_required'
@pytest.mark.parametrize('value',[1,'true',None,[],{}])
def test_truthy_nonboolean_never_passes(binding,tmp_path,value):
 k,c,p=offer(binding,tmp_path,value);assert compose(binding)['rows'][k]['checks'][c]['error']=='evidence_must_be_actual_boolean_check'
def test_identity_false_and_changed_authority_refused(binding,tmp_path):
 k,c,p=offer(binding,tmp_path);d=json.loads(p.read_text());d['checks']['identity']=False;p.write_text(json.dumps(d))
 for ref in binding['rows'][k]['checks'][c]['references']+binding['rows'][k]['checks'][c]['identity_references']:ref['sha256']=sha(p)
 assert compose(binding)['rows'][k]['checks'][c]['error']=='identity_evidence_not_true'
 Path(binding['authority']['audit']['path']).write_text('{}')
 with pytest.raises(ValueError,match='changed_original_authority'):compose(binding)
def test_empty_media_template_requires_nonvacuous_episode(binding,tmp_path):
 # Modify the immutable fixture authorities coherently; never admit vacuity.
 ap=Path(binding['authority']['audit']['path']);a=json.loads(ap.read_text());key=next(iter(a['rows']));a['rows'][key]['template']='empty';a['rows'][key]['checks']=[];ap.write_text(json.dumps(a))
 binding=template(ap,binding['authority']['applicability']['path']);assert compose(binding)['rows'][key]['status']=='Incomplete'
 p=tmp_path/'episode.json';p.write_text(json.dumps({'checks':{'decoded_moving_frames':False,'identity':True}}));binding['identity']={'source':'fixture'}
 ref=lambda q:dict(path=str(p),sha256=sha(p),pointer='/checks/'+q)
 binding['rows'][key]['row_evidence']=dict(identity=binding['identity'],references=[ref('decoded_moving_frames')],identity_references=[ref('identity')])
 assert compose(binding)['rows'][key]['status']=='Fail'
