"""Compose exact original248 role/label rows, retaining every scalar obligation.

A checked component verdict alone cannot satisfy a scalar obligation. Every
binding names SHA-pinned JSON boolean check(s), applicable identity evidence,
and the exact current geometric replacement where approved. Missing stays open.
"""
from pathlib import Path
import argparse,hashlib,json

def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def pointer(d,p):
 if not p.startswith('/') or '/checks/' not in p:raise ValueError('scalar_boolean_check_pointer_required')
 for s in p[1:].split('/'):
  s=s.replace('~1','/').replace('~0','~');d=d[int(s)] if isinstance(d,list) else d[s]
 return d

def definitions(audit,applicability):
 a=json.loads(Path(audit).read_text());m=json.loads(Path(applicability).read_text());rows=a['rows']
 if len(rows)!=248 or len({r['role'] for r in rows.values()})!=23:raise ValueError('exact248rows23roles')
 mapped={(x['location'],x['check']):x for x in m['checks']}
 return {key:dict(role=r['role'],label=r['label'],template=r['template'],checks={c:mapped[('templates/'+r['template'],c)] for c in r['checks']}) for key,r in rows.items()}

def template(audit,applicability):
 rows=definitions(audit,applicability)
 return dict(schema='minimal-g1-248-bindings-v1',authority=dict(audit=dict(path=str(Path(audit).resolve()),sha256=sha(audit)),applicability=dict(path=str(Path(applicability).resolve()),sha256=sha(applicability))),identity={},rows={k:dict(checks={c:None for c in r['checks']},row_evidence=None) for k,r in rows.items()})

def compose(binding):
 authority=binding['authority']
 for value in authority.values():
  if sha(value['path'])!=value['sha256']:raise ValueError('changed_original_authority')
 expected=definitions(authority['audit']['path'],authority['applicability']['path']);provided=binding['rows']
 if set(provided)!=set(expected):raise ValueError('original_role_label_set_changed')
 result={};cache={};digests={};identity=binding.get('identity',{})
 def evidence(path):
  if path not in digests:digests[path]=sha(path)
  return digests[path]
 def document(path):
  if path not in cache:cache[path]=json.loads(Path(path).read_text())
  return cache[path]
 for key,row in expected.items():
  offered=provided[key]['checks']
  if set(offered)!=set(row['checks']):raise ValueError('original_scalar_check_set_changed:'+key)
  checks={}
  for check,app in row['checks'].items():
   b=offered[check];status='Incomplete';error=None
   try:
    if b is not None:
     if not identity or b.get('identity')!=identity:raise ValueError('exact_current_identity_required')
     approved=app['replacement']
     if b.get('replacement',[])!=approved:raise ValueError('approved_geometric_applicability_required')
     refs=b.get('references',[])
     if not refs:raise ValueError('original_scalar_evidence_required')
     values=[]
     for ref in refs:
      path=ref['path'];digest=evidence(path)
      if digest!=ref['sha256']:raise ValueError('evidence_hash_changed')
      if path not in cache:cache[path]=json.loads(Path(path).read_text())
      value=pointer(cache[path],ref['pointer'])
      if type(value) is not bool:raise ValueError('evidence_must_be_actual_boolean_check')
      values.append(value)
     # Identity is itself evidence, never just a label asserted by the composer.
     identity_refs=b.get('identity_references',[])
     if not identity_refs:raise ValueError('identity_evidence_required')
     for ref in identity_refs:
      if evidence(ref['path'])!=ref['sha256']:raise ValueError('identity_evidence_changed')
      if pointer(document(ref['path']),ref['pointer']) is not True:raise ValueError('identity_evidence_not_true')
     status='Pass' if all(values) else 'Fail'
   except (ValueError,KeyError,TypeError,IndexError,OSError) as e:error=str(e)
   checks[check]=dict(status=status,applicability=app['current_applicability'],replacement=app['replacement'],binding=b,error=error)
  statuses=[v['status'] for v in checks.values()]
  row_evidence=provided[key].get('row_evidence');row_status='Incomplete'
  if not statuses and row_evidence is not None:
   try:
    if not identity or row_evidence.get('identity')!=identity:raise ValueError('exact_current_identity_required')
    refs=row_evidence.get('references',[]);identity_refs=row_evidence.get('identity_references',[])
    if not refs or not identity_refs:raise ValueError('explicit_empty_template_episode_evidence_required')
    values=[]
    for ref in [*refs,*identity_refs]:
     if evidence(ref['path'])!=ref['sha256']:raise ValueError('episode_evidence_changed')
     v=pointer(document(ref['path']),ref['pointer'])
     if type(v) is not bool:raise ValueError('episode_boolean_check_required')
     values.append(v)
    row_status='Pass' if all(values) else 'Fail'
   except (ValueError,KeyError,TypeError,IndexError,OSError):row_status='Incomplete'
  result[key]=dict(role=row['role'],label=row['label'],status=row_status if not statuses else 'Fail' if 'Fail' in statuses else 'Incomplete' if 'Incomplete' in statuses else 'Pass',checks=checks,row_evidence=row_evidence)
 counts={s:sum(r['status']==s for r in result.values()) for s in ('Pass','Fail','Incomplete')}
 return dict(schema='minimal-g1-exact248-composition-v1',g1_admission=False,verdict='Fail' if counts['Fail'] else 'Incomplete' if counts['Incomplete'] else 'Pass exact composition; root admission separate',rows=result,counts=counts,role_count=23,row_count=248,scalar_count=sum(len(r['checks']) for r in result.values()),authority=authority,identity=identity,reader_sha256=sha(__file__))

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('command',choices=['template','compose']);p.add_argument('--audit',type=Path);p.add_argument('--applicability',type=Path);p.add_argument('--bindings',type=Path);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
 r=template(a.audit,a.applicability) if a.command=='template' else compose(json.loads(a.bindings.read_text()))
 with a.output.open('x') as f:json.dump(r,f,indent=2);f.write('\n')
 print(json.dumps({k:r.get(k) for k in ('verdict','counts','row_count','scalar_count')}))
 return 1 if a.command=='compose' and r['verdict'] in ('Fail','Incomplete') else 0
if __name__=='__main__':raise SystemExit(main())
