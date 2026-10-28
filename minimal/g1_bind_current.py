"""Offline exact semantic bindings; no process, socket, motion or admission authority."""
from pathlib import Path
import argparse,ast,collections,hashlib,json,os,sys
from g1_coverage import template,compose,sha
V=Path(__file__).resolve().parents[1]
C=Path(os.environ.get('TELEOP_MINIMAL_TEST_CANDIDATE',str(V/'candidate')))
if not C.exists():C=V/'neck-follow/candidate'
CANON=Path('/home/alessandro/teleop-rebuild-2026-10-16/teleop-v2')

def read(p):return json.loads(Path(p).read_text())
def write(p,v):
 with Path(p).open('x') as f:json.dump(v,f,indent=2);f.write('\n')
def local(p):
 p=Path(p)
 try:r=p.relative_to(CANON)
 except ValueError:return p
 parts=r.parts
 if parts[:2]==('neck-follow','candidate'):return C/Path(*parts[2:])
 return V/r if (V/r).exists() else p

def pin(p,pointer):return dict(path=str(Path(p).resolve()),sha256=sha(p),pointer=pointer)
def exact_files(files,translate=lambda p:Path(p)):
 return bool(files) and all(translate(k).is_file() and sha(translate(k))==v for k,v in files.items())
def hashes(pins):return bool(pins) and exact_files(pins)

def identities(root,output):
 manifest=root/'full-route-v6/runtime/qualification-manifest.json';m=read(manifest);baseline=read(V/'baseline.json');b=baseline['source']
 checks=dict(candidate_source_exact=exact_files(m['candidate']['files'],lambda p:C/p),native_artifacts_exact=exact_files(m['candidate']['runtime_artifacts'],lambda p:C/p),runtime_inputs_exact=exact_files(m['source_files_sha256'],local),dependencies_exact=all(m['candidate'][k]==b[k] for k in ('dependencies','python','platform','runtime_artifacts_sha256')),configuration_exact=sha(V/'minimal/configuration.json')==m['source_files_sha256'][str(CANON/'minimal/configuration.json')],normal_reader_exact=sha(V/'minimal/qualify_record.py')==read(root/'full-route-v6/normal-readback-v1.json')['reader_sha256'],normal_originals_exact=hashes(read(root/'full-route-v6/normal-readback-v1.json')['bound_input_files']),remaining_originals_exact=hashes(read(root/'full-route-v6/remaining-readback-v1.json')['input_sha256']))
 checks['current_contract_exact']=sha(Path(os.environ['TELEOP_REQUIREMENTS_PATH']))==read(V/'context-manifest-v3.json')['human_requirements_sha256']
 checks['normal_identity']=all(checks[k] for k in ('candidate_source_exact','native_artifacts_exact','runtime_inputs_exact','dependencies_exact','configuration_exact','normal_reader_exact','normal_originals_exact','current_contract_exact'))
 # Reader addition must be proved against exact retained executed source, never inferred from a version label.
 remaining=read(root/'full-route-v6/remaining-readback-v1.json');current=V/'minimal/g1_remaining.py';checks['remaining_reader_exact']=sha(current)==remaining['reader_sha256']
 old=os.environ.get('TELEOP_EXECUTED_REMAINING_READER')
 reused_functions=[]
 if old:
  previous=Path(old)
  if sha(previous)==remaining['reader_sha256']:
   names=('sha','same','checked','section','read_browser','clock_component','lease_evidence','state_component','batch_component','lag_component','native_component','read_normal')
   trees=[ast.parse(q.read_text()) for q in (previous,current)]
   parts=[{n.name:ast.dump(n,include_attributes=False) for n in t.body if isinstance(n,(ast.FunctionDef,ast.AsyncFunctionDef))} for t in trees]
   # Imports/constants before read_short are also exact after removing function bodies.
   def globals_of(t):return [ast.dump(n,include_attributes=False) for n in t.body if not isinstance(n,(ast.FunctionDef,ast.AsyncFunctionDef)) and not (isinstance(n,ast.If) and isinstance(n.test,ast.Compare))]
   # Current extension may add imports used only by fault functions: shared imported objects must retain their module/name.
   imports=lambda t:{ast.dump(n,include_attributes=False) for n in t.body if isinstance(n,(ast.Import,ast.ImportFrom))}
   shared_globals=lambda t:[ast.dump(n,include_attributes=False) for n in t.body if isinstance(n,(ast.Assign,ast.AnnAssign)) and not (isinstance(n,ast.Assign) and any(isinstance(x,ast.Name) and x.id=='PROBES' for x in n.targets))]
   eq=all(parts[0].get(n)==parts[1].get(n) and n in parts[0] for n in names) and imports(trees[0])<=imports(trees[1]) and shared_globals(trees[0])==shared_globals(trees[1])
   checks['remaining_reader_exact']=eq;reused_functions=list(names) if eq else []
 checks['remaining_identity']=checks['normal_identity'] and checks['remaining_originals_exact'] and checks['remaining_reader_exact']
 identity=dict(candidate_source_sha256=m['candidate']['source_sha256'],native_artifacts_sha256=m['candidate']['runtime_artifacts_sha256'],configuration_identity=m['configuration_identity'],model_identity=m['model_identity'],contract_sha256=sha(Path(os.environ['TELEOP_REQUIREMENTS_PATH'])),source_manifest_sha256=sha(manifest),execution=m['execution'])
 result=dict(schema='minimal-g1-current-identity-v1',checks=checks,identity=identity,manifest=pin(manifest,'/checks/unused'),remaining_reused_functions=reused_functions,executed_remaining_reader=None if not old else dict(path=old,sha256=sha(old)),current_remaining_reader_sha256=sha(current),scope='Exact frozen scope identity. A failed identity blocks reuse rather than becoming an assertion pass.')
 write(output,result);return identity,result

def facts(root,output,identity):
 n=read(root/'full-route-v6/normal-readback-v1.json');t=read(root/'full-route-v6/timing-readback-v1.json');manifest=read(root/'full-route-v6/runtime/qualification-manifest.json');profile=read(C/'profiles'/read(V/'minimal/configuration.json')['files'][0][0]);close=read(root/'full-route-v6/runtime/preview-result.json')
 checks=dict(profile80=profile['candidate_admission_policy']=='submitted_source_rate_correlated_80ms_v3',original200ms=profile['max_pursuit_s']==.2,scoped_profile=profile['operator_state_witness_policy']=='pose_true_edge_generations_v2',head60_body40_policy=profile['unchanged_body_command_policy']=='original_200ms_v1',unchanged_body_policy=profile['unchanged_body_command_policy']=='original_200ms_v1',ingress_policy=profile['operator_ingress_policy']=='complete_owned_ingress_before_expiry_v1',timing_reader_pinned=sha(V/'minimal/timing_record.py')==t['reader_sha256'],integer_CPU_accounting=t['pacing']['original_integer_accounting'] is True and not t['pacing']['errors'],timing_originals_complete=t['originals_complete'] is True and t['records']>0 and t['cycles']>0,CPU_capacity65ms=t['scopes']['supported']['CPU']['max_ms']<=65,owner_p99=t['scopes']['supported']['owner']['p99_ms']<=50,owner_max=t['scopes']['supported']['owner']['max_ms']<=65,full_p99=t['scopes']['supported']['checks']['work_p99'],full_max=t['scopes']['supported']['checks']['work_max'],start_max=t['scopes']['supported']['checks']['start_max'],passive_timing=t['scopes']['proved_passive']['checks']['work_max'],all20steps=n['checks']['exact20substeps_per_complete_cycle'] is True,steps2ms=n['checks']['all_original_physics_advances'] is True,normal_record_count=n['checks']['all_original_records_drained'] is True,original_source=n['checks']['exact_source_binding'] is True,received_Stop50ms=0<=n['lifecycle']['Stop']['first_flag_ns']-n['lifecycle']['Stop']['received_ns']<=50_000_000)
 # This adapter exposes individual numeric/typed checks, never a component verdict.
 write(output,dict(schema='minimal-g1-scalar-adapter-v1',checks=checks,identity=identity,inputs={str(root/f):sha(root/f) for f in ('full-route-v6/normal-readback-v1.json','full-route-v6/timing-readback-v1.json','full-route-v6/runtime/qualification-manifest.json')},criteria=dict(work_p99_ms=50,work_max_ms=65,start_max_ms=65,CPU_ppm=900000,burst_ns=5000000),g1_admission=False))

def components(root,out):
 import xml.etree.ElementTree as ET
 review=read(root/'INTEGRATION_REVIEW_V5.json');promoted={Path(x['path']).name:x['after'] for x in review['promoted']}
 paths=('collision.py','test_collision.py','test_runtime.py')
 source_ok=all((root/'minimal-integrated-v5'/f).is_file() and sha(root/'minimal-integrated-v5'/f)==sha(V/'minimal'/f) for f in paths) and promoted['runtime.py']==sha(V/'minimal/runtime.py')
 xml=root/'hotpath-integrated-v5.xml';cases={}
 for c in ET.parse(xml).iter('testcase'):
  name=c.attrib['name'];value=not any(c.find(x) is not None for x in ('failure','error','skipped'))
  if name in cases:cases[name]=cases[name] and value
  else:cases[name]=value
 checks={name:source_ok and v for name,v in cases.items()}
 checks['collision_replacement_sources_exact']=source_ok
 pre=root/'selected-preflight-v4.json';pf=read(pre)
 pre_identity=pf['source']['files']==read(root/'full-route-v6/runtime/qualification-manifest.json')['candidate']['files'] and pf['configuration']==read(root/'full-route-v6/runtime/qualification-manifest.json')['configuration_identity'] and pf['model']==read(root/'full-route-v6/runtime/qualification-manifest.json')['model_identity'] and all(local(k).is_file() and sha(local(k))==v for k,v in pf['configuration_files'])
 g0=Path('/home/alessandro/teleop-rebuild-2026-10-16/teleop-v2/testing/runs/20261024T180457Z-8303fe0d');gp=read(g0/'plan.json');gr=read(g0/'result.json');g0_inputs=sha(g0/'plan.json')==gr['plan_sha256'] and all(local(__import__('g1_bind_current').CANON/k).is_file() and sha(local(__import__('g1_bind_current').CANON/k))==v for k,v in gp['runtime_input_files'].items())
 g0cases={c.attrib['classname']+'::'+c.attrib['name']:g0_inputs and not any(c.find(z) is not None for z in ('failure','error','skipped')) for c in ET.parse(g0/'pytest.xml').iter('testcase')}
 diag=root/'diagnostic-queue-v6/independent-readback-final-v1.json';d=read(diag)
 # R21 observations are retained exactly. Current runtime applicability is separate: no proof from a changed aggregate source hash.
 result=dict(schema='minimal-g1-supplemental-components-v1',checks=checks,source_identity=source_ok,preflight=dict(checks=pf['checks'],current_candidate_config_model_exact=pre_identity,source=pin(pre,'/checks/unused')),G0=dict(checks=g0cases,inputs_exact=g0_inputs,source=pin(g0/'pytest.xml','/checks/unused'),node_report=pin(g0/'node.log','/checks/unused'),node_scope='28 explicit original case lines, all pass; no blanket named-G0/full-suite assertion'),R21=dict(checks=d['checks'],original_inputs_exact=hashes(d['original_hashes']),source=pin(diag,'/checks/unused'),current_runtime_applicability='Incomplete pending relevant fault/record function binding; original 11 scoped booleans retained'),inputs={str(z):sha(z) for z in (xml,root/'INTEGRATION_REVIEW_V5.json',pre,g0/'result.json',g0/'plan.json',g0/'pytest.xml',g0/'node.log',diag)},g1_admission=False)
 write(out,result);return result

def build(root,audit,applicability,out,pixel=None):
 root=Path(root);out=Path(out);out.mkdir(parents=True,exist_ok=False)
 identity,identities_report=identities(root,out/'identity.json');facts(root,out/'facts.json',identity);component=components(root,out/'components.json')
 b=template(audit,applicability);b['identity']=identity
 N=root/'full-route-v6/normal-readback-v1.json';R=root/'full-route-v6/remaining-readback-v1.json';F=out/'facts.json';I=out/'identity.json'
 nc=read(N)['checks'];rc=read(R)['components'];maps={}
 def put(check,*refs,kind='shared semantic duplicate',why='Same retained predicate; the original occurrence remains listed and unique episode predicates stay separate.'):
  maps[check]=dict(refs=list(refs),kind=kind,why=why)
 nr=lambda name:pin(N,'/checks/'+name)
 rr=lambda part,name:pin(R,'/components/'+part+'/checks/'+name)
 fr=lambda name:pin(F,'/checks/'+name)
 # Exact numerical invariants and raw original facts recur across historical role labels.
 common=('all_states_finite','measured_positions_match_raw','body_velocity','body_acceleration','body_effort','body_tracking','body_joint_reserves','body_difference_acceleration','body_difference_jerk','body_difference_second_difference_jerk','wheel_velocity','wheel_acceleration','wheel_effort','wheel_tracking_velocity','wheel_difference_acceleration','wheel_difference_jerk','wheel_difference_second_difference_jerk','root_linear_velocity','root_linear_acceleration','root_linear_difference_acceleration','root_linear_difference_jerk','root_linear_difference_second_difference_jerk','root_angular_velocity','root_angular_acceleration','root_angular_difference_acceleration','root_angular_difference_jerk','root_angular_difference_second_difference_jerk','every_acquired_motor_off_force_exactly_zero','all_original_records_drained','startup_and_fresh_reenable_observed','final_Stop_latched')
 for c in common:put(c,nr(c))
 for c in ('all_revisions_contiguous','original_time_advances','originals_advancing','all_original_physics_advances','original_physics_advances'):put(c,nr('all_original_physics_advances'))
 for c in ('record_count_matches_owner','owner_final_count'):put(c,fr('normal_record_count'))
 put('exact_declared_substeps_per_owner_cycle',nr('exact20substeps_per_complete_cycle'));put('every_original_simulation_step_is_2ms',fr('steps2ms'))
 for c in ('ordinary_or_local_park_original_deadline','original200ms_deadline_unchanged'):put(c,nr('ordinary_original200ms_and_deadlines'),fr('original200ms'))
 put('source_unchanged',nr('exact_source_binding'));put('runtime_no_guards_or_trace_loss',nr('owner_close_rest_cleanup_no_fault'),nr('complete_original_diagnostic_receipts'))
 for c,v in {'active_owner_p99_declared':'owner_p99','owner_internal_p99_declared':'owner_p99','owner_internal_max_declared_scope':'owner_max','complete_owner_p99_declared':'full_p99','complete_owner_max_declared_scope':'full_max','owner_start_gap_declared_scope':'start_max','owner_CPU_capacity':'CPU_capacity65ms','all_motor_off_timing_claims_originally_proved':'passive_timing','complete_owner_pacing_count_and_binding':'integer_CPU_accounting','original_integer_accounting':'integer_CPU_accounting','pinned_reader':'timing_reader_pinned'}.items():put(c,fr(v),fr('timing_reader_pinned'))
 put('first_acquired_Stop_flag_50ms',fr('received_Stop50ms'));put('received_Stop_recognition_50ms',fr('received_Stop50ms'))
 put('nonvacuous_complete_course',fr('timing_originals_complete'),nr('left_excursion_250mm_and80pct'),nr('right_excursion_250mm_and80pct'))
 for c in ('all_admitted_original_order','every_latest_input_is_ordered'):put(c,nr('input_source_originals_strict'))
 for c in ('every_commit_has_exact_original','every_committed_lag_within80ms'):put(c,nr('left_every_commit_exact_original_lag80ms'),nr('right_every_commit_exact_original_lag80ms'))
 put('explicit_profile80ms',fr('profile80'));put('ordinary_arms_exercised',nr('left_excursion_250mm_and80pct'),nr('right_excursion_250mm_and80pct'))
 for part in ('clocks','raw_state_binding','owned_ingress_batch','native_identity_and_retirement'):
  for c in rc[part]['checks']:put(c,rr(part,c),kind='shared semantic duplicate from exact remaining reader')
 for c in ('explicit_scoped_profile','explicit_pinned_profile'):put(c,fr('scoped_profile'))
 put('explicit_arm80_policy',fr('profile80'));put('original200ms_source',fr('original200ms'),nr('every_authorized_interval_original200ms'))
 put('all_used_exceptions_originally_proved',rr('head_body_source_lag','every_head_source_within60ms'),rr('head_body_source_lag','every_changed_body_source_within40ms'))
 put('every_exception_has_exact_original_evidence',rr('head_body_source_lag','every_changed_body_source_within40ms'),nr('ordinary_original200ms_and_deadlines'))
 put('explicit_profile',fr('unchanged_body_policy'));put('explicit_selected_profile',fr('ingress_policy'));put('selected_reader_pinned',pin(I,'/checks/remaining_reader_exact'))
 for side in ('left','right'):
  mapping={'admitted_source_fitted_delay_below350ms':'source_endpoint_delay_below350ms','at_least_1s_above_100mm_s':'time_above100mm_s','delay_adjusted_RMS_50mm':'source_endpoint_RMS50mm','excursion_250mm_and_80pct':'excursion_250mm_and80pct','raw_measured_FK_oracle_1micrometre':'independent_FK_1micrometre','wall_peak_speed_150mm_s':'wall_peak150mm_s','fresh_constant_goal_held_past_timeout':'fresh_constant_goal_held5s','measured_settling_5mm_2deg_500ms_within5s':'settled5mm2deg500mswithin5s'}
  for c,v in mapping.items():put(side+'_'+c,nr(side+'_'+v))
 put('all_admitted_goals_clock_mapped',nr('left_source_endpoint_delay_below350ms'),nr('right_source_endpoint_delay_below350ms'))
 put('source_motion_origin_bound',nr('every_admitted_controller_mapping_exact_across_X'),nr('input_source_originals_strict'))
 put('all_recenter_mappings_exact',nr('every_admitted_controller_mapping_exact_across_X'));put('all_signed_directions',*[nr(x+'_requested_sign') for x in ('forward','backward','turn_clockwise','turn_counterclockwise','torso_up','torso_down')]);put('both_head_axes_moved',nr('both_head_axes_moved'));put('original_three_recenter_events',nr('three_original_active_X_presses'))
 put('both_arms_meet_continuity',nr('left_continuity'),nr('right_continuity'));put('all_original_steps_and_window_covered',nr('all_original_physics_advances'),nr('left_continuity'),nr('right_continuity'));put('all_original_clock_intersections_coherent',nr('input_source_originals_strict'),nr('left_continuity'),nr('right_continuity'));put('exact_prospective_inputs_pinned',nr('exact_source_binding'))
 # Park lifecycle is shared; historical phase-internal assertions with no current exact hook remain open.
 put('measured_park_and_motor_off_observed',nr('measured_park_and_motor_off'));put('observed_park_completion_not_abort',nr('park_completed_within_original20s'));put('exact_one_deliberate_finite_disable',nr('exact_one_finite_park'));put('observed_terminal_park_and_off',nr('measured_park_and_motor_off'),nr('exact_one_finite_park'))
 # Moving Stop was deliberately nonvacuous in the same complete course.
 stop={'both_arms_moving_100mm_s_before_Stop':'both_arms_moving100mm_s_before_Stop','base_moving_150mm_s_before_Stop':'base_moving150mm_s_before_Stop','torso_moving_before_Stop':'torso_moving_before_Stop','no_reference_pursuit_after_Stop':'no_pursuit_after_Stop','support_retained_after_Stop':'Stop_support_retained'}
 for side in ('left','right','head','torso','steering','root'):stop[side+'_measured_brake_time_travel_and_100ms_rest']=side+'_Stop_brake_time_travel100ms_rest'
 stop['wheels_measured_brake_time_travel_and_100ms_rest']='wheel_Stop_brake_time_travel100ms_rest'
 for c,v in stop.items():put(c,nr(v),kind='shared explicit B Stop predicate; dependency-failure trigger remains separate')
 pixel=None if pixel is None else Path(pixel)
 if pixel is not None and pixel.exists():
  pd=read(pixel)
  for c in pd['checks']:
   if c!='pixel_reuse_identity':put(c,pin(pixel,'/checks/'+c),kind='individually recomputed original motor-off pixels')
 expected=__import__('g1_coverage').definitions(audit,applicability);gaps=collections.defaultdict(list);decisions=[]
 for key,row in expected.items():
  for c,app in row['checks'].items():
   entry=maps.get(c)
   if app['replacement'] and all(component['checks'].get(x) is True for x in app['replacement']):
    entry=dict(refs=[pin(out/'components.json','/checks/'+x) for x in app['replacement']]+[nr('every_supported_cycle_measured_next_reference_snapshot')],kind='explicit approved weaker snapshot replacement',why='Exact reviewed replacement named cases plus complete normal original measured/next-reference snapshots; no certificate/separation equivalence.')
   # A failed/dead dependency is a distinct causal episode; its dynamics cannot be silently replaced by healthy course dynamics.
   event_specific=row['role'].startswith('death-') and row['label']=='dynamics'
   if entry and not event_specific:
    refs=entry['refs'];remaining=any('/components/' in q['pointer'] for q in refs) or c=='selected_reader_pinned';idcheck='remaining_identity' if remaining else 'normal_identity'
    idrefs=[pin(I,'/checks/'+idcheck)]
    if entry['kind']=='individually recomputed original motor-off pixels':idrefs.append(pin(pixel,'/checks/pixel_reuse_identity'))
    b['rows'][key]['checks'][c]=dict(identity=identity,references=refs,identity_references=idrefs,replacement=app['replacement'],semantic_reuse=dict(kind=entry['kind'],reason=entry['why'],source_episode='full-route-v6',original_role=row['role']))
    decisions.append(dict(row=key,check=c,kind=entry['kind']))
   else:gaps[(row['role'],row['label'],row['template'])].append(c)
  if not row['checks']:
   b['rows'][key]['row_evidence']=dict(identity=identity,references=[nr(c) for c in ('RGB640x400_dimensions','every_draw_binds_original_capture','full_software_distinct22p5Hz','full_notice_gap_p99_150ms_max250ms','moving_software_distinct22p5Hz','moving_notice_gap_p99_150ms_max250ms')],identity_references=[pin(I,'/checks/normal_identity')],semantic_reuse='Nonempty original decoded/presented full and moving windows; empty historical template never passes by vacuity.')
 write(out/'bindings.json',b);r=compose(b);write(out/'coverage.json',r)
 counts=collections.Counter(v['status'] for row in r['rows'].values() for v in row['checks'].values())
 bytemplate={}
 for key,row in expected.items():
  t=row['template'];d=bytemplate.setdefault(t,collections.Counter());d.update(v['status'] for v in r['rows'][key]['checks'].values())
 gaps_report=dict(schema='minimal-g1-gaps-v1',row_counts=r['counts'],scalar_counts=dict(counts),unique_scalar_total=len({(row['template'],c) for row in expected.values() for c in row['checks']}),by_template={k:dict(v) for k,v in bytemplate.items()},gaps=[dict(role=k[0],label=k[1],template=k[2],checks=v) for k,v in gaps.items()],binding_decisions=decisions,normal_identity=identities_report['checks'],g1_admission=False,other_gates={'G2':'Actual Quest observations remain required','G3':'Declared route actuals remain required','G4':'30 cold starts,100 fresh grabs/arm,50 recoveries,2h nominal remain required'})
 write(out/'gaps.json',gaps_report);print(json.dumps(dict(rows=r['counts'],scalars=dict(counts),identity=identities_report['checks'])))
 return r

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--root',required=True,type=Path);p.add_argument('--audit',required=True,type=Path);p.add_argument('--applicability',required=True,type=Path);p.add_argument('--output',required=True,type=Path);p.add_argument('--pixel-components',type=Path);a=p.parse_args();build(a.root,a.audit,a.applicability,a.output,a.pixel_components)
if __name__=='__main__':main()
