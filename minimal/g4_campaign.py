"""Bounded G4 course declaration; never expands2h into repeated samples."""
from pathlib import Path
import argparse, hashlib, json, math, shutil

DURATION_S = 7200
MOTIF_S = 180
OWNER_SESSION_S = 7350
DRIVER_MOTION_S = 7210
OWNER_WAIT_GRACE_S = 30
RESOURCE_ROW_MAX = OWNER_SESSION_S + OWNER_WAIT_GRACE_S + 2
SOURCE_HZ = 60
WINDOW_S = 30
# Only this explicit marker selects complete-campaign supported p99.
FULL_SUPPORTED_P99 = 'full_supported_campaign_p99_v1'
LEGACY_WINDOW_P99 = 'legacy_window_p99_v1'

COLD_STARTS = 30
GRABS_PER_ARM = 100
RECOVERIES = 50
RESERVE_BYTES = 8 * 1024**3
SAFETY_BYTES = 16 * 1024**2
METADATA_BYTES = 16 * 1024**2
RESOURCE_BOUNDS = dict(max_processes=64, max_threads=512,
    max_rss_bytes=6 * 1024**3, period_s=1)


def need(condition, reason):
    if not condition:
        raise ValueError(reason)


def timing_scope(course):
    if 'timing_scope' not in course:
        return LEGACY_WINDOW_P99
    need(course['timing_scope'] == FULL_SUPPORTED_P99, 'unknown_g4_timing_scope')
    return FULL_SUPPORTED_P99


def digest(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def reference(path):
    p = Path(path).resolve()
    need(p.is_file() and not p.is_symlink(), 'regular_g4_input_required')
    return dict(path=str(p), sha256=digest(p))


def retention():
    """Prospective full-original caps; raw bytes and the8GiB reserve stay mandatory."""
    import route_endurance
    return route_endurance.g4_retention()


def load_retention(path, sha256):
    p = Path(path).resolve()
    need(p.is_file() and digest(p) == sha256, 'g4_retention_pin_mismatch')
    value = json.loads(p.read_text())
    import route_endurance
    expected = route_endurance.g4_diagnostic_retention() if value.get("diagnostic_seconds")==90 else (route_rolling_retention() if value.get("retention_mode") == "rolling60" else retention())
    need(value == expected and all(type(value[k]) is type(v) for k, v in expected.items()),
         'exact_prospective_g4_retention_required')
    return value


def retention_bytes(value):
    need(value in (retention(),route_rolling_retention(),__import__("route_endurance").g4_diagnostic_retention()), 'exact_g4_retention_required')
    import route_endurance
    return route_endurance.g4_storage_bytes(value)


def storage_preflight(path, value):
    declared = retention_bytes(value)
    base = Path(path).resolve()
    while not base.exists():
        base = base.parent
    need(base.is_dir(), 'g4_storage_path_must_resolve_to_directory')
    free = shutil.disk_usage(base).free
    required = value['reserve_bytes'] + value['safety_bytes'] + declared
    need(free >= required, 'g4_retention_plus_8_gib_reserve_not_available')
    return dict(path=str(base), free_bytes=free, declared_cap_bytes=declared,
        reserve_bytes=value['reserve_bytes'], safety_bytes=value['safety_bytes'],
        required_free_bytes=required, prospective=True)


def event_schedule():
    """99 paired re-acquisitions; the reader counts only original owner ACKs."""
    rows = []
    for i in range(99):
        recovery = i % 2 == 0
        rows.append(dict(event_id=i + 1, at_s=36 + 72 * i,
            kind='paired_tracking_loss_reacquisition' if recovery else 'paired_routine_regrab',
            sides=['left', 'right'], expected_grab_ack_per_side=1,
            counts_as_recovery=recovery))
    return rows


def expected_counts():
    return dict(cold_starts=COLD_STARTS, initial_grabs_per_arm=1,
        paired_tracking_recoveries=RECOVERIES, paired_routine_regrabs=49,
        fresh_grab_acks_per_arm=GRABS_PER_ARM, motion_seconds=DURATION_S,
        owner_session_seconds=OWNER_SESSION_S, windows_30s=DURATION_S // WINDOW_S)


def validate_motif(motif):
    need(motif.get('schema') == 'minimal-moving-endurance-course-v1', 'current_180s_moving_motif_required')
    need(motif.get('duration_s') == MOTIF_S and motif.get('source_hz') == SOURCE_HZ,
         'exact_180s_60hz_motif_required')
    rows = motif.get('samples')
    need(type(rows) is list and len(rows) == MOTIF_S * SOURCE_HZ + 1,
         'bounded_180s_motif_sample_count_required')
    need(all(type(row) is dict and row.get('l3') is False and row.get('r3') is False
         and row.get('phase') == 'moving' for row in rows), 'original_direct_stick_motif_required')
    for row in rows:
        need(type(row.get('time_s')) in (int, float) and math.isfinite(row['time_s']),
             'finite_motif_time_required')
        for side in ('left', 'right'):
            goal = row['goals'][side]
            values = goal['position'] + goal['orientation']
            need(len(goal['position']) == 3 and len(goal['orientation']) == 4
                 and all(type(v) in (int, float) and math.isfinite(v) for v in values)
                 and abs(sum(v * v for v in goal['orientation']) - 1) < 1e-6,
                 'finite_unit_original_goal_required')
    for side in ('left', 'right'):
        a, b = rows[2 * SOURCE_HZ]['goals'][side], rows[12 * SOURCE_HZ]['goals'][side]
        dot = abs(sum(x*y for x,y in zip(a['orientation'], b['orientation'])))
        need(max(abs(x-y) for x,y in zip(a['position'], b['position'])) <= 1e-6 and
             abs(dot-1) <= 1e-6, 'ten_second_arm_family_must_close_before_repetition')
    return True


def build_course(motif, *, motif_ref, retention_ref=None):
    validate_motif(motif)
    events = event_schedule()
    need(sum(row['counts_as_recovery'] is True for row in events) == RECOVERIES,
         'exactly_50_paired_tracking_recoveries_required')
    need(sum(row['counts_as_recovery'] is False for row in events) == 49,
         'exactly_49_routine_regrabs_required')
    return dict(schema='minimal-g4-endurance-course-v1', timing_scope=FULL_SUPPORTED_P99, duration_s=DURATION_S,
        owner_session_seconds=OWNER_SESSION_S,
        driver_motion_seconds=DRIVER_MOTION_S,
        source_hz=SOURCE_HZ, motif_duration_s=MOTIF_S,
        motif_sample_count=len(motif['samples']), motif=motif,
        event_schedule=events, windows_s=[[i, i + WINDOW_S] for i in range(0, DURATION_S, WINDOW_S)],
        expected=expected_counts(), motif_source=motif_ref, retention_source=retention_ref,
        resource_bounds=dict(RESOURCE_BOUNDS),
        periodic_source=dict(initial_acquisition_ramp_s=[0, 2],
            arm_family_source_s=[2, 12], arm_goal_period_s=10,
            arm_phase_policy='original_clutch_pause_resume_at_squeeze_v1',
            arm_frame_policy='original_capture_torso_coherent_v1', torso_geometry=__import__('g4_torso').GEOMETRY,
            base_lift_period_s=20, x_initial_edges_s=[6, 13],
            x_repeating_offsets_after_s20=[1, 6, 13],
            head_source='absolute browser-monotonic source time; never reset on motif/grab'),
        recovery_definition=('One of50 paired controller tracking-loss/reacquisition episodes. Both tracking=false and grip=false state receipts must be ACKed by the owner; fresh tracking=true receipts precede each new direct-proximity acquisition. Tracking loss revokes grabs but does not itself disable/calibrate the session, so no synthetic Y/calibration is sent. The episode completes only when both fresh begin_grab ACKs are observed.'),
        grab_definition=('Exactly100 distinct accepted original owner begin_grab ACK action IDs per arm, each with direct_proximity_v1 and a fresh grab generation: one initial pair, 50 paired tracking recoveries, and49 paired routine release/regrabs.'),
        window_definition=('240 fixed half-open browser-monotonic source windows [motion_start+30k,motion_start+30(k+1)); for each arm, exclude only original loss-to-fresh-grab ineligibility intervals. Preserve those intervals and reasons. Each window must retain at least2s eligible source-proved moving demand per arm.'),
        source_time_policy='Browser monotonic original source time; 60Hz fresh input throughout, including holds and recoveries.',
        scope='Prospective full 7200s nominal MuJoCo session. No accelerated simulation clock, generated owner ACKs, fake publications, qpos actuation, physical/Quest/WAN claim or G4 admission.')


def validate_course(course):
    timing_scope(course)
    need(course.get('schema') == 'minimal-g4-endurance-course-v1', 'exact_g4_course_schema_required')
    need(course.get('duration_s') == DURATION_S and course.get('source_hz') == SOURCE_HZ,
         'exact_7200s_60hz_g4_course_required')
    need(course.get('owner_session_seconds') == OWNER_SESSION_S
         and course.get('driver_motion_seconds') == DRIVER_MOTION_S
         and course.get('motif_duration_s') == MOTIF_S
         and course.get('motif_sample_count') == MOTIF_S * SOURCE_HZ + 1,
         'single_180s_motif_required')
    need(len(course.get('motif', {}).get('samples', [])) == MOTIF_S * SOURCE_HZ + 1,
         'full_motif_required')
    need(course.get('windows_s') == [[i, i + WINDOW_S] for i in range(0, DURATION_S, WINDOW_S)],
         'exact_240_half_open_windows_required')
    need(course.get('expected') == expected_counts(), 'exact_g4_counts_required')
    need(course.get('resource_bounds') == RESOURCE_BOUNDS,
         'exact_bounded_g4_resource_limits_required')
    events = course.get('event_schedule')
    need(events == event_schedule(), 'exact_g4_stimulus_event_schedule_required')
    need(course.get('periodic_source') == dict(initial_acquisition_ramp_s=[0, 2],
        arm_family_source_s=[2, 12], arm_goal_period_s=10, base_lift_period_s=20,
        arm_phase_policy='original_clutch_pause_resume_at_squeeze_v1',
            arm_frame_policy='original_capture_torso_coherent_v1', torso_geometry=__import__('g4_torso').GEOMETRY,
        x_initial_edges_s=[6, 13], x_repeating_offsets_after_s20=[1, 6, 13],
        head_source='absolute browser-monotonic source time; never reset on motif/grab'),
        'exact_continuous_motion_source_declaration_required')
    return validate_motif(course['motif'])


def verify_cold_campaign(result):
    need(result.get('schema') == 'minimal-current-thirty-cold-audit-v1'
         and result.get('complete') is True and result.get('count') == COLD_STARTS,
         'complete_30_original_cold_start_audit_required')
    receipts=result.get('execution_receipts', [])
    need(type(receipts) is list and len(receipts) >= 1,
         'cold_campaign_execution_receipt_required')
    cases=result.get('case_receipts',[]);readbacks=result.get('original_readbacks',[])
    need(len(cases)==COLD_STARTS and len(readbacks)==COLD_STARTS,
         'exact_30_distinct_cold_case_readbacks_required')
    paths=set();sessions=set();epochs=set();processes=set();scopes=set();boots=set();source_manifest=None
    referenced_files={}
    for index,row in enumerate(cases):
        case=Path(row['case_directory']).resolve()
        need(case.is_dir() and not case.is_symlink() and str(case)==row['case_directory']
             and row['readback_index']==index, 'cold_case_identity_required')
        identity=(str(case),row['session_id'],row['source_clock_epoch'],
            (row['process']['pid'],row['process']['start_ticks']),row['scope_id'])
        for value,seen in zip(identity,(paths,sessions,epochs,processes,scopes)):
            need(bool(value) and value not in seen,'distinct_cold_case_session_clock_process_scope_required')
            seen.add(value)
        boots.add(row['host_boot_id'])
        for key in ('source_manifest','case_result','preview_result'):
            ref=row[key];p=Path(ref['path'])
            need(p.is_file() and not p.is_symlink() and digest(p)==ref['sha256'],
                 'cold_case_source_or_result_changed')
            need(p.resolve().is_relative_to(case), 'cold_case_reference_outside_retained_case')
            referenced_files[str(p.resolve())]=ref['sha256']
        source_manifest=row['source_manifest']['sha256'] if source_manifest is None else source_manifest
        need(row['source_manifest']['sha256']==source_manifest,'same_cold_source_identity_required')
        report=readbacks[index]
        need(report.get('passed') is True and report.get('session_id')==row['session_id'],
             'distinct_passing_cold_original_readbacks_required')
    need(len(boots)==1,'one_cold_runner_boot_identity_required')
    storage = result.get('retained_storage')
    cases=storage.get('case_directories',[]) if type(storage) is dict else []
    need(type(storage) is dict and storage.get('case_count') == COLD_STARTS
         and len(cases) == COLD_STARTS and len(set(cases)) == COLD_STARTS
         and type(storage.get('files')) is list
         and type(storage.get('logical_bytes')) is int and storage['logical_bytes'] > 0
         and type(storage.get('allocated_bytes')) is int and storage['allocated_bytes'] > 0
         and type(storage.get('file_count')) is int and storage['file_count'] == len(storage['files'])
         and len(storage['files']) > 0, 'actual_retained_cold_bytes_required')
    need(set(map(str, map(Path, storage['case_directories']))) == paths,
         'cold_retained_case_directories_match_case_receipts')
    for ref in receipts:
        p=Path(ref['path'])
        need(p.is_file() and not p.is_symlink() and digest(p)==ref['sha256'],
             'cold_campaign_execution_receipt_changed')
    logical = allocated = 0;files_by_case={str(Path(p).resolve()):0 for p in storage['case_directories']}
    for case in cases:
        p=Path(case)
        need(p.is_dir() and not p.is_symlink() and p.stat().st_dev==storage['device_id'],
             'cold_case_directory_changed')
    for row in storage['files']:
        p = Path(row['path'])
        need(p.is_file() and not p.is_symlink() and p.stat().st_dev == storage['device_id']
             and p.stat().st_size == row['logical_bytes']
             and row['allocated_bytes'] == getattr(p.stat(), 'st_blocks', 0) * 512
             and digest(p) == row['sha256'], 'cold_retained_original_changed')
        owners=[case for case in files_by_case if p.resolve().is_relative_to(Path(case))]
        need(len(owners)==1, 'cold_retained_file_maps_to_exactly_one_case')
        files_by_case[owners[0]]+=1
        if str(p.resolve()) in referenced_files:
            need(referenced_files[str(p.resolve())]==row['sha256'], 'cold_reference_inventory_hash_match')
        logical += row['logical_bytes']; allocated += row['allocated_bytes']
    need(all(value>0 for value in files_by_case.values())
         and set(referenced_files).issubset({str(Path(row['path']).resolve()) for row in storage['files']}),
         'all_30_cold_cases_and_referenced_originals_retained')
    need(logical == storage['logical_bytes'] and allocated == storage['allocated_bytes'],
         'cold_retained_byte_totals_mismatch')
    return True


def verify_campaign_retention(path, sha256, cold_result, *, storage_path):
    retention_value = load_retention(path, sha256)
    verify_cold_campaign(cold_result)
    cold = cold_result['retained_storage']
    prospective = storage_preflight(storage_path, retention_value)
    base = Path(prospective['path'])
    need(base.stat().st_dev == cold['device_id'], 'cold_and_g4_outputs_must_share_preflight_volume')
    return dict(retention=reference(path), cold_audit=dict(schema=cold_result['schema'],
        count=cold_result['count'], complete=cold_result['complete'],
        retained_logical_bytes=cold['logical_bytes'],retained_allocated_bytes=cold['allocated_bytes'],
        retained_file_count=cold['file_count']),
        owner_browser_journal_storage=prospective,
        browser_retention_note=('Raw browser rows are streamed and capped at12GiB; independently validated gzip6 chunks are evicted under the rolling policy, with a64MiB retained browser allowance.' if retention_value.get('retention_mode')=='rolling60' else 'Raw browser rows are streamed and capped at12GiB; the complete gzip6 original has a64MiB retained browser allowance for the90s diagnostic.' if retention_value.get('diagnostic_seconds')==90 else 'Raw browser rows are streamed and capped at12GiB; only the gzip original is retained under the1.25GiB gzip6 file cap, so the raw bound is not double-counted as staged disk.'),
        preflight_after_cold_staging='Live free space is sampled after all30 measured cold case files are retained; no unused per-case maximum is reserved.')



def route_rolling_retention():
    import route_endurance
    return route_endurance.g4_rolling_retention()

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='mode', required=True)
    p = sub.add_parser('make-course')
    p.add_argument('--motif', required=True); p.add_argument('--retention', required=True)
    p.add_argument('--output', required=True)
    q = sub.add_parser('preflight')
    q.add_argument('--retention',required=True);q.add_argument('--retention-sha256',required=True)
    q.add_argument('--cold-audit',required=True);q.add_argument('--storage-path',required=True)
    q.add_argument('--output',required=True)
    a = parser.parse_args()
    if a.mode == 'preflight':
        cold_result=json.loads(Path(a.cold_audit).read_text())
        report=verify_campaign_retention(a.retention,a.retention_sha256,cold_result,
            storage_path=a.storage_path)
        report['cold_audit_source']=reference(a.cold_audit)
        out=Path(a.output).resolve()
        with out.open('x') as stream:json.dump(report,stream,indent=2);stream.write('\n')
        print(json.dumps(dict(output=str(out),passed=True,
            post_cold_free_bytes=report['owner_browser_journal_storage']['free_bytes'],
            measured_cold_allocated_bytes=cold_result['retained_storage']['allocated_bytes'])))
        return 0
    motif_path = Path(a.motif).resolve()
    retention_path = Path(a.retention).resolve()
    retention_sha = digest(retention_path)
    load_retention(retention_path, retention_sha)
    motif = json.loads(motif_path.read_text())
    course = build_course(motif, motif_ref=reference(motif_path),
        retention_ref=reference(retention_path))
    out = Path(a.output).resolve()
    with out.open('x') as stream: json.dump(course, stream, separators=(',', ':'), allow_nan=False); stream.write('\n')
    print(json.dumps(dict(output=str(out), sha256=digest(out), duration_s=DURATION_S,
        driver_motion_seconds=DRIVER_MOTION_S, owner_session_seconds=OWNER_SESSION_S,
        materialized_samples=len(course['motif']['samples']), expanded_samples=0,
        windows=len(course['windows_s']), recoveries=RECOVERIES,
        routine_regrabs=49, fresh_grabs_per_arm=GRABS_PER_ARM)))
    return 0


if __name__ == '__main__': raise SystemExit(main())
