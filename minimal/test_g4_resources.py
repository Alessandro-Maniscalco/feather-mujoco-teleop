import pytest
import g4_campaign as campaign
import g4_runner as runner


def sample():
    count=campaign.RESOURCE_BOUNDS['max_processes']
    threads=campaign.RESOURCE_BOUNDS['max_threads']
    rss=campaign.RESOURCE_BOUNDS['max_rss_bytes']
    processes=[dict(pid=i+1,start_ticks=i+1,rss_bytes=rss//count,threads=threads//count)
        for i in range(count)]
    return dict(original_ns=10,processes=processes,count=count,
        threads=sum(row['threads'] for row in processes),
        rss_bytes=sum(row['rss_bytes'] for row in processes))


def test_declared_g4_resource_limits_accept_the_inclusive_boundary():
    assert campaign.RESOURCE_BOUNDS["max_rss_bytes"] == 6 * 1024**3
    assert runner.validate_resource_sample(sample(),campaign.RESOURCE_BOUNDS)


@pytest.mark.parametrize('rss_delta',[0,1])
def test_saved_course_reader_budget_preflight_matches_declaration(tmp_path,monkeypatch,rss_delta):
    from pathlib import Path
    import json
    import read_g4_campaign as reader
    import runtime
    path=Path(__file__).resolve().parents[1]/'qualification/evidence/g4-rolling7200-20261027-exact-v16-simplified/g4-course.json'
    course=json.loads(path.read_text())
    assert campaign.validate_course(course) is True
    # Adapt this private test copy to the prospective retention declaration;
    # the historical course and its original source hashes stay unchanged.
    retention_path=tmp_path/'retention.json'
    retention_path.write_text(json.dumps(campaign.route_rolling_retention()))
    course['retention_source']=campaign.reference(retention_path)
    course['resource_bounds']=dict(course['resource_bounds'],
        max_rss_bytes=campaign.RESOURCE_BOUNDS['max_rss_bytes']+rss_delta)
    original=reader.json_file
    monkeypatch.setattr(reader,'json_file',lambda p:course if Path(p)==path else original(p))
    class ReachedConfiguration(Exception):pass
    def stop_before_model(candidate):raise ReachedConfiguration()
    monkeypatch.setattr(runtime,'configuration',stop_before_model)
    candidate=Path(__file__).resolve().parents[1]/'neck-follow/candidate'
    if rss_delta:
        with pytest.raises(ValueError,match='exact_bounded_g4_resource_limits_required'):
            reader._validate_course_inputs(path,candidate,Path(__file__).resolve().parent)
    else:
        with pytest.raises(ReachedConfiguration):reader._validate_course_inputs(path,candidate,Path(__file__).resolve().parent)


@pytest.mark.parametrize('field,value',[
    ('count',campaign.RESOURCE_BOUNDS['max_processes']+1),
    ('threads',campaign.RESOURCE_BOUNDS['max_threads']+1),
    ('rss_bytes',campaign.RESOURCE_BOUNDS['max_rss_bytes']+1),
])
def test_declared_g4_resource_limits_reject_overage(field,value):
    row=sample()
    if field=='count':
        row['processes'].append(dict(pid=65,start_ticks=65,rss_bytes=1,threads=1))
    elif field=='threads':
        row['processes'][0]['threads']+=1
    else:
        row['processes'][0]['rss_bytes']+=1
    row['count']=len(row['processes'])
    row['threads']=sum(p['threads'] for p in row['processes'])
    row['rss_bytes']=sum(p['rss_bytes'] for p in row['processes'])
    assert row[field]==value
    with pytest.raises(ValueError,match='declared_g4_resource_limit_exceeded'):
        runner.validate_resource_sample(row,campaign.RESOURCE_BOUNDS)


def test_process_aggregate_mismatch_is_not_accepted():
    row=sample();row['rss_bytes']+=1
    with pytest.raises(ValueError,match='original_resource_process_sums'):
        runner.validate_resource_sample(row,campaign.RESOURCE_BOUNDS)


def read_fixture(tmp_path,monkeypatch,count,mutation=None):
    from collections import defaultdict
    import read_g4_campaign as reader
    r=object.__new__(reader.CampaignReader);r.resources_path=tmp_path/'resources.fixture';r.resources_path.write_bytes(b'original')
    r.file_hashes={};r.file_stats={};r.resource_rows=0
    r.resource_max=dict(processes=0,threads=0,rss_bytes=0,interval_ns=0);r.resource_identities={};r.course=dict(resource_bounds=campaign.RESOURCE_BOUNDS)
    def rows(path,hashes,stats):
        hashes[str(path)]='controlled-fixture'
        for i in range(count):
            row=dict(original_ns=1_000_000_000*(i+1),count=1,threads=1,rss_bytes=4096,processes=[dict(pid=1,start_ticks=10,threads=1,rss_bytes=4096)])
            if mutation=='gap' and i>=4000:row['original_ns']+=2_000_000_000
            if i==4000:
                if mutation=='aggregate':row['rss_bytes']+=1
                elif mutation=='identity':row['processes'][0]['start_ticks']+=1
                elif mutation=='duplicate':
                    row['processes']*=2;row.update(count=2,threads=2,rss_bytes=8192)
            yield row,1
    monkeypatch.setattr(reader,'_read_gzip_jsonl_hashed',rows)
    return r._read_resources()


def test_reader_accepts_shared_maximum_original_resource_rows(tmp_path,monkeypatch):
    assert campaign.RESOURCE_ROW_MAX==7350+runner.OWNER_WAIT_GRACE_S+2==7382
    result=read_fixture(tmp_path,monkeypatch,campaign.RESOURCE_ROW_MAX)
    assert result['rows']==7382 and result['source_span_ns']>=7200*10**9


@pytest.mark.parametrize('count,mutation,reason',[
    (7383,None,'bounded_original_resource_row_count'),
    (7382,'gap','full_duration_original_resource_sampling'),
    (7382,'aggregate','resource_original_aggregate_binding'),
    (7382,'identity','resource_pid_start_identity_stable'),
    (7382,'duplicate','unique_original_process_identity'),
    (7199,None,'full_duration_original_resource_sampling'),
])
def test_reader_resource_boundary_and_original_failures_remain_binding(tmp_path,monkeypatch,count,mutation,reason):
    with pytest.raises(ValueError,match=reason):read_fixture(tmp_path,monkeypatch,count,mutation)
