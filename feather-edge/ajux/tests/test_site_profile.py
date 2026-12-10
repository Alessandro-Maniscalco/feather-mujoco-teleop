import dataclasses
import importlib.util
import json
from pathlib import Path
import pytest
from feather_teleop_ajux.site_profile import load_site_profile

spec=importlib.util.spec_from_file_location('profile_fixture',Path(__file__).parents[2]/'handoff/dry_run.py')
fixture=importlib.util.module_from_spec(spec);spec.loader.exec_module(fixture)


def profile_file(tmp_path):
    profile,_=fixture.fixture();obj=dataclasses.asdict(profile)
    obj['schema']='feather-sdk020-adapter-v1'
    path=tmp_path/'profile.json';path.write_text(json.dumps(obj))
    return path,obj


def test_loads_explicit_complete_profile(tmp_path):
    path,_=profile_file(tmp_path)
    profile=load_site_profile(path)
    assert profile.sdk_version=='0.2.0' and len(profile.joints)==14


@pytest.mark.parametrize('fault',['null','missing','extra','version','limit','schema'])
def test_no_default_limits_or_version_guesses(tmp_path,fault):
    path,obj=profile_file(tmp_path)
    if fault=='null':obj['joints'][0]['velocity']=None
    elif fault=='missing':del obj['maximum_field_skew_s']
    elif fault=='extra':obj['execution_authorized']=True
    elif fault=='version':obj['sdk_version']='0.1.7'
    elif fault=='limit':obj['joints'][0]['effort']=0
    else:obj['schema']='another-schema'
    path.write_text(json.dumps(obj))
    with pytest.raises(ValueError):load_site_profile(path)
