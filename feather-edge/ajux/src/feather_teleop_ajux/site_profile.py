"""Strict file loader for the adapter's explicit, non-authorizing site values."""
import json
from pathlib import Path
from .site_contract import JointMap, SiteProfile


def load_site_profile(path):
    obj = json.loads(Path(path).read_text())
    if not isinstance(obj, dict) or obj.get('schema') != 'feather-sdk020-adapter-v1':
        raise ValueError('Wrong adapter profile schema')
    expected = {'schema','sdk_version','model_sha256','joints','maximum_observation_age_s',
                'maximum_clock_uncertainty_s','maximum_field_skew_s','maximum_joint_skew_s','gravity_owner'}
    if set(obj) != expected or not isinstance(obj['joints'],list):
        raise ValueError('Unexpected or missing adapter profile fields')
    try:
        joints = tuple(JointMap(**j) for j in obj['joints'])
        fields = {key:value for key,value in obj.items() if key not in ('schema','joints')}
        return SiteProfile(joints=joints, **fields)
    except (TypeError,KeyError) as exc:
        raise ValueError('Incomplete or malformed site profile, no hardware defaults substituted') from exc
