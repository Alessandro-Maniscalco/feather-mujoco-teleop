"""Current source-backed G4 browser closure; no browser, owner or network."""
from pathlib import Path
import hashlib,os,sys
import pytest
HERE=Path(__file__).resolve().parent
CANDIDATE=Path(os.environ.get('TELEOP_MINIMAL_TEST_CANDIDATE',HERE.parent/'neck-follow/candidate')).resolve()
sys.path[:0]=[str(HERE),str(CANDIDATE/'tools'),str(CANDIDATE/'src')]
import g4_runner as runner
import operator_view
assert Path(runner.__file__).resolve()==HERE/'g4_runner.py'
assert Path(operator_view.__file__).resolve()==CANDIDATE/'tools/operator_view.py'
EXPECTED={'/','/app.mjs','/rgb-view.mjs','/rgb-packet.mjs','/stereo-display.mjs',
 '/worker-rgb-decoder.mjs','/rgb-decode-worker.mjs','/avc-packet.mjs','/image-detail-capture.mjs',
 '/control-wire.mjs','/controller-mapping.mjs','/control-client.mjs','/control-http.mjs',
 '/control-owner.mjs','/xr-input.mjs','/bounded-history.mjs','/latency-profile.mjs',
 '/vendor/three.module.js','/vendor/three.core.js','/client-build.mjs'}

@pytest.fixture(scope='module')
def assets():
 result,identity=runner.load_served_assets(CANDIDATE,CANDIDATE/'operator/preview/node_modules/three/build')
 assert set(result)==EXPECTED and identity['count']==20
 return result,identity

def test_current_real_assets_satisfy_exact_closure_and_every_hash(assets):
 original,identity=assets;runner.verify_browser_asset_closure(original)
 assert set(identity['routes'])==EXPECTED
 for name,(raw,ctype) in original.items():
  assert identity['routes'][name]=={'content_type':ctype,'sha256':hashlib.sha256(raw).hexdigest()}
 assert identity['client_bundle'] and identity['client_protocol'] and identity['client_build_sha256']

@pytest.mark.parametrize('missing',sorted(EXPECTED))
def test_each_missing_route_is_rejected(assets,missing):
 original,_=assets;bad=dict(original);bad.pop(missing)
 with pytest.raises(ValueError,match='exact_20_asset_browser_module_closure_required'):runner.verify_browser_asset_closure(bad)

def test_extra_route_is_rejected(assets):
 original,_=assets;bad=dict(original);bad['/extra.mjs']=(b'','text/javascript')
 with pytest.raises(ValueError,match='exact_20_asset_browser_module_closure_required'):runner.verify_browser_asset_closure(bad)

@pytest.mark.parametrize('route',['/app.mjs','/stereo-display.mjs','/vendor/three.core.js','/client-build.mjs'])
def test_changed_asset_fails_exact_bundle_or_after_identity(assets,route):
 original,first=assets;bad=dict(original);raw,ctype=bad[route];bad[route]=(raw+b'\n//changed',ctype)
 runner.verify_browser_asset_closure(bad)
 with pytest.raises(ValueError,match='explicit_client_bundle_required'):
  runner.served_asset_identity(bad,operator_view.client_identity)
 if route!='/client-build.mjs':
  _,rebuilt=operator_view.client_identity(bad,verify=False);bad['/client-build.mjs']=(rebuilt,'text/javascript')
  assert runner.served_asset_identity(bad,operator_view.client_identity)!=first
