"""Relocated qualification adapters bind the exact helper and reject drift."""
from pathlib import Path
import subprocess
import pytest
import route_qualification as route
import moving_endurance as moving
import route_endurance as pins

HERE=Path(__file__).resolve().parent
CANDIDATE=HERE.parent/'neck-follow/candidate'
DECODER=CANDIDATE/'operator/camera/control-wire.mjs'
assert Path(route.__file__).resolve()==HERE/'route_qualification.py'
assert Path(moving.__file__).resolve()==HERE/'moving_endurance.py'
assert Path(pins.__file__).resolve()==HERE/'route_endurance.py'
@pytest.mark.parametrize('adapt',[lambda s,o:route.adapt_browser(s,o,17891,CANDIDATE),lambda s,o:moving.adapt_browser(s,o,CANDIDATE)],ids=['route','moving'])
def test_adapter_relocates_exact_bound_helper_and_detects_drift(tmp_path,adapt):
 src=HERE/'qualification_browser.mjs';out=tmp_path/'browser.mjs';binding=adapt(src,out)
 helper=binding['park_readiness'];original=HERE/'park_readiness.mjs';copy=tmp_path/'park_readiness.mjs'
 assert helper['original']==pins.reference(original) and helper['generated']==pins.reference(copy)
 assert helper['control_wire']==pins.reference(DECODER)
 assert copy.read_bytes()==original.read_bytes().replace(b"'../neck-follow/candidate/operator/camera/control-wire.mjs'",("'"+DECODER.as_uri()+"'").encode())
 source={str(original.absolute()):pins.digest(original),str(src.absolute()):pins.digest(src),str(DECODER.absolute()):pins.digest(DECODER)}
 route.verify_browser_binding(binding,source)
 run=subprocess.run(['node','--input-type=module','-e',f"import {{createParkReadiness}} from '{copy.as_uri()}'; if(typeof createParkReadiness!=='function') process.exit(1)"],capture_output=True,text=True,timeout=10)
 assert run.returncode==0,run.stderr
 copy.write_bytes(copy.read_bytes()+b'\n// changed\n')
 with pytest.raises(ValueError,match='changed pinned file'):route.verify_browser_binding(binding,source)

@pytest.mark.parametrize('adapt',[lambda s,o:route.adapt_browser(s,o,17891,CANDIDATE),lambda s,o:moving.adapt_browser(s,o,CANDIDATE)],ids=['route','moving'])
def test_absent_or_unbound_helper_never_passes(tmp_path,adapt):
 source=tmp_path/'source';source.mkdir();src=source/'qualification_browser.mjs';src.write_bytes((HERE/'qualification_browser.mjs').read_bytes())
 with pytest.raises(ValueError,match='regular pinned file'):adapt(src,tmp_path/'browser.mjs')

def test_helper_reference_must_match_source_manifest(tmp_path):
 original=HERE/'qualification_browser.mjs';binding=route.adapt_browser(original,tmp_path/'browser.mjs',17891,CANDIDATE)
 with pytest.raises(ValueError,match='source manifest'):route.verify_browser_binding(binding,{str(original.absolute()):pins.digest(original)})

@pytest.mark.parametrize('adapt',[lambda s,o:route.adapt_browser(s,o,17891,CANDIDATE),lambda s,o:moving.adapt_browser(s,o,CANDIDATE)],ids=['route','moving'])
def test_original_helper_drift_and_missing_receipt_are_rejected(tmp_path,adapt):
 source=tmp_path/'source';source.mkdir();src=source/'qualification_browser.mjs';src.write_bytes((HERE/'qualification_browser.mjs').read_bytes())
 helper=source/'park_readiness.mjs';helper.write_bytes((HERE/'park_readiness.mjs').read_bytes())
 out=tmp_path/'browser.mjs';binding=adapt(src,out);snapshot={str(helper.absolute()):pins.digest(helper),str(src.absolute()):pins.digest(src),str(DECODER.absolute()):pins.digest(DECODER)}
 altered=dict(binding);altered.pop('park_readiness')
 with pytest.raises(ValueError,match='browser helper binding required'):route.verify_browser_binding(altered,snapshot)
 helper.write_bytes(helper.read_bytes()+b'\n// mutated original\n')
 with pytest.raises(ValueError,match='changed pinned file'):route.verify_browser_binding(binding,snapshot)

def test_historical_browser_without_helper_keeps_legacy_binding(tmp_path):
 original=tmp_path/'old.mjs';generated=tmp_path/'old-generated.mjs';original.write_text('legacy');generated.write_text('legacy adapted')
 route.verify_browser_binding(dict(original=pins.reference(original),generated=pins.reference(generated)),{})

def test_decoder_drift_and_missing_source_manifest_are_rejected(tmp_path):
    candidate=tmp_path/'candidate';decoder=candidate/'operator/camera/control-wire.mjs';decoder.parent.mkdir(parents=True)
    decoder.write_bytes(DECODER.read_bytes());src=HERE/'qualification_browser.mjs';out=tmp_path/'adapter.mjs'
    binding=route.adapt_browser(src,out,17891,candidate)
    source={str(src.absolute()):pins.digest(src),str((HERE/'park_readiness.mjs').absolute()):pins.digest(HERE/'park_readiness.mjs'),str(decoder.absolute()):pins.digest(decoder)}
    route.verify_browser_binding(binding,source)
    missing=dict(source);missing.pop(str(decoder.absolute()))
    with pytest.raises(ValueError,match='control-wire source manifest'):route.verify_browser_binding(binding,missing)
    decoder.write_bytes(decoder.read_bytes()+b'\n// changed decoder\n')
    with pytest.raises(ValueError,match='changed pinned file'):route.verify_browser_binding(binding,source)
