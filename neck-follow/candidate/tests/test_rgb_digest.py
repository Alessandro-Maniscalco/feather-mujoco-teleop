from dataclasses import replace
from hashlib import sha256
import json,struct
import pytest
import teleop_v2.rgb_digest as module
from test_decoded_rgb import frame
from teleop_v2.encoded_rgb import EncodedRgb

@pytest.fixture(autouse=True)
def clean_cache():
    module._digest.cache_clear()
    yield
    module._digest.cache_clear()

def test_equal_content_reuses_digest_while_changed_immutable_content_recomputes(monkeypatch):
    actual=module._sha256;calls=[]
    def counted(data):calls.append(data);return actual(data)
    monkeypatch.setattr(module,'_sha256',counted)
    original=bytes(range(256))*1024
    assert module.rgb_digest(original)==sha256(original).hexdigest()
    equal=bytes(bytearray(original));assert equal is not original
    assert module.rgb_digest(equal)==sha256(equal).hexdigest()and len(calls)==1
    changed=original[:-1]+bytes([original[-1]^1])
    assert module.rgb_digest(changed)==sha256(changed).hexdigest()and len(calls)==2

@pytest.mark.parametrize('mutable',[bytearray(b'123'),memoryview(b'123')])
def test_mutable_or_aliased_input_cannot_be_cached(mutable):
    with pytest.raises(ValueError,match='bounded_immutable_rgb_digest_required'):module.rgb_digest(mutable)
    assert module._digest.cache_info().currsize==0

def test_cache_and_each_retained_value_are_bounded_and_evicted_values_stay_correct():
    values=[bytes([i])*module.MAX_DIGEST_INPUT_BYTES for i in range(7)]
    for value in values:assert module.rgb_digest(value)==sha256(value).hexdigest()
    assert module._digest.cache_info().currsize==4
    misses=module._digest.cache_info().misses
    assert module.rgb_digest(values[0])==sha256(values[0]).hexdigest()
    assert module._digest.cache_info().misses==misses+1 and module._digest.cache_info().currsize==4
    with pytest.raises(ValueError):module.rgb_digest(b'x'*(module.MAX_DIGEST_INPUT_BYTES+1))

def test_identical_pixels_never_replace_or_renew_original_capture_headers():
    first=frame();second=replace(frame(2),pixels=first.pixels)
    a,b=first.packet(),second.packet()
    def header(packet):
        size=struct.unpack('>I',packet[4:8])[0];return json.loads(packet[8:8+size])
    x,y=header(a),header(b)
    assert x['rgb']['rgba_sha256']==y['rgb']['rgba_sha256']==sha256(first.pixels).hexdigest()
    assert x['frame']['capture']['reference']['frame_id']==1 and y['frame']['capture']['reference']['frame_id']==2
    assert x['frame']['capture']['source']['original_ns']=='1000'and y['frame']['capture']['source']['original_ns']=='2000'
    assert a!=b
    valid=EncodedRgb(first,a,0)
    changed=replace(first,pixels=first.pixels[:-1]+bytes([first.pixels[-1]^1]))
    with pytest.raises(ValueError,match='encoded_rgb_original_binding'):replace(valid,frame=changed)
    wrong_time=replace(first,capture=replace(first.capture,source=replace(first.capture.source,original_ns=999)))
    with pytest.raises(ValueError,match='encoded_rgb_original_binding'):replace(valid,frame=wrong_time)
