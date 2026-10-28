"""Full hash completion, including failures, must precede admission."""
import importlib.util,threading
from pathlib import Path
import pytest

path=Path(__file__).resolve().parents[3]/'operator-app/input_pins.py'
spec=importlib.util.spec_from_file_location('admission_pins',path);pins=importlib.util.module_from_spec(spec);spec.loader.exec_module(pins)


def test_slow_scan_allows_disarmed_work_but_cannot_admit_early(tmp_path,monkeypatch):
 source=tmp_path/'source';source.write_bytes(b'original')
 manifest=dict(files={str(source):pins.digest(source)})
 entered,release=threading.Event(),threading.Event();original=pins.verify
 def delayed(value):
  entered.set();assert release.wait(3);return original(value)
 monkeypatch.setattr(pins,'verify',delayed);task=pins.AdmissionVerification(manifest)
 try:
  assert entered.wait(2)
  with pytest.raises(TimeoutError):task.finish(.001)
  assert task.receipt['finished_ns']is None
  # Same-size mutation inside one filesystem clock tick must still fail.
  source.write_bytes(b'modified');release.set()
  with pytest.raises(RuntimeError,match='bytes_changed'):task.finish(2)
  assert task.close()['joined']
 finally:release.set();task.close()


def test_success_is_full_byte_verification_not_a_scheduling_receipt(tmp_path):
 source=tmp_path/'source';source.write_bytes(b'original');manifest=dict(files={str(source):pins.digest(source)})
 task=pins.AdmissionVerification(manifest)
 try:
  receipt=task.finish(2);assert receipt['complete']and receipt['joined']and receipt['finished_ns']>=receipt['started_ns']
 finally:task.close()
 source.write_bytes(b'modified');assert pins.verify(manifest)==[str(source)]


def test_verifier_exception_is_never_success(monkeypatch):
 def broken(value):raise OSError('injected_read_failure')
 monkeypatch.setattr(pins,'verify',broken);task=pins.AdmissionVerification(dict(files={}))
 try:
  with pytest.raises(RuntimeError,match='injected_read_failure'):task.finish(2)
 finally:task.close()
