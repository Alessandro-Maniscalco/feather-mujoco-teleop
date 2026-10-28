"""R04/R06: final fences cover the actual returned authorization horizon."""
from dataclasses import replace
import pytest
from test_guarded_actual_workload import configuration,context,prepared_rig,pending_head,prepare_interval

@pytest.mark.parametrize('retained_ns',(2_000_000,3_000_000,4_000_000))
def test_current_display_expiry_covers_retained_interval_horizon(configuration,context,monkeypatch,retained_ns):
    import teleop_v2.simple_body_runtime as module
    r=prepared_rig(configuration,context)
    try:
        head=pending_head(r);rt=r.runtime;now=r.now+1000
        monkeypatch.setattr(module.time,'monotonic_ns',lambda:now)
        assert r.s.execution_video_policy=='current_display_after_admission_v1'
        presentation=replace(r.s.presentation,valid_until_ns=now+3_000_000)
        assert r.s.present(presentation,'operator',r.s.session_epoch,now)
        assert r.s._execution_video_reason(head.frame,now+2_000_000)is None
        result=prepare_interval(rt,now+retained_ns,now,65_000_000,False,explicit=False,health_ingress=lambda at:None)
        boundary=result[3]
        valid=r.s._execution_video_reason(head.frame,boundary)is None
        assert valid==(retained_ns==2_000_000)
        assert valid or rt.body.mode('head')!='pursuit',{'returned_boundary_ns':boundary,'last_check_horizon_ns':now+2_000_000,'current_frame_valid_until_ns':presentation.valid_until_ns,'head_mode':rt.body.mode('head')}
    finally:r.close()
