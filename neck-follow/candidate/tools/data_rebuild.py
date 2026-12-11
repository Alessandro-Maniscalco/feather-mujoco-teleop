"""Prototype data-process reconstruction, with no runtime/plant capability.

The executor must fence the old session and keep stepping its original plant.
It hands off only retired data owners. Binding a new registry/session/HTTP
bootstrap remains an executor-owner operation after this task returns.
"""
from dataclasses import dataclass,asdict,is_dataclass
from pathlib import Path
import json
import threading
import time

from teleop_v2.camera_mount import HEAD_MOUNT
from teleop_v2.loopback import LoopbackTransport
from teleop_v2.rendering import RenderWorker,StereoProfile
from operator_view import OperatorView
from owner_heap import FrozenHistory
from teleop_v2.shared_slot import SharedFlag


@dataclass(frozen=True)
class RetiredData:
    transport: LoopbackTransport
    renderer: RenderWorker
    view: object
    route_timeline: object
    route_metadata: dict
    actions_timeline: object=None

    def __post_init__(self):
        if(type(self.transport)is not LoopbackTransport or type(self.renderer)is not RenderWorker
                or self.view is not None and type(self.view)is not OperatorView
                or type(self.route_timeline)is not FrozenHistory or type(self.route_metadata)is not dict
                or self.actions_timeline is not None and type(self.actions_timeline)is not FrozenHistory):
            raise ValueError('retired_data_owners_only')


@dataclass(frozen=True)
class PreparedData:
    transport: LoopbackTransport
    renderer: RenderWorker
    browser_clock_epoch: str
    executor_period_ns: int
    started_ns: int
    completed_ns: int


class DataRebuild:
    """One finite background reconstruction; no callback can step the plant."""
    def __init__(self, output, *, xml, model_hash, browser_clock_epoch,
                 executor_period_ns, intent_window, retired=None, camera_mount=HEAD_MOUNT, render_profile=None,owner_ipc_policy=None,executor=None,control_lane_policy=None,action_handoff_policy=None,video_max_bitrate=3_000_000,image_detail=None,control_delivery_policy=None,control_binding=None,latency_profile_name="local-v1"):
        if type(video_max_bitrate)is not int or video_max_bitrate not in(3_000_000,8_000_000,12_000_000):
            raise ValueError('explicit_bounded_video_bitrate_required')
        from teleop_v2.owned_control import validate
        validate(control_delivery_policy,control_binding,browser_clock_epoch)
        self.control_delivery_policy,self.control_binding=control_delivery_policy,control_binding
        from teleop_v2.latency_profile import latency_profile
        self.latency_profile_name=latency_profile(latency_profile_name).name
        self.video_max_bitrate=video_max_bitrate
        self.image_detail=image_detail
        if owner_ipc_policy not in(None,'shared_frames_without_owner_feeders_v1'):raise ValueError('explicit_owner_ipc_policy_required')
        from teleop_v2.loopback import validate_control_lane,validate_action_handoff
        validate_action_handoff(action_handoff_policy);self.action_handoff_policy=action_handoff_policy
        validate_control_lane(control_lane_policy);self.control_lane_policy=control_lane_policy
        self.owner_ipc_policy=owner_ipc_policy
        if (type(xml)is not str or not xml or type(model_hash)is not str
                or type(browser_clock_epoch)is not str or not browser_clock_epoch
                or type(executor_period_ns)is not int or executor_period_ns<=0
                or type(intent_window)is not bool
                or retired is not None and type(retired)is not RetiredData):
            raise ValueError('data_rebuild_inputs')
        self.output=Path(output)
        self.camera_mount=camera_mount
        self.render_profile=StereoProfile()if render_profile is None else render_profile
        self.xml,self.model_hash=xml,model_hash
        self.browser_clock_epoch=browser_clock_epoch
        self.period_ns,self.intent_window=executor_period_ns,intent_window
        self.retired=retired
        self.owner_thread=threading.get_ident()
        self._drain_transport=None
        self._need_drain=False
        self._drain_done=False
        self._drain_error=None
        self.cancel=threading.Event()
        self._result=None
        self._taken=False
        self.cleanup_errors=[]
        self.thread=executor.submit(self._run) if executor is not None else threading.Thread(target=self._run,name='teleop-data-rebuild',daemon=True)
        if executor is None:self.thread.start()

    def _save(self,name,value):
        # Disk/native waits occur only in this data thread. No private room
        # credentials, exception messages or actuator object enter its output.
        with(self.output/name).open('x')as f:
            json.dump(value,f,indent=2,default=lambda x:asdict(x)if is_dataclass(x)else {'bytes_hex':x.hex()}if isinstance(x,bytes)else (_ for _ in ()).throw(TypeError(type(x).__name__)));f.write('\n')

    def _run(self):
        renderer=transport=None
        started=time.monotonic_ns()
        phase='retire'
        result=dict(phase='cancelled',started_ns=started)
        cleanup_errors=[]
        try:
            receipts=None
            if self.retired is not None:
                r=self.retired
                receipts={}
                # Stop producers while the original readers remain alive.
                # The actuator owner drains only its own terminal endpoints;
                # the view keeps its separate RGB/ACK reader until reap.
                try:
                    r.transport.request_close()
                    self._drain_transport=r.transport
                    self._need_drain=True
                    r.transport.wait_close()
                except BaseException as e:
                    cleanup_errors.append(dict(role='transport_wait',error_type=type(e).__name__))
                    raise
                # Quiescent producers precede reader retirement; finalization
                # still follows both. No pending original is discarded.
                if r.view is not None:
                    try:receipts['view']=r.view.close()
                    except BaseException as e:cleanup_errors.append(dict(role='view',error_type=type(e).__name__))
                try:
                    # Cancellation still needs the original reader's explicit
                    # handoff before any evidence/channel finalization.
                    while not self._drain_done:time.sleep(.002)
                    if self._drain_error is not None:
                        cleanup_errors.append(self._drain_error)
                    else:receipts['transport']=r.transport.finish_close()
                except BaseException as e:cleanup_errors.append(dict(role='transport',error_type=type(e).__name__))
                try:receipts['renderer']=r.renderer.close()
                except BaseException as e:cleanup_errors.append(dict(role='renderer',error_type=type(e).__name__))
                receipts['cleanup_errors']=cleanup_errors
                receipts['route_metadata']=r.route_metadata
                receipts['timeline']=r.route_timeline.receipt()
                receipts['route_rows']=list(r.route_timeline)
                if r.actions_timeline is not None:
                    receipts['actions_timeline']=r.actions_timeline.receipt()
                    receipts['action_rows']=list(r.actions_timeline)
                self.retired=None
            phase='output'
            self.output.mkdir(parents=True,exist_ok=False)
            if receipts is not None:self._save('retired-data.json',receipts)
            if cleanup_errors:raise RuntimeError('retired_data_cleanup_incomplete')
            if self.cancel.is_set():return
            phase='renderer'
            renderer=RenderWorker(self.xml,self.model_hash,self.render_profile,camera_mount=self.camera_mount)
            if self.cancel.is_set():return
            phase='transport'
            transport=LoopbackTransport(self.output/'transport',
                frame_source=renderer.export_frame_channel(),
                executor_period_ns=self.period_ns,decoded_rgb=True,video_max_bitrate=self.video_max_bitrate,
                browser_clock_epoch=self.browser_clock_epoch,intent_window=self.intent_window,owner_ipc_policy=self.owner_ipc_policy,control_lane_policy=self.control_lane_policy,
                **(dict(latency_profile_name=self.latency_profile_name) if self.latency_profile_name!='local-v1' else {}),
                **(dict(control_delivery_policy=self.control_delivery_policy,control_binding=self.control_binding)if self.control_delivery_policy is not None else{}),
                **dict((dict(action_handoff_policy=self.action_handoff_policy)if self.action_handoff_policy is not None else{}),**(dict(image_detail=self.image_detail)if self.image_detail is not None else{})))
            if self.cancel.is_set():return
            completed=time.monotonic_ns()
            self._save('prepared.json',dict(started_ns=started,completed_ns=completed,
                renderer_pid=renderer.process.pid,transport_pid=transport.process.pid,
                broker_pid=transport.server.pid,model_hash=self.model_hash,
                render_profile_hash=renderer.profile.identity,
                video_max_bitrate=self.video_max_bitrate,
                executor_period_ns=self.period_ns,browser_clock_epoch=self.browser_clock_epoch,
                action_handoff_policy=self.action_handoff_policy))
            # One publication under the interpreter lock, with no growing
            # queue and no mutex wait in the executor's polling method.
            result=PreparedData(transport,renderer,self.browser_clock_epoch,
                                      self.period_ns,started,completed)
            renderer=transport=None
        except BaseException as e:
            result=dict(phase=phase,error_type=type(e).__name__,
                              started_ns=started,failed_ns=time.monotonic_ns())
        finally:
            for role,part in [('transport',transport),('renderer',renderer)]:
                if part is None:continue
                try:part.close()
                except BaseException as e:cleanup_errors.append(dict(role=role,error_type=type(e).__name__))
            if cleanup_errors:result=dict(phase='cleanup',errors=cleanup_errors,started_ns=started,failed_ns=time.monotonic_ns())
            self.cleanup_errors=cleanup_errors
            self._result=result

    def pump(self):
        if threading.get_ident()!=self.owner_thread:
            raise RuntimeError('data_retirement_original_owner_only')
        if self._need_drain and not self._drain_done:
            try:self._drain_done=self._drain_transport.collect_close_events()
            except BaseException as e:
                self._drain_error=dict(role='terminal_reader',error_type=type(e).__name__)
                self._drain_done=True
        return self._drain_done

    def take(self):
        if self._taken or self._result is None or self.thread.is_alive():return None
        value=self._result
        self._taken=True
        return value

    def close(self,timeout_s=1):
        self.cancel.set()
        deadline=time.monotonic()+timeout_s
        while self.thread.is_alive()and time.monotonic()<deadline:
            self.pump();self.thread.join(min(.005,max(0,deadline-time.monotonic())))
        if self.thread.is_alive():
            return dict(complete=False,reason='data_thread_not_quiescent')
        if not self._taken and type(self._result)is PreparedData:
            r=self._result
            r.transport.close();r.renderer.close()
            self._taken=True
        if self.cleanup_errors:return dict(complete=False,reason='owned_data_cleanup_incomplete',errors=self.cleanup_errors)
        return dict(complete=True)


class ViewStart:
    """Start only the data consumer, without passing any actuator capability."""
    def __init__(self,receiver,assets,expected,control,*,native_ready,deadline_ns,expected_document=None,executor=None,image_detail_directory=None,lan=None):
        if(type(native_ready)is not SharedFlag or type(deadline_ns)is not int
                or deadline_ns<=time.monotonic_ns()):
            raise ValueError('finite_native_readiness_gate_required')
        self._result=None
        self._taken=False
        self.cancel=threading.Event()
        self.cleanup_errors=[]
        self.native_ready_observed_ns=None
        def run():
            view=None;result=None;phase='native_readiness'
            try:
                # A fresh endpoint must not publish into a pipe whose SDK
                # consumer has not started. Keep the plant/renderer running.
                while not native_ready.is_set():
                    if self.cancel.is_set():result=dict(phase='cancelled');return
                    if time.monotonic_ns()>=deadline_ns:raise TimeoutError('native_reader_readiness')
                    time.sleep(.01)
                if self.cancel.is_set():result=dict(phase='cancelled');return
                self.native_ready_observed_ns=time.monotonic_ns()
                phase='view'
                view=OperatorView(receiver,assets,expected,control=control,expected_document=expected_document,
                    **(dict(image_detail_directory=image_detail_directory)if image_detail_directory is not None else{}),
                    **(dict(lan=lan) if lan is not None else {}))
                if self.cancel.is_set():result=dict(phase='cancelled')
                else:result=view;view=None
            except BaseException as error:result=dict(phase=phase,error_type=type(error).__name__)
            finally:
                if view is not None:
                    try:view.close()
                    except BaseException as error:self.cleanup_errors.append(dict(role='view',error_type=type(error).__name__))
                self._result=result
        self.thread=executor.submit(run) if executor is not None else threading.Thread(target=run,name='teleop-view-start',daemon=True)
        if executor is None:self.thread.start()

    def take(self):
        if self._taken or self._result is None or self.thread.is_alive():return None
        self._taken=True;return self._result

    def close(self,timeout_s=1):
        self.cancel.set();self.thread.join(timeout_s)
        if self.thread.is_alive():return dict(complete=False,reason='view_thread_not_quiescent')
        if not self._taken and type(self._result)is OperatorView:
            self._result.close();self._taken=True
        return dict(complete=not self.cleanup_errors,errors=self.cleanup_errors)
