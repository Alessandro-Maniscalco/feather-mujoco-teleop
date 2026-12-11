"""Finite data-session recovery, while the original executor keeps stepping.

Only death of an exact owned child can enter this automatic path. Other data,
timing, measured-state and geometry failures remain latched. No worker receives
the runtime or plant. Reconnection creates a disarmed session, never a grab.
"""
import os,select,threading,time
from queue import Empty
from dataclasses import asdict
from browser_document import BrowserRejoin,document_epoch
from pathlib import Path

from teleop_v2.camera_mount import HEAD_MOUNT
from browser_actions import BrowserActions
from data_executor import DataExecutor
from teleop_v2.owned_control import ControlBinding
from data_rebuild import DataRebuild,PreparedData,RetiredData,ViewStart
from native_route import NativeRoute
from operator_view import OperatorView,client_identity
from owner_heap import FrozenHistory
from session_recovery import SessionRecovery,DataFailure
from body_session_recovery import BodySessionRecovery
from teleop_v2.body_runtime import BodyRuntime


class OwnedDataWatch:
    """pidfds stay bound to the originally created processes, including PID reuse."""
    def __init__(self,route,view):
        self.rows=[]
        try:
            for role,part in [('renderer',route.render.process),('transport',route.transport.process),
                              ('broker',route.transport.server),('operator',view.process),
                              ('operator',view.encoder.process)]:
                pid=part.pid
                fd=os.pidfd_open(pid)
                self.rows.append(dict(role=role,pid=pid,fd=fd,registered_ns=time.monotonic_ns()))
        except BaseException:self.close();raise

    def death(self):
        ready=select.select([row['fd']for row in self.rows],[],[],0)[0]
        for row in self.rows:
            if row['fd']in ready:
                return {k:v for k,v in row.items()if k!='fd'}|dict(observed_dead_ns=time.monotonic_ns())
        return None

    def close(self):
        for row in self.rows:os.close(row['fd'])
        self.rows=[]


class SessionData:
    """One owner thread; at most three rebuild attempts within the recovery gate."""
    def __init__(self,runtime,route,actions,view,output,assets,*,recovery_factory=None,disconnect_on_block=False):
        if(type(route)is not NativeRoute or type(actions)is not BrowserActions
                or type(view)is not OperatorView or route.runtime is not runtime
                or actions.runtime is not runtime or actions.route is not route):
            raise ValueError('owned_live_session_parts_required')
        client_identity(assets)
        self.runtime,self.route,self.actions,self.view=runtime,route,actions,view
        self.lan=getattr(view,'lan',None)
        self.recovery_factory=(recovery_factory if recovery_factory is not None else
            BodySessionRecovery if isinstance(runtime,BodyRuntime) else SessionRecovery)
        if not callable(self.recovery_factory):raise ValueError('callable_recovery_factory_required')
        if type(disconnect_on_block)is not bool:raise ValueError('explicit_disconnect_on_block_required')
        self.disconnect_on_block=disconnect_on_block
        # Optical configuration belongs to the session, including while an
        # old data route is retired and no replacement route exists yet.
        self.camera_mount,self.render_profile=route.camera_mount,route.render.profile
        self.action_handoff_policy=getattr(route,'action_handoff_policy',None)
        self.video_max_bitrate=route.transport.video_max_bitrate
        self.output,self.assets=Path(output),assets
        self.owner_thread=threading.get_ident()
        self.watch=OwnedDataWatch(route,view)
        self.gate=None;self.builder=None;self.view_start=None;self.retired=None
        self.phase='active';self.closed=False;self.attempts=0;self.next_attempt_ns=0
        try:
            self.rows=FrozenHistory(max_records=4096,max_record_bytes=16384,max_total_bytes=16_777_216,name='data-session-events')
            self.recoveries=0;self.rebuild_generation=0
            self.document_epoch=None;self._next_pose_poll_ns=0
            self.data_executor=DataExecutor()
        except BaseException as error:
            try:self.watch.close()
            except BaseException as cleanup_error:error.add_note('watch cleanup failed: '+type(cleanup_error).__name__)
            raise

    def _owner(self):
        if threading.get_ident()!=self.owner_thread:raise RuntimeError('data_session_executor_owner_only')

    def _record(self,kind,**fields):
        self.rows.append(dict(kind=kind,observed_ns=time.monotonic_ns(),phase=self.phase,**fields))

    def _block(self,reason):
        self.phase='blocked';self._record('blocked',reason=reason)
        now=time.monotonic_ns()
        self.runtime.external_fault('data_recovery:'+reason,now)
        if getattr(self,'disconnect_on_block',False):
            s=self.runtime.supervisor
            if s.connected:s.disconnect(s.session_epoch,now)
            if self.route is not None:self.route.retired=True
        if self.actions is not None:self.actions.retire()
        if self.route is not None:self.route.retired=True

    def _begin(self,death):
        r=self.runtime
        if type(death)is BrowserRejoin:
            self.document_epoch=death.new_document
            if self.phase=='starting' and self._network_resume():
                if not self.gate.replace_disarmed_operator(death):
                    self._block('browser_rejoin_during_construction');return
            else:
                self.gate=self.recovery_factory(r,death)
            self._record('browser_rejoin',**asdict(death),old_session=self.gate.failure.session)
        else:
            self.gate=self.recovery_factory(r,DataFailure(death['role'],r.supervisor.session_epoch,
                                        death['pid'],death['observed_dead_ns']))
            self._record('owned_death',**death,old_session=self.gate.failure.session)
        self.actions.retire();self.route.retired=True
        # Permission loss also stops the old native producer immediately.
        # Keep its original readers alive and draining through measured rest.
        self.route.transport.request_close()
        metadata=dict(counts=dict(self.route.counts),capture_epoch=self.route.capture_epoch,
                      health_fault=self.route.health_fault,bootstrap=self.actions.bootstrap,
                      actions_counts=dict(self.actions.counts),selection=self.actions.selection.last,
                      undispatched_control_events=[{k:v for k,v in e.items()if k!='parsed_action'}
                                                   for e in self.route.control_events])
        self.retired=RetiredData(self.route.transport,self.route.render,self.view,
                                self.route.rows,metadata,self.actions.rows)
        self.watch.close();self.watch=None
        self.route=self.actions=self.view=None
        self.phase='waiting_rest';self.attempts=0;self.rebuild_generation+=1

    def _network_resume(self):
        return bool(getattr(self.runtime,'network_browser_resume',False))

    def poll(self,now_ns,*,controls_only=False):
        self._owner()
        if type(controls_only)is not bool:raise ValueError('explicit_controls_only_required')
        # The extra end-cycle read cannot construct a session or run an Enable
        # proof in the small admission slot. Ordinary cycle-start polling owns
        # startup/recovery. Existing enabled control actions retain FIFO order.
        if controls_only and(self.phase!='active'or not self.runtime.supervisor.operator_enabled):return
        try:self._poll(now_ns,controls_only=controls_only)
        except (ValueError,RuntimeError,OSError)as error:
            self._block('owner_adapter_'+type(error).__name__)

    def poll_controls(self,now_ns):
        self.poll(now_ns,controls_only=True)

    def poll_preview_health(self,now_ns):
        """Check losses and pump existing preview ingress without advancing recovery."""
        self._owner()
        if self.closed or self.phase!='active':return
        try:
            rejoin=self._document_notice(now_ns)
            death=self.watch.death()
            if death is not None:
                if rejoin is not None:self.document_epoch=rejoin.new_document
                self._begin(death);return
            if rejoin is not None:self._begin(rejoin);return
            packets,_=self.route.poll(now_ns,actions_only=now_ns<getattr(self.route,'next_capture_ns',float('inf')))
            self.actions.pump(packets)
        except (ValueError,RuntimeError,OSError) as error:
            self._block('preview_health_'+type(error).__name__)

    def poll_health(self,now_ns):
        """Fence owned death; selected handoffs also read bounded current input.

        Before each physics quantum, consume actions then at most one pose per
        arm under the original-overlap policy. No capture, decode, planning,
        Enable proof or recovery construction runs here. Legacy profiles keep
        their original health-only callback.
        """
        self._owner()
        if self.closed or self.phase!='active':return
        try:
            death=self.watch.death()
            if death is not None:self._begin(death);return
            dispatcher=getattr(getattr(self,'actions',None),'dispatcher',None)
            if (getattr(dispatcher,'handoff_witness_policy',None)!='overlapping_original_true_edges_v1'
                    or not self.runtime.supervisor.operator_enabled):return
            # A document/context loss is irreversible before any queued pose.
            rejoin=self._document_notice(now_ns)
            if rejoin is not None:self._begin(rejoin);return
            period=getattr(self.runtime,'ordinary_ingress_period_ns',None)
            current=now_ns if period is None else time.monotonic_ns()
            ordinary=period is None or current>=getattr(self,'_next_pose_poll_ns',0)
            if ordinary:
                if period is not None:self._next_pose_poll_ns=current+period
                packets,_=self.route.poll(current,inputs_only=True)
            else:
                # The same sole reader consumes ALL control messages in FIFO
                # order, including every false-state edge and priority Stop.
                # Only ordinary newest arm-pose slot reads wait for their gate.
                packets,_=self.route.poll(current,actions_only=True)
            if packets or self.route.control_events:self.actions.pump(packets)
            else:self.actions.poll_clock()
            if period is not None and ordinary:
                death=self.watch.death()
                if death is not None:self._begin(death);return
                rejoin=self._document_notice(time.monotonic_ns())
                if rejoin is not None:self._begin(rejoin);return
                # Ordinary parsing/admission can be expensive. A Stop/loss
                # arriving DURING it is consumed before the runtime's final
                # fresh authority fence and the next physical interval.
                packets,_=self.route.poll(time.monotonic_ns(),actions_only=True)
                if self.route.control_events:self.actions.pump(packets)
                else:self.actions.poll_clock()
        except (ValueError,RuntimeError,OSError)as error:
            self._block('owner_adapter_'+type(error).__name__)

    def _document_notice(self,now_ns):
        rejoin=None
        for _ in range(2):
            try:event=self.view.take_document_event()
            except Empty:break
            read_ns=time.monotonic_ns()
            if(type(event)is not dict or event.get('session')!=self.runtime.supervisor.session_epoch
                    or event.get('pid')!=self.view.process.pid):
                raise ValueError('owned_browser_document_notice_required')
            if event.get('kind')=='bound':
                if set(event)!={'kind','session','pid','document','observed_ns'} or self.document_epoch not in(None,event['document']):
                    raise ValueError('retired_browser_document_binding')
                document_epoch(event['document'])
                if type(event['observed_ns'])is not int or not 0<=event['observed_ns']<=read_ns:
                    raise ValueError('browser_document_notice_time')
                self.document_epoch=event['document']
                self._record('browser_document_bound',document_observed_ns=event['observed_ns'],**{k:v for k,v in event.items()if k not in('kind','observed_ns')})
            elif event.get('kind')=='rejoin':
                if(set(event)!={'kind','session','pid','old_document','new_document','last_seen_ns','requested_ns'}
                        or event['old_document']!=self.document_epoch or rejoin is not None):
                    raise ValueError('retired_browser_document_rejoin')
                rejoin=BrowserRejoin(event['session'],event['pid'],read_ns,
                    event['old_document'],event['new_document'],event['last_seen_ns'],event['requested_ns'])
            else:raise ValueError('unknown_browser_document_notice')
        return rejoin

    def _poll(self,now_ns,*,controls_only=False):
        if self.closed or self.phase=='blocked':return
        if self.phase=='active':
            rejoin=self._document_notice(now_ns)
            death=self.watch.death()
            if death is not None:
                if rejoin is not None:self.document_epoch=rejoin.new_document
                self._begin(death)
            elif rejoin is not None:self._begin(rejoin)
            else:
                period=getattr(self.runtime,'ordinary_ingress_period_ns',None)
                if period is not None and not controls_only:self._next_pose_poll_ns=time.monotonic_ns()+period
                packets,_=(self.route.poll(now_ns,controls_only=True)if controls_only else self.route.poll(now_ns))
                self.actions.pump(packets)
                return
        if self.phase=='starting' and self._network_resume():
            self.gate.wait_for_operator(time.monotonic_ns(),self.route,self.view)
        if self.gate.phase=='blocked' or time.monotonic_ns()>=self.gate.deadline_ns:
            self._block('policy_or_rejoin_deadline');return
        if self.phase in('waiting_rest','backoff')and self.retired is not None:
            self.retired.transport.collect_close_events()
        if self.phase=='waiting_rest':
            if self.gate.advance_rest(now_ns):
                context=self.gate.begin_fresh_session(time.monotonic_ns())
                if context is not None:
                    self.phase='backoff';self.next_attempt_ns=now_ns+100_000_000
                    self._record('fresh_disarmed_session',**context)
            return
        if self.phase=='backoff':
            if now_ns<self.next_attempt_ns:return
            self.attempts+=1
            self.builder=DataRebuild(self.output/('recovery-'+str(self.rebuild_generation)+'-attempt-'+str(self.attempts)),
                xml=self.runtime.model.xml,model_hash=self.runtime.model.identity,
                camera_mount=self.camera_mount,render_profile=self.render_profile,
                owner_ipc_policy=self.runtime.profile.raw.get('owner_ipc_policy'),
                control_lane_policy=self.runtime.profile.raw.get('operator_control_lane_policy'),
                browser_clock_epoch=self.gate.new_clock,executor_period_ns=self.runtime.period_ns,
                **(dict(latency_profile_name=self.runtime.latency_profile.name) if getattr(getattr(self.runtime,'latency_profile',None),'name','local-v1')!='local-v1' else {}),
                **(dict(control_delivery_policy=self.runtime.profile.raw['operator_control_delivery_policy'],
                    control_binding=ControlBinding.from_runtime(self.runtime))
                    if self.runtime.profile.raw.get('operator_control_delivery_policy')is not None else{}),
                intent_window=self.runtime.profile.raw.get('operator_pose_history_policy')=='original_browser_intent_window_v1',
                retired=self.retired,executor=self.data_executor,video_max_bitrate=self.video_max_bitrate,
                **(dict(image_detail=self.runtime.profile.raw["operator_image_detail"])if "operator_image_detail"in self.runtime.profile.raw else{}),
                **(dict(action_handoff_policy=self.action_handoff_policy)if self.action_handoff_policy is not None else{}))
            self.phase='building';self._record('build_started',attempt=self.attempts);return
        if self.phase=='building':
            self.builder.pump();result=self.builder.take()
            if result is None:return
            self.retired=None
            if type(result)is not PreparedData:
                self._record('build_failed',result=result)
                if self.builder.cleanup_errors or self.attempts>=3:
                    self._block('data_construction_failed');return
                self.builder=None;self.phase='backoff'
                self.next_attempt_ns=now_ns+100_000_000*2**self.attempts
                return
            try:
                self.route=NativeRoute.from_prepared(self.runtime,result)
                self.actions=BrowserActions(self.runtime,self.route)
                if self._network_resume():self.document_epoch=None
                self.view_start=ViewStart(self.route.transport.claim_decoded_rgb_receiver(),self.assets,
                    dict(model=self.runtime.model.identity,mount=self.route.camera_mount,profile=self.route.render.profile.identity),
                    dict(bootstrap=self.actions.bootstrap,endpoint=self.route.transport.claim_operator_endpoint()),
                    native_ready=self.route.transport.ready,deadline_ns=self.gate.deadline_ns,expected_document=self.document_epoch,executor=self.data_executor,
                    **(dict(lan=self.lan) if getattr(self,'lan',None) is not None else {}),
                    **(dict(image_detail_directory=self.route.transport.output/"image-detail"/"operator")if "operator_image_detail"in self.runtime.profile.raw else{}))
            except (ValueError,RuntimeError,OSError)as error:
                # Ownership remains with the coordinator for terminal cleanup.
                if self.route is None:self.unbound_prepared=result
                self._block('prepared_bind_'+type(error).__name__);return
            self.phase='starting_view';self._record('data_bound',attempt=self.attempts)
        if self.phase=='starting_view':
            result=self.view_start.take()
            if result is not None:
                if type(result)is not OperatorView:self._block('view_construction_failed');return
                self.view=result;self.watch=OwnedDataWatch(self.route,self.view)
                self.phase='starting';self._record('view_bound',native_ready_observed_ns=self.view_start.native_ready_observed_ns,
                                                 view_pid=self.view.process.pid,encoder_pid=self.view.encoder.process.pid)
        if self.phase in('starting_view','starting'):
            rejoin=None if self.view is None else self._document_notice(now_ns)
            if rejoin is not None:
                if self._network_resume():self._begin(rejoin)
                else:self._block('browser_rejoin_during_construction')
                return
            if self.watch is not None and self.watch.death()is not None:
                self._block('new_data_child_exited');return
            packets,_=self.route.poll(now_ns);self.actions.pump(packets)
            if self.phase=='starting'and self.gate.admit_ready(self.route,self.view,time.monotonic_ns()):
                self.recoveries+=1;self.phase='active'
                self._record('ready_disarmed',new_session=self.gate.new_session,attempts=self.attempts)

    def feedback(self):
        self._owner()
        if not self.closed and self.phase not in('blocked','waiting_rest','backoff','building')and self.actions is not None:
            try:self.actions.feedback()
            except (ValueError,RuntimeError,OSError)as error:
                self._block('feedback_adapter_'+type(error).__name__)

    def close(self):
        """Terminal shutdown only, after the executor has ended its paced loop."""
        self._owner()
        if self.closed:return dict(already_closed=True)
        self.closed=True;receipts={}
        def close_part(name,callback):
            try:receipts[name]=callback()
            except BaseException as error:receipts[name]=dict(cleanup_error_type=type(error).__name__)
        if self.watch is not None:
            if getattr(self,'disconnect_on_block',False):close_part('watch',self.watch.close)
            else:self.watch.close()
            self.watch=None
        if self.route is not None:
            if getattr(self,'disconnect_on_block',False):close_part('request_close',self.route.transport.request_close)
            else:self.route.transport.request_close()
        if self.view_start is not None:close_part('view_start',lambda:self.view_start.close(2))
        if self.route is not None:
            close_part('native_retirement',lambda:self.route.transport.wait_close(reader_progress=True))
        if self.view is not None:close_part('view',self.view.close)
        if self.route is not None:
            close_part('route',self.route.close)
        if hasattr(self,'unbound_prepared'):
            p=self.unbound_prepared;close_part('unbound_transport',p.transport.close);close_part('unbound_renderer',p.renderer.close)
        if self.builder is not None:close_part('builder',lambda:self.builder.close(8))
        if self.retired is not None and self.builder is None:
            p=self.retired
            if getattr(self,'disconnect_on_block',False):close_part('retired_request_close',p.transport.request_close)
            else:p.transport.request_close()
            close_part('retired_native_retirement',lambda:p.transport.wait_close(reader_progress=True))
            if p.view is not None:close_part('retired_view',p.view.close)
            close_part('retired_transport',p.transport.close);close_part('retired_renderer',p.renderer.close)
        close_part('data_executor',self.data_executor.close)
        receipts['events']=list(self.rows);receipts['event_retention']=self.rows.receipt()
        return receipts
