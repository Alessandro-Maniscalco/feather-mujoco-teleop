"""Owned synthetic source processes; protocol decisions remain in the cores.

Only trusted process-tree objects cross these bounded local channels. Native
send endpoints still validate external wire bytes. Parent reads make one
bounded shared-slot attempt; stopping a source cannot hold an executor lock.
"""
from dataclasses import replace
import multiprocessing as mp
import queue
import time

from scripted_actions import ScriptedActions
from scripted_operator import ScriptedOperator
from teleop_v2.atomic_queue import AtomicPipeQueue
from teleop_v2.shared_slot import LatestSharedSlot, SharedFlag


def _actions_loop(bootstrap, sender, hz, inputs, view, commands, priority, acks, snapshots, report, stop):
    client = ScriptedActions(bootstrap,sender,frequency_hz=hz,autostart=False)
    client.commands,client._stop_request,client.acks=commands,priority,acks
    deadline=time.monotonic_ns()
    failure=None
    try:
        while not stop.is_set():
            gate=getattr(sender,"ready",None)
            if gate is not None and not gate.is_set():
                time.sleep(.002)
                continue
            time.sleep(max(0.,(deadline-time.monotonic_ns())/1e9))
            if stop.is_set():break
            try:client._input_snapshot=inputs.get_nowait()
            except queue.Empty:pass
            try:client.set_presentation(view.get_nowait())
            except queue.Empty:pass
            client.sample()
            now=client._last_sample_ns
            snapshots.put_nowait((now,client.snapshot,client._input_snapshot,None))
            deadline+=client.period_ns
            if now-deadline>client.period_ns:deadline=now+client.period_ns
    except BaseException as error:
        failure=type(error).__name__+":"+str(error)[:256]
        snapshots.put_nowait((time.monotonic_ns(),client.snapshot,client._input_snapshot,failure))
    finally:
        receipt=client.close()
        receipt["failure"]=failure or receipt["failure"]
        report.put_nowait(receipt)


def _operator_loop(hz,sender,configuration,status,report,stop):
    operator=ScriptedOperator(hz,send=sender)
    pending=None
    try:
        while not stop.is_set():
            try:
                pending=configuration.get_nowait()
            except queue.Empty:pass
            gate=getattr(sender,"ready",None)
            if pending is not None and (gate is None or gate.is_set()):
                operator.configure(*pending)
                pending=None
            status.put_nowait((operator.counters_snapshot(),operator.failure))
            if operator.failure:break
            time.sleep(.002)
    finally:
        report.put_nowait(operator.close())


class _Owner:
    def _start(self,target,args):
        from teleop_v2.lifetime import ensure_owned_scope, register_owned_child
        ensure_owned_scope()
        self.closed=False
        self._closing=False
        self.process=mp.get_context("spawn").Process(target=target,args=args,daemon=True)
        try:
            self.process.start()
            register_owned_child(self.process,"scripted-source")
        except BaseException:
            for channel in self._channels:channel.close()
            raise

    def request_close(self):
        """Signal this owned source without waiting for it or reading its IPC.

        Request every producer's close before joining any of them: a slow
        first join must not leave another source filling an unpolled route.
        This lifecycle operation is distinct from a wire Stop action.
        """
        if self.closed or self._closing:return False
        self._closing=True
        self._stop.set()
        return True

    def _close(self):
        if self.closed:return {"already_closed":True}
        self.request_close()
        self.closed=True
        self.process.join(1)
        forced=self.process.is_alive()
        if forced:
            self.process.terminate();self.process.join(.25)
        if self.process.is_alive():
            self.process.kill();self.process.join(.5)
        try:receipt=self._report.get_nowait()
        except queue.Empty:receipt={"failure":"source_receipt_missing"}
        receipt.update(alive=self.process.is_alive(),source_pid=self.process.pid,
                       source_exit_code=self.process.exitcode,source_forced=forced)
        if forced:receipt["failure"]="owned_source_terminated"
        for channel in self._channels:
            channel.cancel_join_thread()
            channel.close()
        return receipt


class ProcessActions(_Owner):
    """Same action-client input API, with explicit bounded refresh().

    The parent core only validates and queues input commands. The child core
    alone samples60Hz, serializes wire messages, admits ACKs and grants anchors.
    Parent snapshots are filtered against newer local negative input edges.
    """
    def __init__(self,bootstrap,sender,*,frequency_hz=60.,ack_receiver=None):
        from teleop_v2.loopback import ClientAckReceiver
        if ack_receiver is not None and type(ack_receiver) is not ClientAckReceiver:
            raise ValueError("owned native ACK receiver required")
        self._direct_native_acks = ack_receiver is not None
        self._local=ScriptedActions(bootstrap,lambda _:False,frequency_hz=frequency_hz,autostart=False)
        self._inputs,self._view=LatestSharedSlot(8192),LatestSharedSlot(8192)
        self._commands,self._priority=AtomicPipeQueue(32),AtomicPipeQueue(1)
        self._acks=AtomicPipeQueue(128) if ack_receiver is None else ack_receiver
        self._snapshots,self._report=LatestSharedSlot(65536),LatestSharedSlot(16_777_216)
        self._channels=(self._inputs,self._view,self._commands,self._priority,self._snapshots,self._report)
        if ack_receiver is None:self._channels += (self._acks,)
        self._stop=SharedFlag()
        self._local.commands,self._local._stop_request,self._local.acks=self._commands,self._priority,self._acks
        self._snapshot=self._local.snapshot
        self._applied=self._local._input_snapshot
        self._sample_ns=None
        self._failure=None
        self._stop_generation_fence=None
        self._start(_actions_loop,(bootstrap,sender,frequency_hz,self._inputs,self._view,
            self._commands,self._priority,self._acks,self._snapshots,self._report,self._stop))

    def refresh(self):
        if not self.closed:
            try:
                self._sample_ns,self._snapshot,self._applied,self._failure=self._snapshots.get_nowait()
            except queue.Empty:pass
            if self.process.exitcode is not None and self._failure is None:
                self._failure="source_process_exited"
        key=(self._snapshot,self._local._input_snapshot,self._stop_generation_fence)
        old=getattr(self,"_filtered_key",None)
        if old is not None and old[0] is key[0] and old[1] is key[1] and old[2]==key[2]:
            return self._local.snapshot
        # Keep object references: identity cannot alias a newly allocated
        # snapshot after the old object is collected. Freshness remains in
        # authority(now)/presentation_ready(now), never in this cache key.
        self._filtered_key=key
        states,critical=self._local._input_snapshot
        applied,applied_critical=self._applied
        receipts=tuple(row for row in self._snapshot.states
                       if (row.pressed,row.edge_generation,row.edge_source_ns)==states[(row.kind,row.channel)])
        global_pending=states[("focus","global")]!=applied[("focus","global")] or critical!=applied_critical
        grants=tuple(grant for grant in self._snapshot.acquisitions if not global_pending and
            all(states[(kind,grant.channel)]==applied[(kind,grant.channel)] for kind in ("grip","tracking")))
        if self._stop_generation_fence is not None:
            if self._snapshot.stamp.stop_generation<=self._stop_generation_fence:grants=()
            else:self._stop_generation_fence=None
        self._local.snapshot=replace(self._snapshot,states=receipts,acquisitions=grants)
        return self._local.snapshot

    @property
    def snapshot(self):return self.refresh()

    @property
    def sample_ns(self):return self._sample_ns

    def counters_snapshot(self):
        """One bounded refresh; child sample time and parent capacity losses.

        Latest state/view overwrites are expected mailbox replacement and are
        reported separately. They are not command or ACK capacity rejection.
        """
        snapshot=self.refresh()
        return {"sample_ns":self._sample_ns,
                "child":{name:getattr(snapshot,name) for name in (
                    "sent","dropped","send_offer_rejected","local_command_rejected",
                    "pending_expired","accepted_acks","rejected_acks")},
                "parent":{"command_offer_rejected":self._local._command_offer_rejected,
                          "ack_offer_rejected":self._local._ack_offer_rejected,
                          "state_mailbox_overwrites":self._inputs.overwrites,
                          "presentation_mailbox_overwrites":self._view.overwrites}}

    @property
    def failure(self):
        self.refresh()
        return self._failure

    def set_state(self,*args,**kwargs):
        accepted=self._local.set_state(*args,**kwargs)
        if accepted:self._inputs.put_nowait(self._local._input_snapshot)
        return accepted

    def set_presentation(self,shown):
        accepted=self._local.set_presentation(shown)
        if accepted:self._view.put_nowait(shown)
        return accepted

    def request_calibrate(self,**kwargs):
        self.refresh()
        return self._local.request_calibrate(**kwargs)

    def request_grab(self,*args,**kwargs):
        self.refresh()
        return self._local.request_grab(*args,**kwargs)

    def request_stop(self,**kwargs):
        self.refresh()
        identity=self._local.request_stop(**kwargs)
        if identity is not None:self._stop_generation_fence=self._snapshot.stamp.stop_generation
        return identity

    def offer_ack(self,event):
        if self.closed:return False
        if self._direct_native_acks:
            # Never add a competing producer/relay to the directly read queue.
            self._local._ack_offer_rejected += 1
            return False
        return self._local.offer_ack(event)

    def request_close(self):
        self._local.stopped.set()
        return super().request_close()

    def close(self):
        self.request_close()
        counters=self.counters_snapshot()
        receipt=self._close()
        receipt["parent_counters"]=counters["parent"]
        receipt["direct_native_ack_receiver"]=self._direct_native_acks
        return receipt


class ProcessOperator(_Owner):
    """Native-route controller source; configure()/close() match the core.

    Packets go directly to the owned native send endpoint. poll() therefore
    returns no packets, as for ScriptedOperator constructed with send=.
    """
    def __init__(self,frequency_hz=60.,*,sender):
        if not 1<=frequency_hz<=120:raise ValueError("finite controller frequency required")
        self._configuration=LatestSharedSlot(32768)
        self._status,self._report=LatestSharedSlot(8192),LatestSharedSlot(2_097_152)
        self._channels=(self._configuration,self._status,self._report)
        self._stop=SharedFlag()
        self._failure=None
        self._sample_ns=None
        self._counters={"sample_ns":None,"sent":0,"send_offer_rejected":0,"timestamps_truncated":0,
            "suppressed_sampling_ticks":{"left":0,"right":0},"suppressed_ticks_truncated":0}
        self._start(_operator_loop,(frequency_hz,sender,self._configuration,self._status,self._report,self._stop))

    def configure(self,channels,presentation):
        if self.closed or self._closing:raise RuntimeError("source closed or closing")
        self._configuration.put_nowait((dict(channels),presentation))

    def refresh(self):
        if not self.closed:
            try:
                self._counters,self._failure=self._status.get_nowait()
                self._sample_ns=self._counters["sample_ns"]
            except queue.Empty:pass
            if self.process.exitcode is not None and self._failure is None:self._failure="source_process_exited"
        return self._failure

    @property
    def failure(self):return self.refresh()

    @property
    def sample_ns(self):return self._sample_ns

    def counters_snapshot(self):
        self.refresh()
        return {**self._counters,"parent_configuration_overwrites":self._configuration.overwrites}

    def poll(self):return []

    def close(self):return self._close()
