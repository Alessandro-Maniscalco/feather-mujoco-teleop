"""Owned same-host qualification route. No physical camera/robot adapters.

The native worker owns all room/codec resources. Parent handoffs never await
network or media. A decoded reference is not a headset presentation witness.
"""
from __future__ import annotations

import asyncio
from collections import OrderedDict
from dataclasses import asdict, dataclass, is_dataclass
import hashlib
import json
import multiprocessing as mp
import os
from pathlib import Path
import queue
import re
import secrets
import shutil
import socket
import struct
import subprocess
import tempfile
import time

from .rendering import _offer_latest, RenderedFrame, FRAME_HANDOFF_HASH
from .transport import decode_intent, ParsedIntent
from .shared_slot import LatestSharedSlot, SharedFlag, AtomicValue, backend_receipt
from .atomic_queue import AtomicPipeQueue
from .priority_queue import PriorityFifo, PRIORITY_CAPACITY
from .audited_latest import AuditedLatestSlot
from .ingress_history import NativePoseWindow, POLICY as POSE_HISTORY_POLICY
from .capture_window import CaptureReceiptWindow, POLICY as CAPTURE_RECEIPT_POLICY


LATEST_NOTICE_CAPACITY = 4096
ACK_PENDING_CAPACITY = 512
XR_CONTROL_POLICY="xr90_burst64_v1"
NATIVE_ACTION_FRAME_POLICY='shared_native_action_frames_v1'


def resolve_server(path):
    """Resolve a trusted-launcher PATH choice before acquiring owned resources."""
    found = shutil.which(os.fspath(path))
    if found is None or not Path(found).is_absolute():
        raise RuntimeError('livekit_server_not_found_on_service_PATH')
    resolved = Path(found).resolve(strict=True)
    if not resolved.is_file() or not os.access(resolved, os.X_OK):
        raise RuntimeError('livekit_server_not_found_on_service_PATH')
    with resolved.open('rb') as stream:
        digest = hashlib.file_digest(stream, 'sha256').hexdigest()
    return {'path': str(resolved), 'sha256': digest}


def validate_action_handoff(policy):
    if policy is not None and(type(policy)is not str or policy!=NATIVE_ACTION_FRAME_POLICY):
        raise ValueError('explicit_native_action_handoff_policy_required')


def received_actions_channel(capacity,policy=None):
    """Same bounded original-message FIFO, synchronously published if selected."""
    validate_action_handoff(policy)
    if policy is not None:
        from .shared_frame_fifo import SharedFrameFifo
        return SharedFrameFifo(capacity)
    return AtomicPipeQueue(maxsize=capacity)


def validate_control_lane(policy):
    if policy not in(None,XR_CONTROL_POLICY):raise ValueError("explicit_control_lane_policy_required")


def control_channel_capacity(name,policy=None):
    """Finite ACK backlog for the qualified60Hz/500ms publication pause.

    Permission removal retains its own finite FIFO. More retained ACKs never
    renew original request timestamps or the client's200ms authority checks.
    """
    validate_control_lane(policy)
    if name in ("send_stop", "received_stop"):
        return PRIORITY_CAPACITY
    if name in ("send_acks", "received_acks"):
        return ACK_PENDING_CAPACITY
    if name in ("send_actions", "received_actions"):
        return 64 if policy is not None else 32
    raise ValueError("unknown_control_channel")


def offer_latest_notice(slot, value, counts, prefix):
    """One SPSC publication, with no producer-side consume or feeder race.

    Overwrites count writes before the reader acknowledges its copy. This is
    the existing raw replacement counter, not proof of message disposition.
    Oversize refusal preserves the previous complete notice.
    """
    before = slot.overwrites
    try:
        slot.put_nowait(value)
    except queue.Full:
        counts[prefix+"_dropped"] += 1
        return False
    counts[prefix+"_replaced"] += slot.overwrites-before
    return True


def control_poll_limit(executor_period_ns,policy=None):
    """Bounded drain for the approved10/20/30ms owner periods.

    One source frame contains eight ordinary control messages. A20ms owner
    interval can contain two frames;30ms retains16 per endpoint and32 total.
    At30ms this is1066.67 total ordinary messages/s against960 offered/s.
    Actual burst/capacity qualification is still required, not inferred here.
    The explicit XR policy uses32 per endpoint/64 total and64 action slots;
    default profiles retain their32-event handoff and queue capacities.
    """
    if type(executor_period_ns) is not int or executor_period_ns not in (10_000_000,20_000_000,30_000_000,40_000_000):
        raise ValueError("qualified executor period must be10ms,20ms or30ms")
    validate_control_lane(policy)
    if policy is not None:
        if executor_period_ns not in(30_000_000,40_000_000):raise ValueError("xr_control_requires_30ms_or_40ms_owner")
        return 32
    return 8 if executor_period_ns==10_000_000 else 16


@dataclass(frozen=True)
class ClientAckReceiver:
    """Sole client reader of native-authenticated ACK events, owned IPC only.

    The client core still validates sender, original request, body, age and
    generations. This performs exactly the old relay's envelope extraction,
    without a second queue or a detour through the actuator owner.
    """
    channel: object

    def get_nowait(self):
        event = self.channel.get_nowait()
        if type(event) is not dict or event.get("kind") != "ack" or type(event.get("data")) is not bytes:
            raise ValueError("invalid_owned_native_ack_event")
        return event.get("participant_id"), event["data"]


@dataclass(frozen=True)
class ActionSender:
    """Owned-process endpoint; no server/process ownership crosses this API."""
    ordinary: object
    priority: object
    stop: object
    ready: object

    def __call__(self, data):
        from .actions import decode_action, priority_action
        if self.stop.is_set(): raise RuntimeError("route closed")
        action = decode_action(data)
        if priority_action(action):
            try:
                self.priority.put_nowait(data)
                return True
            except queue.Full:
                return False
        try:
            self.ordinary.put_nowait(data)
            return True
        except queue.Full:
            return False


@dataclass(frozen=True)
class IntentSender:
    left: object
    right: object
    stop: object
    ready: object
    allow_window: bool = False

    def __call__(self, data):
        if self.stop.is_set(): raise RuntimeError("route closed")
        from .intent_window import MAGIC,newest
        if type(data) is bytes and data.startswith(MAGIC) and not self.allow_window:
            raise ValueError('original_intent_window_not_selected')
        wire = newest(data).wire
        return _offer_latest(self.left if wire.channel == "left" else self.right, data)


def _ports_free():
    held = []
    try:
        for protocol, ports in ((socket.SOCK_STREAM, (17880, 17881)),
                                (socket.SOCK_DGRAM, range(17882, 17892))):
            for port in ports:
                sock = socket.socket(socket.AF_INET, protocol)
                if protocol == socket.SOCK_STREAM:
                    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                sock.bind(("127.0.0.1", port))
                held.append(sock)
    finally:
        for sock in held:
            sock.close()


def _native_entry(config, channels, stop, data_stalls, log_path):
    # Redirect before native initialization; credentials never enter logs.
    with open(log_path, "a", buffering=1) as log:
        os.dup2(log.fileno(), 1)
        os.dup2(log.fileno(), 2)
        try:
            asyncio.run(_native_loop(config, channels, stop, data_stalls))
        except BaseException as exc:
            _offer_latest(channels["status"], {"kind": "error", "type": type(exc).__name__, "reason": str(exc)[:256]})
            raise


async def _native_loop(cfg, channels, stop, data_stalls):
    from livekit import api, rtc
    from livekit.rtc._proto.video_frame_pb2 import FrameMetadata
    from .transport import NativeProcessOwner, LiveKitOwner, close_room_owners
    from .media import CaptureStreamRegistry
    from .control_publish_trace import ControlPublishTrace
    from .control_batch import ACTION_TOPIC, ACK_TOPIC, LEGACY_ACTION_TOPIC, LEGACY_ACK_TOPIC, parse_actions, parse_acks, send_control
    from .owned_control import NativeControlIngress,ControlBinding,POLICY as OWNED_CONTROL,SDK,validate as validate_delivery,worker_current
    control_binding=cfg.get('control_binding')
    validate_delivery(cfg.get('control_delivery_policy'),control_binding,cfg.get('browser_clock_epoch'))
    publish_trace = ControlPublishTrace(journal=channels.get('control_publish_journal'),identity_timing=True)
    native = NativeProcessOwner()
    publisher, receiver = rtc.Room(), rtc.Room()
    owners = [LiveKitOwner(publisher), LiveKitOwner(receiver)]
    generations = [owner.callbacks.generation for owner in owners]
    subscribed = asyncio.Event()
    gate = CaptureStreamRegistry(120)
    reject_counts = {}
    counts = {"raw_decoder_events": 0, "eligible_decoder_events": 0, "unique_eligible_decoder_frames": 0,
              "source_frames_submitted": 0, "decoded_handoff_replaced": 0, "decoded_handoff_dropped": 0,
              "intent_handoff_replaced": 0, "intent_handoff_dropped": 0,
              "left_sent": 0, "right_sent": 0, "left_received": 0, "right_received": 0,
              "actions_received": 0, "acks_received": 0, "actions_sent": 0, "stops_sent": 0, "acks_sent": 0}
    if 'view_rgb' in channels:
        counts.update(rgb_handoff_replaced=0, rgb_handoff_dropped=0)
    seen_decoded = OrderedDict()
    operator_link = None
    if cfg.get('browser_clock_epoch') is not None:
        from .operator_link import NativeOperatorLink, CLOCK_REQUEST, CLOCK_REPLY, FEEDBACK
        operator_link = NativeOperatorLink(channels,cfg['browser_clock_epoch'],latency_profile_name=cfg.get('latency_profile_name','local-v1'))
    decode_timing = {"first_unique_ns": None, "last_unique_ns": None, "max_unique_gap_ns": 0}
    unidentified_decodes=[]
    unidentified_decodes_overflow=0
    from .media_receiver_trace import NativeReceiverTrace, receiver_stats
    receiver_trace=NativeReceiverTrace()
    receiver_tracks=[];receiver_video_stats=[]
    def handoff(name, value, prefix):
        return offer_latest_notice(channels[name], value, counts, prefix)
    def rejected(reason):
        reject_counts[reason] = reject_counts.get(reason, 0)+1
        _offer_latest(channels["status"], {"kind": "rejected", "reason": reason, "count": reject_counts[reason]})

    def token(identity):
        return api.AccessToken(cfg["key"], cfg["secret"]).with_identity(identity).with_grants(
            api.VideoGrants(room_join=True, room=cfg["room"], can_publish=True,
                            can_subscribe=True, can_publish_data=True)).to_jwt()

    def control_active():
        if cfg.get('control_delivery_policy') is None:return True  # SDK callbacks retain their own generation fence.
        return worker_current(stop,cfg['ready'],owners,generations,publisher,receiver,rtc.ConnectionState.CONN_CONNECTED)
    ingress=NativeControlIngress(channels,counts,rejected,publish_trace,operator_link,
        intent_window=cfg.get('intent_window',False),policy=cfg.get('control_delivery_policy'),
        binding=control_binding,active=control_active,worker_generation=generations)
    if cfg.get('control_delivery_policy') is not None:
        publish_trace.delivery_provenance=dict(ingress.provenance,binding=asdict(control_binding))

    @publisher.on("data_received")
    def on_data(packet):
        entry=time.monotonic_ns()
        if not owners[0].callbacks.current(generations[0]):return
        principal=None if packet.participant is None else packet.participant.identity
        ingress.operator(bytes(packet.data),packet.topic,principal,route=SDK,entry_ns=entry)

    @receiver.on("data_received")
    def on_ack(packet):
        entry=time.monotonic_ns()
        if not owners[1].callbacks.current(generations[1]):return
        principal=None if packet.participant is None else packet.participant.identity
        ingress.executor(bytes(packet.data),packet.topic,principal,route=SDK,entry_ns=entry)

    @receiver.on("track_subscribed")
    def on_track(track, publication, participant):
        if not owners[1].callbacks.current(generations[1]):
            return
        if participant is None or participant.identity != 'simulator':
            rejected('unattributed_video_track')
            return
        owners[1].retain(track, publication, participant)
        stream = rtc.VideoStream(track, capacity=1, format=rtc.VideoBufferType.RGBA)
        owners[1].streams.append(stream)
        stream_index=receiver_trace.subscribe()
        if len(receiver_tracks)<4:receiver_tracks.append(track)
        retiring=lambda:stop.is_set() or not owners[1].callbacks.current(generations[1])
        # SDK1.1.20's owned task is pinned: retain its terminal/error witness
        # before aclose/gather can erase the distinction from a live stall.
        sdk_task=getattr(stream,'_task',None)
        if isinstance(sdk_task,asyncio.Task):receiver_trace.watch(stream_index,'sdk_stream',sdk_task,retiring)
        async def consume():
            nonlocal unidentified_decodes_overflow
            async for event in stream:
                counts["raw_decoder_events"] += 1
                receiver_trace.received(stream_index,event)
                metadata = event.metadata
                capture = None if metadata is None or gate is None else gate.resolve(metadata.frame_id, metadata.user_data)
                if capture is None:
                    # Preserve the initiating evidence. Aggregate rejection
                    # counts cannot distinguish native startup output with no
                    # metadata from a later missing registered capture.
                    frame_id=None if metadata is None else metadata.frame_id
                    raw_time=None if metadata is None else metadata.user_data
                    if len(unidentified_decodes)<32:
                        unidentified_decodes.append(dict(observed_ns=time.monotonic_ns(),
                            metadata_present=metadata is not None,
                            frame_id=frame_id if type(frame_id)is int else None,
                            original_time_size=len(raw_time)if type(raw_time)is bytes else None,
                            original_time_hex=raw_time.hex()if type(raw_time)is bytes and len(raw_time)==8 else None,
                            source_frames_submitted=counts['source_frames_submitted'],
                            first_eligible_ns=decode_timing['first_unique_ns']))
                    else:unidentified_decodes_overflow+=1
                    rejected("decoded_without_capture_identity")
                    continue
                if (event.frame.width != capture.left.width + capture.right.width or
                        event.frame.height != capture.left.height or event.frame.height != capture.right.height):
                    rejected('decoded_raster_mismatch')
                    continue
                counts["eligible_decoder_events"] += 1
                decoded_ns = time.monotonic_ns()
                receiver_trace.accepted(stream_index,capture,decoded_ns)
                first_unique = metadata.frame_id not in seen_decoded
                if first_unique:
                    counts["unique_eligible_decoder_frames"] += 1
                    seen_decoded[metadata.frame_id] = None
                    if len(seen_decoded) > 120:
                        seen_decoded.popitem(last=False)
                    if decode_timing["first_unique_ns"] is None:
                        decode_timing["first_unique_ns"] = decoded_ns
                    if decode_timing["last_unique_ns"] is not None:
                        decode_timing["max_unique_gap_ns"] = max(decode_timing["max_unique_gap_ns"], decoded_ns-decode_timing["last_unique_ns"])
                    decode_timing["last_unique_ns"] = decoded_ns
                handoff("decoded", {"kind": "decoded", "reference": capture.reference,
                    "capture_ns": capture.source.original_ns, "decode_ns": decoded_ns,
                    "width": event.frame.width, "height": event.frame.height}, "decoded_handoff")
                if 'view_rgb' in channels and first_unique:
                    from .decoded_rgb import DecodedRgb
                    rgb=DecodedRgb(capture,bytes(event.frame.data),event.frame.width,event.frame.height,decoded_ns)
                    if pixel_writer is not None:pixel_writer.offer('native',rgb)
                    handoff('view_rgb',rgb,'rgb_handoff')
        task = asyncio.create_task(consume())
        receiver_trace.watch(stream_index,'consumer',task,retiring)
        owners[1].tasks.append(task)
        subscribed.set()

    pixel_writer=None
    if cfg.get("image_detail")is not None:
        from .image_detail import PixelWriter
        pixel_writer=PixelWriter(cfg["image_detail_directory"],cfg["image_detail"],("renderer","native"))
    source = track = None
    codecs = [];video_counters=[]
    async def heartbeat():
        while not stop.is_set():
            cfg["heartbeat"].value = time.monotonic_ns()
            channels["telemetry"].put_nowait({"sample_ns":time.monotonic_ns(),
                "native":dict(counts),"rejections":dict(reject_counts),
                "media_receiver":receiver_trace.snapshot()})
            await asyncio.sleep(.02)
    owners[1].tasks.append(asyncio.create_task(heartbeat()))
    try:
        await publisher.connect(cfg["url"], token("simulator"))
        await receiver.connect(cfg["url"], token("operator"))
        deadline = time.monotonic()+5
        while "operator" not in publisher.remote_participants or "simulator" not in receiver.remote_participants:
            if time.monotonic() > deadline:
                raise TimeoutError("authenticated receiver roster")
            await asyncio.sleep(.01)
        cfg["ready"].set()
        _offer_latest(channels["status"], {"kind": "ready", "pid": os.getpid(), "room": cfg["room"],**({"control_provenance":publish_trace.delivery_provenance}if cfg.get('control_delivery_policy')is not None else{})})
        async def send_arm(side):
            # Exactly one in-flight await and one latest pending item per arm.
            # A blocked arm sender cannot withhold the other arm or pixels.
            while not stop.is_set():
                try:
                    data = channels["send_"+side].get_nowait()
                except queue.Empty:
                    await asyncio.sleep(.002)
                    continue
                while data_stalls[side].is_set():
                    await asyncio.sleep(.01)
                try:
                    from .intent_window import MAGIC,TOPIC
                    topic=TOPIC if data.startswith(MAGIC) else "teleop.intent.v1"
                    if cfg.get('control_delivery_policy') is None:
                        await receiver.local_participant.publish_data(data,reliable=False,topic=topic)
                    elif not ingress.local_operator(data,topic):
                        raise ValueError('owned_control_intent_refused')
                    counts[side+"_sent"] += 1
                except Exception:
                    rejected("intent_publish_failed_"+side)
        for side in ("left", "right"):
            owners[1].tasks.append(asyncio.create_task(send_arm(side)))
        if operator_link is not None:
            async def send_operator_lane(channel, participant, topic):
                while not stop.is_set():
                    try:raw=channel.get_nowait()
                    except queue.Empty:
                        await asyncio.sleep(.002);continue
                    try:
                        if cfg.get('control_delivery_policy') is None:
                            await participant.publish_data(raw,reliable=True,topic=topic)
                        elif not (ingress.local_operator if topic==CLOCK_REQUEST else ingress.local_executor)(raw,topic):
                            raise ValueError('owned_control_operator_lane_refused')
                    except Exception:rejected('operator_link_publish_'+topic)
            for channel,participant,topic in (
                    (channels['clock_to_robot'],receiver.local_participant,CLOCK_REQUEST),
                    (operator_link.replies,publisher.local_participant,CLOCK_REPLY),
                    (channels['send_feedback'],publisher.local_participant,FEEDBACK)):
                owners[1].tasks.append(asyncio.create_task(send_operator_lane(channel,participant,topic)))
        # Stop has its own bounded in-flight sender and pending slot; it never
        # waits for an application action/ack publish. Underlying SCTP/network
        # delivery can still stall and is not claimed to be preemptible.
        for name, participant, topic, counter in (
                ("send_stop", receiver.local_participant, "teleop.stop.v1", "stops_sent"),
                ("send_actions", receiver.local_participant, ACTION_TOPIC, "actions_sent"),
                ("send_acks", publisher.local_participant, ACK_TOPIC, "acks_sent")):
            owners[1].tasks.append(asyncio.create_task(send_control(name, participant, topic, counter,
                channel=channels[name], stop=stop, fault=cfg.get("control_stalls", {}).get(name),
                counts=counts, rejected=rejected, trace=publish_trace,
                delivery=None if cfg.get('control_delivery_policy')is None else
                    ingress.local_executor if name=='send_acks'else ingress.local_operator)))
        start = time.monotonic_ns()
        dimensions = None
        capture_receipts = CaptureReceiptWindow()
        while not stop.is_set():
            try:
                frame = channels["frames"].get_nowait()
            except queue.Empty:
                await asyncio.sleep(.002)
                continue
            if (type(frame) is not RenderedFrame or type(frame.pixels) is not bytes or
                type(frame.width) is not int or type(frame.height) is not int or
                frame.width != frame.capture.left.width+frame.capture.right.width or
                frame.height != frame.capture.left.height or frame.height != frame.capture.right.height or
                len(frame.pixels)!=frame.width*frame.height*3):
                rejected("invalid_typed_render_frame")
                continue
            reference = frame.capture.reference
            if dimensions is not None and (frame.width, frame.height) != dimensions:
                rejected("raster_changed_requires_new_route")
                continue
            try:
                gate.register(frame.capture)
            except ValueError as error:
                rejected(str(error))
                continue
            if source is None:
                source = rtc.VideoSource(frame.width, frame.height)
                owners[0].sources.append(source)
                track = rtc.LocalVideoTrack.create_video_track("mujoco-stereo", source)
                owners[0].retain(track)
                options = rtc.TrackPublishOptions(source=rtc.TrackSource.SOURCE_CAMERA, simulcast=False,
                    video_codec=rtc.VideoCodec.H264,
                    video_encoding=rtc.VideoEncoding(max_framerate=40, max_bitrate=cfg['video_max_bitrate']))
                options.frame_metadata_features.extend([0, 1, 2])
                owners[0].retain(await publisher.local_participant.publish_track(track, options))
                await asyncio.wait_for(subscribed.wait(), 5)
                dimensions = (frame.width, frame.height)
            if cfg["direct_frames"]:
                channels["capture"].put_nowait(capture_receipts.notice(
                    frame.receipt(), time.monotonic_ns()))
            source.capture_frame(rtc.VideoFrame(frame.width, frame.height, rtc.VideoBufferType.RGB24, frame.pixels),
                timestamp_us=(time.monotonic_ns()-start)//1000,
                metadata=FrameMetadata(frame_id=reference.frame_id,
                    user_timestamp=frame.capture.source.original_ns//1000,
                    user_data=struct.pack(">Q", frame.capture.source.original_ns)))
            if pixel_writer is not None:pixel_writer.offer("renderer",frame,dict(native_codec="H264",native_bitrate=cfg["video_max_bitrate"],submitted_ns=time.monotonic_ns()))
            counts["source_frames_submitted"] += 1
        if track is not None:
            stats = await asyncio.wait_for(track.get_stats(), 2)
            codecs = [row.codec.codec.mime_type for row in stats if row.HasField("codec")]
            # Media-only counters from the owned track; never archive raw
            # transport stats, endpoint addresses, credentials or identities.
            video_counters=[]
            for row in stats:
                if len(video_counters)>=4:break
                if not row.HasField('outbound_rtp'):continue
                stream=row.outbound_rtp
                if stream.stream.kind!='video':continue
                video_counters.append({key:(getattr(stream.outbound,key)if stream.outbound.HasField(key)else None)
                    for key in ('frames_encoded','frames_sent','frame_width','frame_height','target_bitrate','total_encode_time','total_packet_send_delay')})
        # Diagnostic request only after source submission stops, before owned
        # handles close. No new periodic request, queue or control-loop await.
        for remote_track in receiver_tracks:
            receiver_video_stats.append(await receiver_stats(remote_track))
    finally:
        if cfg.get('control_delivery_policy')is not None:ingress.retire()
        if pixel_writer is not None:pixel_writer.close()
        await close_room_owners(owners)
        native.close(owners)
        publish_trace.save_after_close(cfg["control_publish_trace_path"])
        # All producer callbacks are quiescent. Publish their actual final
        # counters independently of the heartbeat that stopped before drain.
        channels["telemetry"].put_nowait({"sample_ns":time.monotonic_ns(),
            "native":dict(counts),"rejections":dict(reject_counts),
            "media_receiver":receiver_trace.snapshot(),"receiver_video_stats":receiver_video_stats})
        _offer_latest(channels["status"], {"kind": "closed", "original_ns":time.monotonic_ns(), "cleanup_phases": [owner.phases for owner in owners],
            "rejections": reject_counts, "codecs": codecs, "counts": counts, "decode_timing": decode_timing,
            "unidentified_decodes":unidentified_decodes,"unidentified_decodes_overflow":unidentified_decodes_overflow,
            "video_encoding":dict(max_bitrate=cfg['video_max_bitrate'],max_framerate=40,counters=video_counters),
            "media_receiver":receiver_trace.snapshot(),"receiver_video_stats":receiver_video_stats,
            **({'operator_link':operator_link.counts} if operator_link is not None else {}),
            **({'control_provenance':publish_trace.delivery_provenance}if cfg.get('control_delivery_policy')is not None else{})})


async def _delete_owned_room(room, key, secret):
    """Shutdown only; exact ephemeral room on this route's private server."""
    if type(room) is not str or re.fullmatch(r"route-[0-9a-f]{16}", room) is None:
        raise ValueError("owned route room identity required")
    from livekit import api
    import aiohttp
    client = api.LiveKitAPI("http://127.0.0.1:17880", api_key=key, api_secret=secret,
                           timeout=aiohttp.ClientTimeout(total=2), failover=False)
    try:
        try:
            await asyncio.wait_for(client.room.delete_room(api.DeleteRoomRequest(room=room)), 2)
            return "deleted"
        except api.TwirpError as error:
            if error.code == api.TwirpErrorCode.NOT_FOUND:
                return "already_absent"
            raise
    finally:
        await client.aclose()


class LoopbackTransport:
    """Same-host test route, one owned server and one owned native child.

    Use only for the explicitly authorized local qualification route. The
    constructor refuses occupied ports. Parent poll/offer calls are nonblocking.
    """
    def __init__(self, evidence_dir, *, server_path="livekit-server", frame_source=None, executor_period_ns=10_000_000, decoded_rgb=False, browser_clock_epoch=None, intent_window=False,owner_ipc_policy=None,control_lane_policy=None,action_handoff_policy=None, control_delivery_policy=None, control_binding=None,video_max_bitrate=3_000_000,image_detail=None,latency_profile_name="local-v1"):
        from .latency_profile import latency_profile
        self.latency_profile_name=latency_profile(latency_profile_name).name
        if self.latency_profile_name!='local-v1' and browser_clock_epoch is None:raise ValueError('wan_profile_requires_browser_clock')
        if type(video_max_bitrate)is not int or video_max_bitrate not in(3_000_000,8_000_000,12_000_000):
            raise ValueError('explicit_bounded_video_bitrate_required')
        self.video_max_bitrate=video_max_bitrate
        self.image_detail=image_detail
        if owner_ipc_policy not in(None,'shared_frames_without_owner_feeders_v1'):raise ValueError('explicit_owner_ipc_policy_required')
        from .owned_control import validate as validate_delivery
        validate_delivery(control_delivery_policy,control_binding,browser_clock_epoch)
        self.control_delivery_policy=control_delivery_policy
        self.control_binding=control_binding
        self.owner_ipc_policy=owner_ipc_policy
        validate_action_handoff(action_handoff_policy);self.action_handoff_policy=action_handoff_policy
        if action_handoff_policy is not None and(owner_ipc_policy!='shared_frames_without_owner_feeders_v1'or
                control_lane_policy!=XR_CONTROL_POLICY or executor_period_ns not in(30_000_000,40_000_000)):
            raise ValueError('native_action_frames_require_declared_30ms_owner_route')
        validate_control_lane(control_lane_policy);self.control_lane_policy=control_lane_policy
        self.control_handoff_capacity=64 if control_lane_policy is not None else 32
        if type(decoded_rgb) is not bool:
            raise ValueError('explicit_decoded_rgb_selection_required')
        if type(intent_window) is not bool or (intent_window and browser_clock_epoch is None):
            raise ValueError('original_intent_window_requires_browser_route')
        self.intent_window=intent_window
        if browser_clock_epoch is not None:
            from .transport import _identity
            _identity(browser_clock_epoch,'browser_clock_epoch')
        self.control_poll_limit = control_poll_limit(executor_period_ns,control_lane_policy)
        self.executor_period_ns = executor_period_ns
        self.server_executable = resolve_server(server_path)
        from .lifetime import ensure_owned_scope, register_owned_child, temporary_directory
        ensure_owned_scope()
        self.output = Path(evidence_dir)
        self.output.mkdir(parents=True, exist_ok=False)
        self.closed = False
        self.process = self.server = None
        self._private = temporary_directory(prefix="teleop-v2-route-")
        self._server_log = None
        _ports_free()
        cfg = {"key": "candidate-local", "secret": secrets.token_hex(32),
               "room": "route-"+secrets.token_hex(8), "url": "ws://127.0.0.1:17880",
               "control_publish_trace_path":str((self.output/"control-publish-spans.json").resolve())}
        self.room = cfg["room"]
        cfg['browser_clock_epoch']=browser_clock_epoch
        cfg['latency_profile_name']=self.latency_profile_name
        cfg['control_delivery_policy']=control_delivery_policy
        cfg['control_binding']=control_binding
        cfg['intent_window']=intent_window
        cfg['video_max_bitrate']=video_max_bitrate
        if image_detail is not None:
            cfg['image_detail']=image_detail;cfg['image_detail_directory']=str(self.output/'image-detail'/'native')
        # Ephemeral local-server authorization stays private and is never
        # included in receipts. Native death cannot clean up its own room.
        self._room_credentials = (cfg["key"], cfg["secret"])
        path = Path(self._private.name)/"server.yaml"
        path.write_text(f"port: 17880\nbind_addresses: [127.0.0.1]\nrtc:\n  tcp_port: 17881\n  port_range_start: 17882\n  port_range_end: 17891\n  use_external_ip: false\nkeys:\n  {cfg['key']}: {cfg['secret']}\nlogging:\n  level: warn\n")
        path.chmod(0o600)
        context = mp.get_context("spawn")
        self._stop = SharedFlag()
        self.heartbeat = AtomicValue()
        cfg["heartbeat"] = self.heartbeat
        self.ready = SharedFlag()
        cfg["ready"] = self.ready
        self.direct_frames = cfg["direct_frames"] = frame_source is not None
        self._ack_offer_rejections = 0
        self._direct_client_acks = False
        self._rgb_receiver_claimed = False
        self._operator_endpoint_claimed = False
        self._control_poll_started = False
        self._telemetry = {"sample_ns":None,"native":{},"rejections":{}}
        self.data_stalls = {side: SharedFlag() for side in ("left", "right")}
        self.control_stalls = {name: SharedFlag() for name in ("send_actions", "send_stop", "send_acks")}
        cfg["control_stalls"] = self.control_stalls
        self.channels = {"status": AtomicPipeQueue(maxsize=16)}
        # Each endpoint has one producer and one consumer. Pose source, native
        # receive callbacks and owner reads never compete as queue consumers.
        for name in ("send_left", "send_right", "received_left", "received_right", "decoded"):
            kind = "decoded" if name == "decoded" else "pose-wire" if name.startswith("send_") else "pose-event"
            capacity=POSE_HISTORY_POLICY["received_pose_slot_bytes"] if name.startswith("received_") else LATEST_NOTICE_CAPACITY
            self.channels[name] = AuditedLatestSlot(name, kind, capacity)
        for name in ("send_stop", "received_stop", "send_actions", "received_actions", "send_acks", "received_acks"):
            if name=='received_actions':
                self.channels[name]=received_actions_channel(control_channel_capacity(name,control_lane_policy),action_handoff_policy)
            elif name=='send_acks'and owner_ipc_policy is not None:
                from .shared_frame_fifo import SharedFrameFifo
                self.channels[name]=SharedFrameFifo(control_channel_capacity(name,control_lane_policy))
            else:self.channels[name] = PriorityFifo() if name in ("send_stop", "received_stop")else AtomicPipeQueue(maxsize=control_channel_capacity(name,control_lane_policy))
        self.channels["frames"] = frame_source if frame_source is not None else LatestSharedSlot(8_388_608)
        self.capture_receipt_policy = CAPTURE_RECEIPT_POLICY
        self.channels["capture"] = LatestSharedSlot(65_536)
        self.channels["telemetry"] = LatestSharedSlot(16_384)
        if decoded_rgb:
            from .decoded_rgb import SLOT_BYTES
            self.channels['view_rgb'] = AuditedLatestSlot('view_rgb', 'rgb-frame', SLOT_BYTES)
        if browser_clock_epoch is not None:
            self.channels['clock_to_robot']=AtomicPipeQueue(maxsize=8)
            for name in ('clock_to_browser','clock_proofs','send_feedback','view_feedback'):
                self.channels[name]=LatestSharedSlot(8192)
        from .journal_retention import current,make_journal
        if current()is not None:
            self.channels['control_publish_journal']=make_journal('native-control-publish:'+cfg['room'],16_777_216,32768,maximum_record_bytes=2048)
        try:
            self._server_log = (self.output/"server.log").open("w")
            self.server = subprocess.Popen([self.server_executable['path'], "--config", str(path), "--node-ip", "127.0.0.1"],
                stdout=self._server_log, stderr=subprocess.STDOUT)
            register_owned_child(self.server,"native-server")
            deadline = time.monotonic()+10
            while time.monotonic() < deadline:
                if self.server.poll() is not None:
                    raise RuntimeError("owned server failed startup")
                try:
                    with socket.create_connection(("127.0.0.1", 17880), timeout=.1):
                        break
                except OSError:
                    time.sleep(.02)
            else:
                raise TimeoutError("owned server startup")
            self.process = context.Process(target=_native_entry,
                args=(cfg, self.channels, self._stop, self.data_stalls, str(self.output/"native.log")), daemon=True)
            self.process.start()
            register_owned_child(self.process,"native-transport")
        except BaseException:
            self.close()
            raise

    def offer_frame(self, frame):
        if self.closed:
            raise RuntimeError("route closed")
        if self.direct_frames:
            raise RuntimeError("renderer owns sole frame writer")
        return _offer_latest(self.channels["frames"], frame)

    def offer_intent(self, data: bytes):
        if self.closed:
            raise RuntimeError("route closed")
        return self.intent_sender()(data)

    def intent_sender(self):
        return IntentSender(self.channels["send_left"],self.channels["send_right"],self._stop,self.ready,self.intent_window)

    def action_sender(self):
        return ActionSender(self.channels["send_actions"],self.channels["send_stop"],self._stop,self.ready)

    def offer_action(self, data: bytes):
        if self.closed:
            raise RuntimeError("route closed")
        return self.action_sender()(data)

    def offer_dispatch_ack(self, ack):
        """Local immutable dispatcher result; native sender encodes/validates."""
        from .actions import WireAck
        if self.closed: raise RuntimeError("route closed")
        if type(ack) is not WireAck: raise ValueError("local typed acknowledgment required")
        try:
            self.channels["send_acks"].put_nowait(ack)
            return True
        except queue.Full:
            self._ack_offer_rejections += 1
            return False

    def offer_ack(self, data: bytes):
        from .actions import decode_ack
        if self.closed:
            raise RuntimeError("route closed")
        decode_ack(data)
        try:
            self.channels["send_acks"].put_nowait(data)
            return True
        except queue.Full:
            self._ack_offer_rejections += 1
            return False

    def counters_snapshot(self):
        try:self._telemetry=self.channels["telemetry"].get_nowait()
        except queue.Empty:pass
        return {**self._telemetry,"parent_ack_offer_rejected":self._ack_offer_rejections}

    def claim_client_ack_receiver(self):
        """Transfer the sole read endpoint before any parent control polling.

        This transport retains allocation/cleanup ownership. The source must
        exit before transport.close(), as required by the existing lifecycle.
        """
        if self.closed or self._direct_client_acks or self._control_poll_started:
            raise RuntimeError("ack_receiver_requires_one_pre_poll_claim")
        self._direct_client_acks = True
        return ClientAckReceiver(self.channels["received_acks"])

    def claim_decoded_rgb_receiver(self):
        from .decoded_rgb import DecodedRgbReceiver
        if self.closed or self._rgb_receiver_claimed or 'view_rgb' not in self.channels:
            raise RuntimeError('rgb_receiver_requires_one_enabled_claim')
        self._rgb_receiver_claimed = True
        return DecodedRgbReceiver(self.channels['view_rgb'])

    def claim_operator_endpoint(self):
        from .operator_link import OperatorEndpoint
        if self.closed or self._operator_endpoint_claimed or 'clock_to_robot' not in self.channels:
            raise RuntimeError('one_enabled_operator_endpoint_required')
        ack=self.claim_client_ack_receiver()
        self._operator_endpoint_claimed=True
        return OperatorEndpoint(self.channels['clock_to_robot'],self.channels['clock_to_browser'],
            self.channels['view_feedback'],self.action_sender(),self.intent_sender(),ack)

    @property
    def control_provenance(self):
        if self.control_delivery_policy is None:return None
        return dict(policy=self.control_delivery_policy,binding=asdict(self.control_binding),
                    worker_pid=None if self.process is None else self.process.pid)

    def take_browser_clock_proof(self):
        return self.take_browser_clock_receipt().proof

    def take_browser_clock_receipt(self):
        from .operator_link import ClockExchange
        if 'clock_proofs' not in self.channels:raise RuntimeError('browser_clock_not_enabled')
        receipt=self.channels['clock_proofs'].get_nowait()
        if type(receipt) is not ClockExchange:raise ValueError('owned_native_clock_receipt_required')
        receipt.__post_init__()
        return receipt

    def offer_operator_feedback(self,raw):
        from .operator_link import feedback
        if self.closed or 'send_feedback' not in self.channels:raise RuntimeError('operator_link_unavailable')
        feedback(raw)
        self.channels['send_feedback'].put_nowait(raw)
        return True

    def poll(self, *, controls_only=False, inputs_only=False, actions_only=False):
        # The selected per-physics input read uses the current finite control
        # budget and one newest original pose per arm. Pixel/capture/status
        # lanes stay with the ordinary cycle reader; no second reader exists.
        import threading
        if type(controls_only) is not bool:raise ValueError('explicit_controls_only_required')
        if type(inputs_only)is not bool or (inputs_only and controls_only):
            raise ValueError('explicit_disjoint_input_poll_required')
        if type(actions_only)is not bool or actions_only and(controls_only or inputs_only):
            raise ValueError('explicit_disjoint_actions_poll_required')
        if getattr(self,'_close_drained',False):raise RuntimeError('native_reader_retired')
        current=threading.get_ident()
        if getattr(self,'_poll_owner_thread',current)!=current:raise RuntimeError('native_poll_owner_thread')
        self._control_poll_started = True
        rows = []
        control_remaining = min(8,self.control_handoff_capacity) if controls_only else self.control_handoff_capacity
        for name, limit in (("status", 16), ("received_stop", PRIORITY_CAPACITY), ("received_actions", self.control_poll_limit),
                            ("received_acks", self.control_poll_limit), ("received_left", 1), ("received_right", 1),
                            ("capture",1),("decoded", 1)):
            if actions_only and name not in ('received_stop','received_actions','received_acks'):
                continue
            if inputs_only and name in ('status','capture','decoded'):
                continue
            if controls_only and name in ('received_left','received_right','decoded'):
                continue
            if name == "received_acks" and getattr(self,"_direct_client_acks",False):
                continue  # Exactly one reader: the independently running client.
            control = name in ("received_stop", "received_actions", "received_acks")
            if control:
                limit = min(limit, control_remaining)
            for _ in range(limit):
                try:
                    rows.append(self.channels[name].get_nowait())
                except queue.Empty:
                    break
                if control:
                    control_remaining -= 1
        self._poll_owner_thread=current
        return rows

    def request_close(self):
        if self.closed:return False
        self.closed=True
        self._stop.set();self.ready.clear()
        self._close_waiter=None
        self._close_wait_receipt=None
        self._close_events=[]
        self._close_drained=False
        self._close_result=None
        self._close_finisher=None
        return True

    def wait_close(self,timeout_s=6,*,reader_progress=False):
        """Wait on data teardown, optionally progressing the ORIGINAL reader.

        The data worker leaves reader_progress false. Its owner pumps the
        same bounded collector concurrently. A synchronous owner may opt in:
        joining a producer before draining can strand its pipe feeder.
        """
        import threading
        if not self.closed:raise RuntimeError('close_not_requested')
        if type(reader_progress)is not bool:raise ValueError('explicit_reader_progress_required')
        current=threading.get_ident()
        if reader_progress and getattr(self,'_poll_owner_thread',current)!=current:
            raise RuntimeError('native_poll_owner_thread')
        if self._close_wait_receipt is not None:return self._close_wait_receipt
        if self._close_waiter is not None and self._close_waiter!=current:
            raise RuntimeError('one_close_waiter_required')
        self._close_waiter=current
        forced = False
        if self.process is not None:
            if reader_progress:
                deadline=time.monotonic()+timeout_s
                while self.process.is_alive()and time.monotonic()<deadline:
                    self.collect_close_events()
                    self.process.join(min(.01,max(0,deadline-time.monotonic())))
            else:self.process.join(timeout_s)
            forced = self.process.is_alive()
            if forced:
                self.process.terminate()
                self.process.join(2)
            if self.process.is_alive():
                self.process.kill()
                self.process.join(2)
            if self.process.is_alive():raise RuntimeError('native_termination_incomplete')
        room_cleanup = {"outcome": "server_not_running"}
        server_forced = False
        if self.server is not None and self.server.poll() is None:
            started = time.monotonic_ns()
            try:
                room_cleanup = {"outcome": asyncio.run(_delete_owned_room(self.room, *self._room_credentials))}
            except Exception as error:
                # Do not log API error strings/headers or authorization.
                room_cleanup = {"outcome": "failed", "error_type": type(error).__name__}
            finally:
                self._room_credentials = None
            room_cleanup["elapsed_ns"] = time.monotonic_ns()-started
            self.server.terminate()
            try:
                self.server.wait(timeout=5)
            except subprocess.TimeoutExpired:
                server_forced = True
                self.server.kill()
                self.server.wait(timeout=5)
        self._room_credentials = None

        self._close_wait_receipt=dict(native_forced=forced,server_forced=server_forced,room_cleanup=room_cleanup)
        return self._close_wait_receipt

    def collect_close_events(self):
        """One bounded original-reader batch; called while physics keeps ticking."""
        if not self.closed:raise RuntimeError('close_not_requested')
        if self._close_drained:return True
        rows=self.poll()
        if len(self._close_events)+len(rows)>1024:raise RuntimeError('terminal_event_capacity')
        self._close_events.extend(rows)
        if self._close_wait_receipt is not None and not rows:
            self._close_events=tuple(self._close_events)
            self._close_drained=True
        return self._close_drained

    def finish_close(self):
        """Snapshot/unlink only after the original reader has retired."""
        if not self._close_drained or self._close_wait_receipt is None:
            raise RuntimeError('original_reader_not_drained')
        if self._close_result is not None:return self._close_result
        import threading
        if self._close_finisher is not None:raise RuntimeError('one_close_finisher_required')
        self._close_finisher=threading.get_ident()
        forced=self._close_wait_receipt['native_forced']
        server_forced=self._close_wait_receipt['server_forced']
        room_cleanup=self._close_wait_receipt['room_cleanup']
        receipt = {"native_pid": None if self.process is None else self.process.pid,
            "native_exit_code": None if self.process is None else self.process.exitcode, "native_forced": forced,
            "server_pid": None if self.server is None else self.server.pid,
            "server_executable": getattr(self, 'server_executable', None),
            "server_exit_code": None if self.server is None else self.server.returncode,
            "server_forced": server_forced, "room_cleanup": room_cleanup,
            "direct_client_acks": self._direct_client_acks,
            "decoded_rgb_enabled": 'view_rgb' in self.channels,
            "browser_original_window_enabled":self.intent_window,
            "operator_endpoint_claimed": self._operator_endpoint_claimed,
            "decoded_rgb_receiver_claimed": self._rgb_receiver_claimed,
            "decoded_rgb_handoff": None if 'view_rgb' not in self.channels else self.channels['view_rgb'].evidence(),
            "events": list(self._close_events), "frame_handoff_overwrites": self.channels["frames"].overwrites,
            "direct_frames":self.direct_frames,"capture_handoff_overwrites":self.channels["capture"].overwrites,
            "capture_receipt_policy":getattr(self,"capture_receipt_policy",None),
            "executor_period_ns":self.executor_period_ns,"control_poll_limit":self.control_poll_limit,
            "control_handoff_capacity":self.control_handoff_capacity,
            "control_lane_policy":self.control_lane_policy,
            "owner_ipc_policy":getattr(self,'owner_ipc_policy',None),
            "ack_queue_backend":self.channels['send_acks'].receipt(),
            "action_handoff_policy":getattr(self,'action_handoff_policy',None),
            "received_action_queue_backend":self.channels['received_actions'].receipt(),
            "control_queue_capacities":{name:control_channel_capacity(name,self.control_lane_policy) for name in
                ("send_stop","received_stop","send_actions","received_actions","send_acks","received_acks")},
            "latest_notice_capacity_bytes":LATEST_NOTICE_CAPACITY,
            "received_pose_history_policy":POSE_HISTORY_POLICY,
            "latest_notice_overwrites":{name:self.channels[name].overwrites for name in
                ("send_left", "send_right", "received_left", "received_right", "decoded")},
            "latest_handoffs":{name:self.channels[name].evidence() for name in
                ("send_left", "send_right", "received_left", "received_right", "decoded")},
            "frame_handoff_hash":FRAME_HANDOFF_HASH,
            "counters_snapshot":self.counters_snapshot(),
            "shared_slot_backend": backend_receipt(), "small_queue_backend": self.channels["status"].receipt(),
            "priority_queue_backends":{name:self.channels[name].receipt() for name in ("send_stop","received_stop")}}
        if 'control_publish_journal'in self.channels:receipt['control_publish_journal']=self.channels['control_publish_journal'].snapshot()
        for name, channel in self.channels.items():
            if name=="frames" and self.direct_frames:continue  # Creator renderer closes/unlinks after consumer exits.
            channel.cancel_join_thread()
            channel.close()
        if self._server_log:
            self._server_log.close()
        self._private.cleanup()
        _ports_free()
        receipt["owned_ports_closed"] = True
        def json_value(value):
            if is_dataclass(value):
                return asdict(value)
            if isinstance(value, bytes):
                return {"hex": value.hex()}
            raise TypeError(type(value).__name__)
        (self.output/"cleanup.json").write_text(json.dumps(receipt, indent=2, default=json_value)+"\n")
        self._close_result=receipt
        return receipt

    def close(self,timeout_s=6):
        if not self.request_close()and self._close_result is not None:return {'already_closed':True}
        self.wait_close(timeout_s,reader_progress=True)
        for _ in range(1025):
            if self.collect_close_events():break
        else:raise RuntimeError('terminal_drain_capacity')
        return self.finish_close()
