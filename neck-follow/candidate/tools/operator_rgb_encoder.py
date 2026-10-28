"""One owned PNG process. Control, HTTP and clock readers run elsewhere."""
import multiprocessing as mp
from queue import Empty
import time

from teleop_v2.audited_latest import AuditedLatestSlot
from teleop_v2.decoded_rgb import DecodedRgbReceiver
from teleop_v2.encoded_rgb import EncodedRgb,EncodedRgbReceiver,PACKET_SLOT_BYTES
from teleop_v2.shared_slot import SharedFlag,LatestSharedSlot


def _encode_loop(receiver,output,expected,stop,ready,report,png_policy='adaptive_v1',media_codec='png_v1',image_detail=None,image_detail_directory=None):
    state=dict(received=0,encoded_bytes=0,failure=None)
    pixels=None
    if image_detail is not None:
        from teleop_v2.image_detail import PixelWriter
        pixels=PixelWriter(image_detail_directory,image_detail,("operator",))
    try:
        avc=None
        if media_codec!='png_v1':
            from teleop_v2.avc_bridge import IntraAvcEncoder
            avc=IntraAvcEncoder()
        ready.set()
        while not stop.is_set():
            try:frame=receiver.get_nowait()
            except Empty:
                time.sleep(.002);continue
            capture=frame.capture
            if (capture.model_hash!=expected['model'] or capture.mount_hash!=expected['mount'] or
                    capture.reference.profile_hash!=expected['profile']):
                raise ValueError('encoder_route_identity_mismatch')
            began=time.monotonic_ns();packet=frame.packet(png_policy=png_policy)if avc is None else avc.encode(frame);elapsed=time.monotonic_ns()-began
            encoded=EncodedRgb(frame,packet,elapsed)
            if pixels is not None:pixels.offer("operator",encoded)
            output.put_nowait(encoded)
            state['received']+=1;state['encoded_bytes']+=len(packet)
    except BaseException as error:
        state['failure']=type(error).__name__+':'+str(error)[:256]
        stop.set()
        raise
    finally:
        if pixels is not None:
            receipt=pixels.close()
            state["image_detail"]={key:receipt[key]for key in("schema","complete","writer_closed","overflow","failures","source_sha256")}
        ready.clear();report.put_nowait(state)


class OperatorRgbEncoder:
    def __init__(self,receiver,expected,*,png_policy='adaptive_v1',media_codec='png_v1',image_detail=None,image_detail_directory=None):
        if png_policy not in('adaptive_v1','unfiltered_v1'):raise ValueError('explicit_png_encoding_policy_required')
        if media_codec not in('png_v1','annexb_intra_h264_16m_v1'):raise ValueError('explicit_media_codec_required')
        from teleop_v2.lifetime import ensure_owned_scope,register_owned_child
        ensure_owned_scope()
        if type(receiver) is not DecodedRgbReceiver:
            raise ValueError('qualified_decoded_rgb_receiver_required')
        self.channel=AuditedLatestSlot('view_packet','rgb-packet',PACKET_SLOT_BYTES)
        self.stop=SharedFlag();self.ready=SharedFlag();self.report=None;self.closed=False;self._receiver_claimed=False
        self.process=None
        try:
            self.report=LatestSharedSlot(8192)
            self.process=mp.get_context('spawn').Process(target=_encode_loop,
                args=(receiver,self.channel,dict(expected),self.stop,self.ready,self.report,png_policy,media_codec,image_detail,image_detail_directory),daemon=True)
            self.process.start();register_owned_child(self.process,'operator-rgb-encoder')
        except BaseException:
            self.stop.set()
            if self.process is not None and self.process.pid is not None:
                self.process.join(.5)
                if self.process.is_alive():self.process.kill();self.process.join(.5)
            if self.report is not None:self.report.close()
            self.channel.close();raise

    def receiver(self):
        if self.closed or self._receiver_claimed:raise RuntimeError('one_encoded_rgb_reader_required')
        self._receiver_claimed=True
        return EncodedRgbReceiver(self.channel)

    def close(self):
        if self.closed:return {'already_closed':True}
        self.closed=True;self.stop.set();self.process.join(1)
        forced=self.process.is_alive()
        if forced:self.process.terminate();self.process.join(.5)
        if self.process.is_alive():self.process.kill();self.process.join(.5)
        try:state=self.report.get_nowait()
        except Empty:state=dict(failure='encoder_report_missing')
        state.update(pid=self.process.pid,alive=self.process.is_alive(),forced=forced,exit_code=self.process.exitcode,
                     packet_handoff=self.channel.evidence())
        self.report.close();self.channel.close()
        return state
