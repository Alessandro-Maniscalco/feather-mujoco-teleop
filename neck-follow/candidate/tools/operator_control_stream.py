"""Bounded ordinary WebSocket lane; RFC6455 framing belongs to websockets17.2.

No retry, ACK synthesis, timestamp translation or robot authority lives here.
The existing gateway owns the sole ordered native writer and original receipts.
"""
import json
import select
from ssl import SSLSocket
from websockets.server import ServerProtocol
from websockets.http11 import Request
from websockets.datastructures import Headers
from websockets.frames import Opcode
from websockets.protocol import State

POLICY='ordered-websocket-v1'
SUBPROTOCOL='teleop-control-v1'
MAX_BYTES=32767

def serve(handler,gateway,matches,stopped,origin):
    protocol=ServerProtocol(origins=[origin],subprotocols=[SUBPROTOCOL],max_size=MAX_BYTES)
    request=Request(handler.path,Headers(handler.headers.raw_items()))
    protocol.receive_data(request.serialize())
    request,=protocol.events_received()
    response=protocol.accept(request)
    protocol.send_response(response)
    handler.close_connection=True
    def flush():
        for raw in protocol.data_to_send():
            if raw:handler.wfile.write(raw)
    flush()
    if response.status_code!=101:return
    authenticated=None;sequence=0;parts=bytearray()
    try:
        while not stopped() and protocol.state is State.OPEN:
            # An idle headset supplies no new authority. Keep its transport
            # available while the robot's original leases expire independently.
            # Waiting before read1 avoids poisoning BufferedReader on a socket
            # timeout; the bounded wait also observes owned shutdown while idle.
            if authenticated is not None:
                connection=handler.connection
                pending=isinstance(connection,SSLSocket) and connection.pending()
                if not pending and not select.select([connection],[],[],.1)[0]:continue
            raw=handler.rfile.read1(4096)
            if not raw:
                protocol.receive_eof();flush();return
            protocol.receive_data(raw)
            if protocol.state is not State.OPEN:
                flush();return
            for frame in protocol.events_received():
                if frame.opcode in (Opcode.PING,Opcode.PONG,Opcode.CLOSE):continue
                if frame.opcode not in (Opcode.TEXT,Opcode.CONT):raise ValueError('text_control_stream_required')
                parts.extend(frame.data)
                if not frame.fin:continue
                value=json.loads(parts.decode('utf-8'));parts.clear()
                if authenticated is None:
                    if type(value)is not dict or set(value)!={'headers'} or type(value['headers'])is not dict or len(value['headers'])!=4:
                        raise ValueError('explicit_stream_identity_required')
                    authenticated=value['headers']
                    if not matches(authenticated):raise ValueError('stream_authority_identity')
                    answer={'ready':True}
                else:
                    if not matches(authenticated) or stopped():raise ValueError('retired_stream_identity')
                    if type(value)is not dict or set(value)!={'request_id','packets'} or type(value['request_id'])is not int or value['request_id']!=sequence+1:
                        raise ValueError('ordered_stream_request_identity')
                    sequence=value['request_id']
                    # An authenticated receipt-only request creates no native input.
                    offered=[] if gateway.stream_ack_return and value['packets']==[] else gateway.send(value['packets'])
                    latest=gateway.feedback_snapshot(sequence)
                    # The browser wire decoder already bounds originals to1200
                    # bytes; never expand that packet/resource contract here.
                    if latest is not None and (type(latest)is not str or len(latest)>1600):
                        raise ValueError('bounded_browser_feedback_required')
                    answer={'request_id':sequence,'offered':offered,'feedback':latest}
                    if gateway.stream_ack_return:answer['acks']=gateway.stream_acks()
                    # 16 originals <=1200B (1600 base64), 128 printable sender
                    # chars (<=256 escaped), feedback <=1600B and 20 offers
                    # fit the existing32767B message ceiling; assert exact bytes.
                encoded=json.dumps(answer,separators=(',',':')).encode()
                if len(encoded)>MAX_BYTES:raise ValueError('bounded_stream_receipt_required')
                protocol.send_text(encoded)
                flush()
            flush()
    except (ValueError,TypeError,UnicodeError,TimeoutError,OSError) as error:
        if protocol.state is State.OPEN:
            # Fixed internal reasons only; never reflect packet/header contents.
            reason=str(error)
            known={'explicit_stream_identity_required','stream_authority_identity',
                'retired_stream_identity','ordered_stream_request_identity',
                'bounded_browser_feedback_required','text_control_stream_required',
                'bounded_stream_receipt_required','native_ack_return_failed',
                'explicit_stream_ack_return_policy_required',
                'native_input_offer_receipt_unavailable','bounded_control_batch_required',
                'control_packet_fields','control_packet_size','retired_operator_gateway',
                'original_window_capability_or_bounds','original_window_latest_binding'}
            detail=reason if reason in known else type(error).__name__
            protocol.send_close(1008,'control stream refused: '+detail);flush()
