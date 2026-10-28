"""One current write plus one shared latest packet; unchanged decoder payloads."""
import socket,struct,time
POLICY='latest-packet-push-v1'
MAX_PACKET_BYTES=4_194_304

def serve(handler,latest,changed,stopped,matches,observe):
    # Bound kernel buffering as well as application retention. A slow consumer
    # may finish the current packet; next send always snapshots the latest state.
    handler.request.setsockopt(socket.SOL_SOCKET,socket.SO_SNDBUF,65536)
    handler.request.settimeout(.25)
    handler.close_connection=True
    handler.send_response(200)
    handler.send_header('Content-Type','application/x-teleop-frame-stream')
    handler.send_header('Transfer-Encoding','chunked')
    handler.send_header('Cache-Control','no-store')
    handler.send_header('X-Content-Type-Options','nosniff')
    handler.send_header('Connection','close');handler.end_headers()
    previous=None
    while not stopped() and matches():
        with changed:
            changed.wait_for(lambda:stopped()or latest()is not None and latest()[0]!=previous,timeout=.05)
            value=latest()
        if stopped()or not matches():return
        if value is None or value[0]==previous:continue
        binding,packet,metadata=value
        if type(packet)is not bytes or not 1<=len(packet)<=MAX_PACKET_BYTES:raise ValueError('bounded_original_frame_packet')
        started=time.monotonic_ns();completed=False
        try:
            prefix=struct.pack('!I',len(packet));size=len(packet)+4
            handler.wfile.write(format(size,'x').encode()+b'\r\n'+prefix+packet+b'\r\n')
            handler.wfile.flush();completed=True;previous=binding
        finally:
            observe(dict(started_ns=started,finished_ns=time.monotonic_ns(),packet_sha256=binding,
                reference=metadata['capture']['reference'],original_ns=metadata['capture']['source']['original_ns'],
                bytes=len(packet),completed=completed,transport=POLICY))
    # Close/retirement does not send cached packets or complete a partial frame.
