"""Owned operator HTTP adapter with PNG encoding in a separate owned process.

HTTP control/clock and cached packet serving never encode RGB. Both local media
handoffs preserve original capture identity/time; neither grants authority.
"""
from hashlib import sha256
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
import json
import multiprocessing as mp
from pathlib import Path
from queue import Empty,Full,Queue
import socket
import ssl
import sys
import threading
import time
from urllib.parse import urlsplit,parse_qs

from teleop_v2.decoded_rgb import DecodedRgbReceiver
from teleop_v2.worker_liveness import ProcessExitWatch
from teleop_v2.rgb_digest import rgb_digest
from teleop_v2.shared_slot import SharedFlag,LatestSharedSlot
from teleop_v2.priority_queue import PriorityFifo
from browser_document import BrowserDocumentLease,document_epoch

CLIENT_PROTOCOL='teleop-rgb-browser-v2'


def client_identity(assets,*,verify=True):
    """Compatibility/cache fence, not proof of remote code or authentication."""
    manifest=[(route,kind,sha256(data).hexdigest())
              for route,(data,kind) in sorted(assets.items()) if route!='/client-build.mjs']
    bundle=sha256(json.dumps(manifest,separators=(',',':')).encode()).hexdigest()
    module=('// Generated from the explicit served assets, excluding this module.\n'
            'export const CLIENT_PROTOCOL='+json.dumps(CLIENT_PROTOCOL)+';\n'
            'export const CLIENT_BUNDLE='+json.dumps(bundle)+';\n').encode()
    if verify and assets.get('/client-build.mjs')!=(module,'text/javascript'):
        raise ValueError('explicit_client_bundle_required')
    return dict(client_protocol=CLIENT_PROTOCOL,client_bundle=bundle),module


def _view_loop(receiver,assets,expected,port,stop,ready,report,control=None,encoder_pid=None,document_events=None,expected_document=None,journals=None,lan=None):
    from hmac import compare_digest
    from operator_lan import COOKIE, PAIR_PAGE
    origins=(lan.origin,) if lan else tuple(f'http://{host}:{origin_port}'
        for host in ('127.0.0.1','localhost') for origin_port in (port,17894))
    tls=lan.context() if lan else None
    state={'latest':None,'failure':None,'dependency_exit':None,'received':0,'served':0,'not_modified':0,
           'encoded_bytes':0,'encoding_ns':[],'encoding_samples_dropped':0,
           'deliveries':[],'delivery_evidence_dropped':0,'delivery_records':0}
    # HTTP handlers are concurrent producers. One bounded observer serializes
    # their immutable evidence into its single-writer ring. It never grants
    # control authority and performs no file IO in a handler or plant owner.
    delivery_queue=None if journals is None else Queue(128)
    delivery_stop=threading.Event();delivery_lock=threading.Lock()
    frame_changed=threading.Condition()
    ordinary_stream=threading.BoundedSemaphore(1)
    frame_stream=threading.BoundedSemaphore(1)
    def observe_delivery(row):
        with delivery_lock:
            state['delivery_records']+=1
            if journals is None:
                if len(state['deliveries'])<4096:state['deliveries'].append(row)
                else:state['delivery_evidence_dropped']+=1
                return
            row={**row,'observation_index':state['delivery_records']}
            if len(state['deliveries'])==64:state['deliveries'].pop(0)
            state['deliveries'].append(row)
            try:delivery_queue.put_nowait(json.dumps(row,separators=(',',':'),allow_nan=False).encode())
            except (Full,ValueError,TypeError):
                state['delivery_evidence_dropped']+=1;journals['deliveries'].note_failure()
    def archive_deliveries():
        try:
            while not delivery_stop.is_set() or not delivery_queue.empty():
                try:raw=delivery_queue.get(timeout=.01)
                except Empty:continue
                try:
                    if not journals['deliveries'].offer(raw):
                        with delivery_lock:state['delivery_evidence_dropped']+=1
                except Exception:
                    # Added feedback diagnostics are passive. Preserve the
                    # historical video-observer failure path below, while a
                    # feedback-only evidence failure merely marks incomplete.
                    if json.loads(raw).get('kind')!='feedback_stage':raise
                    with delivery_lock:state['delivery_evidence_dropped']+=1
                    try:journals['deliveries'].note_failure()
                    except Exception:pass
        except BaseException as error:
            journals['deliveries'].note_failure()
            state['failure']='delivery_observer:'+type(error).__name__+':'+str(error)[:256]
            ready.clear();stop.set()
    gateway=None
    identity=client_identity(assets)[0] if assets else None
    if control is not None:
        if identity is None:raise ValueError('control_client_bundle_required')
        from operator_gateway import OperatorGateway
        # Load the first-upgrade dependencies before publishing endpoint readiness.
        from operator_control_stream import POLICY as CONTROL_STREAM_POLICY,serve as serve_control_stream
        gateway=OperatorGateway(control,**(dict(feedback_failure_observer=journals['deliveries'].note_feedback_failure) if journals is not None and getattr(journals['deliveries'],'rolling',False) else {}))
        gateway.feedback_observer=observe_delivery
    lease=None if gateway is None else BrowserDocumentLease(gateway.bootstrap['stamp']['session_epoch'],
        document_events.put_nowait,expected_document=expected_document)
    # Only one immutable reference is exchanged between the reader and HTTP
    # threads. HTTP threads never touch the RGB shared slot or plant owner.
    def sample():
        try:
            while not stop.is_set() and state['dependency_exit'] is None:
                try:frame=receiver.get_nowait()
                except Empty:
                    time.sleep(.002);continue
                began=time.monotonic_ns();packet=frame.packet();ended=time.monotonic_ns()
                metadata=frame.metadata()
                if (metadata['capture']['model_hash']!=expected['model'] or
                        metadata['capture']['mount_hash']!=expected['mount'] or
                        metadata['capture']['reference']['profile_hash']!=expected['profile']):
                    raise ValueError('view_route_identity_mismatch')
                binding=rgb_digest(packet)
                if state['dependency_exit'] is not None:return
                with frame_changed:
                    state['latest']=(binding,packet,metadata)
                    frame_changed.notify_all()
                state['received']+=1;state['encoded_bytes']+=len(packet)
                encoding_ns=getattr(frame,'encoding_ns',ended-began)
                if journals is not None:
                    if not journals['encoding'].append({'reference':metadata['capture']['reference'],
                            'original_ns':metadata['capture']['source']['original_ns'],'encoding_ns':encoding_ns}):
                        state['encoding_samples_dropped']+=1
                    if len(state['encoding_ns'])==64:state['encoding_ns'].pop(0)
                    state['encoding_ns'].append(encoding_ns)
                elif len(state['encoding_ns'])<4096:state['encoding_ns'].append(encoding_ns)
                else:state['encoding_samples_dropped']+=1
        except BaseException as error:
            state['failure']=type(error).__name__+':'+str(error)[:256]
            ready.clear();stop.set()

    class Server(ThreadingHTTPServer):
        daemon_threads=True
        # Rebind our exact loopback address after active HTTP close/TIME_WAIT.
        # SO_REUSEPORT stays disabled; a live listener still prevents startup.
        allow_reuse_address=True
        request_queue_size=8
        def __init__(self,address,handler):
            self.slots=threading.BoundedSemaphore(8 if gateway is not None else 4)
            self.active=set();self.active_lock=threading.Condition()
            super().__init__(address,handler)
        def get_request(self):
            request,address=super().get_request()
            if tls is not None:
                try:request=tls.wrap_socket(request,server_side=True,do_handshake_on_connect=False)
                except OSError:
                    request.close();raise
            return request,address
        def process_request(self,request,address):
            # A client can receive its reply before that handler's finally
            # releases the slot. Bounded acceptor backpressure absorbs this
            # cleanup overlap without expanding concurrent handler capacity.
            if not self.slots.acquire(timeout=.05):
                self.shutdown_request(request);return
            with self.active_lock:self.active.add(request)
            try:super().process_request(request,address)
            except BaseException:
                with self.active_lock:self.active.discard(request);self.active_lock.notify_all()
                self.slots.release();raise
        def process_request_thread(self,request,address):
            try:super().process_request_thread(request,address)
            finally:
                with self.active_lock:self.active.discard(request);self.active_lock.notify_all()
                self.slots.release()
        def handle_error(self,request,address):
            if lan is not None and isinstance(sys.exception(),(ssl.SSLError,ConnectionError,TimeoutError)):
                return
            super().handle_error(request,address)
        def quiesce_handlers(self):
            with self.active_lock:
                for request in tuple(self.active):
                    try:request.shutdown(socket.SHUT_RDWR)
                    except OSError:pass
                return self.active_lock.wait_for(lambda:not self.active,timeout=.35)

    class Handler(BaseHTTPRequestHandler):
        protocol_version='HTTP/1.1'
        disable_nagle_algorithm=True
        def parse_request(self):
            if not super().parse_request():return False
            lengths=self.headers.get_all('Content-Length',[])
            if (self.headers.get_all('Transfer-Encoding') or len(lengths)>1 or
                    (self.command!='POST' and lengths not in ([],['0']))):
                self.reply(400);return False
            if lan is not None:
                origins_from_request=self.headers.get_all('Origin',[])
                if self.headers.get_all('Host',[])!=[lan.host] or origins_from_request not in ([],[lan.origin]):
                    self.reply(403);return False
                if self.path!='/pair' and not lan.paired(self.headers.get('Cookie')):
                    self.reply(401);return False
            return True
        def setup(self):
            self.request.settimeout(2)
            super().setup()
        def log_message(self,*args):pass
        def reply(self,status,data=b'',content_type='application/octet-stream',etag=None,cookie=None):
            if status>=400:self.close_connection=True
            self.send_response(status)
            if self.close_connection:self.send_header('Connection','close')
            self.send_header('Content-Type',content_type);self.send_header('Content-Length',str(len(data)))
            self.send_header('Cache-Control','no-store');self.send_header('X-Content-Type-Options','nosniff')
            self.send_header('Permissions-Policy','xr-spatial-tracking=(self), camera=(), microphone=()')
            if cookie is not None:self.send_header('Set-Cookie',cookie)
            if etag is not None:self.send_header('ETag',etag)
            self.end_headers()
            if data:self.wfile.write(data)
        def do_GET(self):
            if self.headers.get('Origin') not in (None,*origins):
                self.reply(403);return
            if lan is not None and self.path=='/pair':
                self.reply(200,PAIR_PAGE,'text/html');return
            parsed=urlsplit(self.path)
            if parsed.path=='/operator-ready' and gateway is not None and gateway.bootstrap.get('browser_resume') is True:
                if parsed.query or state['dependency_exit'] is not None or gateway.retired.is_set():
                    self.reply(503);return
                self.reply(204 if self.control_matches() else 409);return
            if gateway is not None and parsed.path in ('/control','/clock') and not self.control_matches():
                self.reply(409);return
            if state['dependency_exit'] is not None and parsed.path in ('/frame','/frame-stream','/control','/clock'):
                self.reply(503);return
            if parsed.path=='/control-stream' and gateway is not None:
                if (self.request_version!='HTTP/1.1' or parsed.query or gateway.bootstrap.get('ordinary_transport_policy')!=CONTROL_STREAM_POLICY or
                        self.headers.get('Origin') not in origins):
                    self.reply(403);return
                if state['dependency_exit'] is not None or not ordinary_stream.acquire(blocking=False):
                    self.reply(503);return
                try:
                    def matches(headers):
                        if not(self.client_matches(headers) and headers.get('X-Teleop-Session-Epoch')==gateway.bootstrap['stamp']['session_epoch']):return False
                        try:return lease.touch(headers.get('X-Teleop-Document-Epoch'))
                        except (ValueError,Full):return False
                    serve_control_stream(self,gateway,matches,lambda:stop.is_set() or state['dependency_exit'] is not None or gateway.retired.is_set(),self.headers['Origin'])
                finally:ordinary_stream.release()
                return
            if parsed.path=='/control' and gateway is not None:
                self.reply(200,json.dumps(gateway.poll()).encode(),'application/json');return
            if parsed.path=='/frame-stream':
                from operator_frame_stream import POLICY,serve
                if (gateway is None or gateway.bootstrap.get('frame_transport_policy')!=POLICY or parsed.query or
                        not self.control_matches()):self.reply(409);return
                if not frame_stream.acquire(blocking=False):self.reply(503);return
                def delivered(row):
                    if row['completed']:state['served']+=1
                    observe_delivery(row)
                try:
                    serve(self,lambda:state['latest'],frame_changed,
                        lambda:stop.is_set()or state['dependency_exit']is not None or gateway.retired.is_set(),
                        self.control_matches,delivered)
                except (OSError,ValueError):pass
                finally:frame_stream.release()
                return
            if parsed.path=='/frame':
                wait=self.headers.get('X-Teleop-Frame-Wait-Ms')
                if wait not in (None,'40'):self.reply(400);return
                wanted=self.headers.get('If-None-Match')
                with frame_changed:
                    if wait=='40':
                        frame_changed.wait_for(lambda:stop.is_set()or state['dependency_exit']is not None or
                            state['latest']is not None and state['latest'][0]!=wanted,timeout=.04)
                    latest=state['latest']
                if wait=='40' and(stop.is_set()or state['dependency_exit']is not None):self.reply(503);return
                if latest is None:self.reply(204);return
                binding,packet,meta=latest
                if self.headers.get('If-None-Match')==binding:
                    state['not_modified']+=1;self.reply(304,etag=binding);return
                started=time.monotonic_ns();completed=False
                try:
                    self.reply(200,packet,etag=binding);completed=True;state['served']+=1
                finally:
                    observe_delivery({'started_ns':started,'finished_ns':time.monotonic_ns(),
                        'packet_sha256':binding,'reference':meta['capture']['reference'],
                        'original_ns':meta['capture']['source']['original_ns'],'bytes':len(packet),'completed':completed})
                return
            if parsed.path=='/clock':
                # Qualified same-host route only. A remote operator gateway
                # must relay/compose the robot's clock proof, never substitute
                # its own monotonic origin for that robot's source clock.
                received=time.monotonic_ns();query=parse_qs(parsed.query)
                sent=query.get('sent',[''])[0]
                if set(query)!={'sent'} or len(query['sent'])!=1 or not sent.isascii() or not sent.isdecimal() or len(sent)>19:
                    self.reply(400);return
                if gateway is not None:
                    try:value=gateway.clock(sent)
                    except (ValueError,Full,TimeoutError):self.reply(503);return
                    self.reply(200,json.dumps(value).encode(),'application/json');return
                self.reply(200,json.dumps({'epoch':'local-monotonic','localSent':sent,
                    'sourceReceived':str(received),'sourceSent':str(time.monotonic_ns()),
                    'lifetime':'1000000000'}).encode(),'application/json');return
            if parsed.path=='/session':
                self.reply(200,json.dumps({'expected':expected,'viewOnly':gateway is None,
                    **(identity or {}),
                    **({'bootstrap':gateway.bootstrap} if gateway is not None else {})}).encode(),'application/json');return
            item=assets.get(parsed.path)
            if parsed.query or item is None:self.reply(404);return
            self.reply(200,item[0],item[1])

        def client_matches(self,headers=None):
            headers=self.headers if headers is None else headers
            return (identity is not None and
                headers.get('X-Teleop-Client-Bundle')==identity['client_bundle'] and
                headers.get('X-Teleop-Client-Protocol')==identity['client_protocol'])

        def control_matches(self):
            if not(self.client_matches() and gateway is not None and
                self.headers.get('X-Teleop-Session-Epoch')==gateway.bootstrap['stamp']['session_epoch']):
                return False
            try:return lease.touch(self.headers.get('X-Teleop-Document-Epoch'))
            except (ValueError,Full):return False

        def do_POST(self):
            if lan is not None and self.path=='/pair':
                if (self.headers.get('Origin')!=lan.origin or self.headers.get('Content-Type')!='application/octet-stream' or
                        self.headers.get('Content-Length')!='64' or not compare_digest(self.rfile.read(64),lan.code.encode())):
                    self.reply(403);return
                self.reply(204,cookie=f'{COOKIE}={lan.code}; Path=/; Secure; HttpOnly; SameSite=Strict');return
            if gateway is None:self.reply(404);return
            if (self.headers.get('Origin') not in (None,*origins) or
                self.headers.get('Content-Type')!='application/octet-stream'):
                self.reply(403);return
            path=urlsplit(self.path)
            if path.query or path.path not in ('/clock-confirm','/control','/priority'):
                self.reply(404);return
            if not self.control_matches():self.reply(409);return
            if path.path=='/control' and gateway.bootstrap.get('ordinary_transport_policy')=='ordered-websocket-v1':
                self.reply(409);return
            if state['dependency_exit'] is not None:self.reply(503);return
            try:
                length=int(self.headers.get('Content-Length','0'))
                if not 1<=length<32768:raise ValueError('bounded_http_control_body')
                raw=self.rfile.read(length)
                if len(raw)!=length:raise ValueError('incomplete_http_control_body')
                if path.path=='/clock-confirm':gateway.confirm(raw);result=True
                else:result=gateway.send(json.loads(raw),priority=path.path=='/priority')
            except (ValueError,TypeError,Full):self.reply(400);return
            except TimeoutError:self.reply(503);return
            self.reply(200,json.dumps(result).encode(),'application/json')

    worker=threading.Thread(target=sample,name='decoded-rgb-reader',daemon=True)
    delivery_worker=None if journals is None else threading.Thread(target=archive_deliveries,name='delivery-journal-writer',daemon=True)
    control_worker=None if gateway is None else threading.Thread(target=gateway.run,args=(stop,),name='native-control-reader',daemon=True)
    server=None;encoder_watch=None
    try:
        if encoder_pid is not None:encoder_watch=ProcessExitWatch(encoder_pid)
        server=Server((lan.address if lan else '127.0.0.1',port),Handler);server.timeout=.05
        if delivery_worker is not None:delivery_worker.start()
        worker.start()
        if control_worker is not None:control_worker.start()
        ready.set()
        while not stop.is_set():
            if state['dependency_exit'] is not None:
                # Keep this owner alive and inert until its parent retires it.
                # The parent's process exit watch must observe the failed
                # encoder, not a secondary HTTP crash racing that observation.
                time.sleep(.002)
                continue
            if encoder_watch is not None and encoder_watch.dead():
                state['dependency_exit']={'role':'operator-rgb-encoder','pid':encoder_pid,
                                          'observed_ns':time.monotonic_ns()}
                state['failure']='RuntimeError:owned_rgb_encoder_exited'
                with frame_changed:
                    state['latest']=None;frame_changed.notify_all()
                ready.clear()
                continue
            server.handle_request()
    except BaseException as error:
        state['failure']=type(error).__name__+':'+str(error)[:256]
        raise
    finally:
        stop.set();ready.clear()
        with frame_changed:frame_changed.notify_all()
        if gateway is not None:gateway.retire()
        if encoder_watch is not None:encoder_watch.close()
        if server is not None:server.server_close()
        state['handlers_closed']=server is None or server.quiesce_handlers()
        if not state['handlers_closed']:
            state['failure']='http_handlers_not_quiescent'
            if journals is not None:journals['deliveries'].note_failure()
        if worker.ident is not None:worker.join(timeout=.5)
        if control_worker is not None:
            if control_worker.ident is not None:control_worker.join(timeout=.5)
            state['control']={'counts':gateway.counts,'failure':gateway.failure,'reader_closed':not control_worker.is_alive()}
        state['browser_document']=None if lease is None else lease.snapshot()
        if delivery_worker is not None:
            delivery_stop.set()
            if delivery_worker.ident is not None:delivery_worker.join(timeout=.5)
            state['delivery_observer_closed']=not delivery_worker.is_alive() and delivery_queue.empty()
            if not state['delivery_observer_closed']:
                journals['deliveries'].note_failure();state['failure']='delivery_observer_not_quiescent'
        state.pop('latest');state['reader_closed']=not worker.is_alive()
        report.put_nowait(state)


class OperatorView:
    def __init__(self,receiver,assets,expected,*,port=17890,control=None,expected_document=None,image_detail_directory=None,lan=None):
        from teleop_v2.lifetime import ensure_owned_scope,register_owned_child
        ensure_owned_scope()
        if expected_document is not None:
            document_epoch(expected_document)
            if control is None:raise ValueError('document_requires_control_owner')
        if type(receiver) is not DecodedRgbReceiver or port!=17890:
            raise ValueError('qualified_view_endpoint_required')
        if set(expected)!={'model','mount','profile'} or not all(type(x) is str and x for x in expected.values()):
            raise ValueError('view_session_identities_required')
        if (type(assets) is not dict or len(assets)>20 or any(type(k) is not str or not k.startswith('/')
                or type(v) is not tuple or len(v)!=2 or type(v[0]) is not bytes
                or len(v[0])>4_194_304 or type(v[1]) is not str for k,v in assets.items())):
            raise ValueError('bounded_explicit_view_assets_required')
        if assets:client_identity(assets)
        elif control is not None:raise ValueError('control_client_bundle_required')
        if control is not None:
            from teleop_v2.operator_link import OperatorEndpoint
            from teleop_v2.loopback import ActionSender
            if(type(control)is not dict or set(control)!={'bootstrap','endpoint'}
                    or type(control['endpoint'])is not OperatorEndpoint
                    or type(control['endpoint'].action_sender)is not ActionSender
                    or not control['endpoint'].action_sender.ready.is_set()):
                raise ValueError('native_control_reader_not_ready')
        self._stop=SharedFlag();self.ready=SharedFlag();self.report=LatestSharedSlot(4_194_304)
        self.closed=False;self.encoder=None;self.process=None
        self.document_events=None;self.journals=None
        self.lan=lan
        from operator_rgb_encoder import OperatorRgbEncoder
        try:
            from teleop_v2.journal_retention import current,make_journal
            if current()is not None:
                self.journals={name:make_journal('operator-view:'+name,16_777_216,32768,maximum_record_bytes=2048)
                    for name in ('encoding','deliveries')}
            self.document_events=PriorityFifo()
            png_policy='adaptive_v1'if control is None else control['bootstrap'].get('rgb_encoding_policy','adaptive_v1')
            media_codec='png_v1'if control is None else control['bootstrap'].get('media_codec','png_v1')
            options={}if png_policy=='adaptive_v1'else dict(png_policy=png_policy)
            if media_codec!='png_v1':options['media_codec']=media_codec
            if control is not None and control['bootstrap'].get('image_detail')is not None:
                options.update(image_detail=control['bootstrap']['image_detail'],image_detail_directory=image_detail_directory)
            self.encoder=OperatorRgbEncoder(receiver,expected,**options)
            self.process=mp.get_context('spawn').Process(target=_view_loop,
                args=(self.encoder.receiver(),assets,dict(expected),port,self._stop,self.ready,self.report,control,self.encoder.process.pid,self.document_events,expected_document,self.journals,lan),daemon=True)
            self.process.start();register_owned_child(self.process,'operator-rgb-view')
        except BaseException:
            self._stop.set()
            if self.process is not None and self.process.pid is not None:
                self.process.join(.5)
                if self.process.is_alive():self.process.kill();self.process.join(.5)
            if self.encoder is not None:self.encoder.close()
            if self.document_events is not None:self.document_events.close()
            if self.journals is not None:
                for journal in self.journals.values():journal.close()
            self.report.close();raise

    def take_document_event(self):
        return self.document_events.get_nowait()

    def close(self):
        if self.closed:return {'already_closed':True}
        self.closed=True;self._stop.set();self.process.join(1)
        forced=self.process.is_alive()
        if forced:self.process.terminate();self.process.join(.5)
        if self.process.is_alive():self.process.kill();self.process.join(.5)
        errors=[]
        def attempt(role,operation):
            try:
                return operation()
            except Exception as error:
                error.add_note('Operator view cleanup: '+role)
                errors.append(error)

        def read_report():
            try:
                return self.report.get_nowait()
            except Empty:
                return {'failure':'view_report_missing'}

        result=attempt('report read',read_report)
        if result is None:result={}
        result.update(pid=self.process.pid,alive=self.process.is_alive(),forced=forced,exit_code=self.process.exitcode)
        result['encoder']=attempt('encoder',self.encoder.close)
        result['document_notices']=attempt('document notices',self.document_events.receipt)
        if self.journals is not None:
            result['original_journals']={name:attempt(name+' snapshot',journal.snapshot)
                                         for name,journal in self.journals.items()}
            for name,journal in self.journals.items():
                attempt(name+' close',journal.close)
        attempt('document notices close',self.document_events.close)
        attempt('report close',self.report.close)
        if len(errors)==1:raise errors[0]
        if errors:raise ExceptionGroup('Operator view cleanup failed',errors)
        return result


def browser_assets(root,*,vendor_root=None):
    """Read only explicit application files; no model/scene geometry served."""
    root=Path(root);base=root/'operator/camera'
    names={'/':('index.html','text/html; charset=utf-8'),'/app.mjs':('app.mjs','text/javascript'),
        '/rgb-view.mjs':('rgb-view.mjs','text/javascript'),'/rgb-packet.mjs':('rgb-packet.mjs','text/javascript'),
        '/stereo-display.mjs':('stereo-display.mjs','text/javascript'),
        '/worker-rgb-decoder.mjs':('worker-rgb-decoder.mjs','text/javascript'),
        '/rgb-decode-worker.mjs':('rgb-decode-worker.mjs','text/javascript')}
    names['/avc-packet.mjs']=('avc-packet.mjs','text/javascript')
    names['/image-detail-capture.mjs']=('image-detail-capture.mjs','text/javascript')
    for name in ('control-wire.mjs','controller-mapping.mjs','control-client.mjs','control-http.mjs','control-owner.mjs','xr-input.mjs','bounded-history.mjs','latency-profile.mjs'):
        if (base/name).exists():names['/'+name]=(name,'text/javascript')
    result={route:((base/name).read_bytes(),kind) for route,(name,kind) in names.items()}
    if vendor_root is None:
        vendor=(root/'operator/preview/node_modules/three/build').resolve(strict=True)
        if not vendor.is_relative_to(root.resolve()):raise ValueError('three_vendor_outside_candidate')
        package=(vendor.parent/'package.json').resolve(strict=True)
        if not package.is_relative_to(root.resolve()):raise ValueError('three_package_outside_candidate')
        try:
            installed=json.loads(package.read_text())['version']
            locked=json.loads((root/'operator/preview/package-lock.json').read_text())['packages']['node_modules/three']['version']
        except (OSError,KeyError,TypeError,ValueError) as error:
            raise ValueError('three_version_lock_unavailable') from error
        if type(installed)is not str or installed!=locked:raise ValueError('three_version_lock_mismatch')
    else:vendor=Path(vendor_root)
    for name in ('three.module.js','three.core.js'):
        result['/vendor/'+name]=((vendor/name).read_bytes(),'text/javascript')
    _,module=client_identity(result,verify=False)
    result['/client-build.mjs']=(module,'text/javascript')
    return result
