"""USB-local camera-preview login for a private same-LAN LiveKit fallback.

Loopback only, one camera-only room, no hardware or robot-control login. Private
configuration is a separate file; no credentials or request logs are emitted.
"""
import argparse
import datetime
import hmac
import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from livekit import api

ROOM = 'feather-carm-physical-preview'


def issue(config, request):
    if (not isinstance(request, dict) or set(request) != {'robot_id', 'password'}
            or request['robot_id'] != 'carm-preview'
            or not isinstance(request['password'], str)
            or not hmac.compare_digest(request['password'].encode(), config['operator_password'].encode())):
        raise ValueError('Preview authentication rejected')
    token = api.AccessToken(config['LIVEKIT_API_KEY'], config['LIVEKIT_API_SECRET'])
    token.with_identity('operator').with_ttl(datetime.timedelta(minutes=10))
    token.with_grants(api.VideoGrants(room_join=True, room=ROOM, can_publish=False,
                                   can_subscribe=True, can_publish_data=True))
    return dict(room=ROOM, token=token.to_jwt(), robot_id='carm-preview',
                livekit_url=config['LIVEKIT_URL'])


def server(config, port):
    required = {'LIVEKIT_API_KEY', 'LIVEKIT_API_SECRET', 'LIVEKIT_URL', 'operator_password'}
    if set(config) != required or any(not isinstance(v, str) or not v for v in config.values()):
        raise ValueError('Explicit private preview credentials required')
    if len(config['LIVEKIT_API_SECRET']) < 32 or not config['LIVEKIT_URL'].startswith('ws://10.1.10.'):
        raise ValueError('Private site-LAN preview endpoint and strong random secret required')
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_POST(self):
            status, body = 401, {'error': 'preview authentication rejected'}
            try:
                if self.path != '/api/session/token/operator':
                    raise ValueError('Unknown route')
                size = int(self.headers.get('Content-Length', '0'))
                if not 0 < size <= 2048:
                    raise ValueError('Invalid body length')
                body = issue(config, json.loads(self.rfile.read(size)))
                status = 200
            except (ValueError, KeyError, TypeError):
                pass
            raw = json.dumps(body).encode()
            self.send_response(status)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(raw)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(raw)
    result = ThreadingHTTPServer(('127.0.0.1', port), Handler)
    result.daemon_threads = True
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--port', type=int, default=8798)
    args = parser.parse_args()
    service = server(json.loads(args.config.read_text()), args.port)
    try:
        print('Camera-only USB login on loopback port ' + str(service.server_port), flush=True)
        service.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        service.server_close()


if __name__ == '__main__':
    main()
