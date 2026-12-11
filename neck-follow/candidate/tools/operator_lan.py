"""Private, paired HTTPS access to the existing browser endpoint."""
from dataclasses import dataclass, field
from hmac import compare_digest
from http.cookies import CookieError, SimpleCookie
from ipaddress import IPv4Address, IPv4Network
import json
from os import fstat
from pathlib import Path
import re
import ssl
import stat


COOKIE = '__Host-feather-quest'
PRIVATE_NETWORKS = tuple(IPv4Network(cidr) for cidr in ('10.0.0.0/8', '172.16.0.0/12', '192.168.0.0/16'))
HOST = re.compile(r'[a-z0-9](?:[a-z0-9.-]{0,251}[a-z0-9])?', re.ASCII)
PAIR_PAGE = b'''<!doctype html><meta charset="utf-8"><title>Feather pairing</title>
<meta name="referrer" content="no-referrer"><p id="status">Pairing Feather&hellip;</p>
<script type="module">
const code = location.hash.slice(1);
history.replaceState(null, '', '/pair');
const status = document.getElementById('status');
try {
  if (!/^[0-9a-f]{64}$/.test(code)) throw Error();
  const result = await fetch('/pair', {method: 'POST', headers: {'Content-Type': 'application/octet-stream'}, body: code});
  if (!result.ok) throw Error();
  location.replace('/');
} catch { status.textContent = 'Pairing failed. Open the current private pairing link.'; }
</script>'''


@dataclass(frozen=True)
class LanAccess:
    address: str
    hostname: str
    certificate: Path
    key: Path
    code: str = field(repr=False)

    @classmethod
    def load(cls, path):
        with path.open() as config:
            mode = fstat(config.fileno()).st_mode
            if not stat.S_ISREG(mode) or mode & 0o077:
                raise ValueError('LAN pairing configuration requires a private regular file (chmod 600)')
            values = json.load(config)
        if not isinstance(values, dict) or set(values) != {'address', 'hostname', 'certificate', 'key', 'code'}:
            raise ValueError('LAN pairing configuration has unexpected fields')
        address = IPv4Address(values['address'])
        if not any(address in network for network in PRIVATE_NETWORKS):
            raise ValueError('LAN access requires an explicit private IPv4 bind address')
        hostname = values['hostname']
        if not isinstance(hostname, str) or not HOST.fullmatch(hostname):
            raise ValueError('Invalid TLS hostname')
        if not isinstance(values['code'], str) or not re.fullmatch(r'[0-9a-f]{64}', values['code']):
            raise ValueError('LAN pairing requires a random 32-byte hex code')
        return cls(str(address), hostname, path.parent / values['certificate'], path.parent / values['key'], values['code'])

    @property
    def host(self):
        return f'{self.hostname}:17890'

    @property
    def origin(self):
        return f'https://{self.host}'

    def context(self):
        context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        context.minimum_version = ssl.TLSVersion.TLSv1_2
        context.load_cert_chain(self.certificate, self.key)
        return context

    def paired(self, header):
        try:
            cookie = SimpleCookie(header or '').get(COOKIE)
            return cookie is not None and compare_digest(cookie.value.encode(), self.code.encode())
        except CookieError:
            return False
