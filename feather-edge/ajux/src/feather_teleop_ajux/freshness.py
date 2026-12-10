"""Bounded source-age validation without synchronized wall clocks.

An authenticated clock reply was sent at robot time s3 and received at client
time c4. Robot-minus-client offset is at least s3-c4. Thus the computed age is
an upper bound (includes return-path delay), never an optimistic RTT/2 estimate.
Bound drift, expire exchanges and bind all proofs to one participant epoch.
"""
import math
import secrets
import time


class FreshnessContract:
    MAX_AGE = .250
    MAX_EXCHANGE_AGE = 10.
    DRIFT = .0002  # conservative 200 ppm allowance; qualification is recorded

    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.epoch = ''
        self.server_epoch = secrets.token_hex(8)
        self.exchanges = {}

    def exchange(self, request):
        now = self.clock()
        epoch, sent = request.get('epoch'), request.get('t1')
        if not isinstance(epoch,str) or not 8 <= len(epoch) <= 64:
            raise ValueError('Invalid client epoch')
        if self.epoch and self.epoch != epoch:
            raise ValueError('Clock epoch differs from active participant')
        if not isinstance(sent,(float,int)) or not math.isfinite(sent) or sent < 0:
            raise ValueError('Invalid clock request')
        self.epoch = epoch
        identity = secrets.token_hex(12)
        self.exchanges = {k:v for k,v in self.exchanges.items() if now-v[1] < self.MAX_EXCHANGE_AGE}
        if len(self.exchanges) >= 24:
            self.exchanges.pop(next(iter(self.exchanges)))
        issued = self.clock()
        self.exchanges[identity] = (sent, issued)
        return dict(id=identity, epoch=epoch, server_epoch=self.server_epoch,
                    t1=sent, t2=now, t3=issued)

    def validate(self, msg):
        if not self.epoch or msg.client_epoch != self.epoch:
            raise ValueError('Unknown client epoch')
        proof = self.exchanges.get(msg.clock_sync_id)
        if proof is None:
            raise ValueError('Unknown clock exchange')
        sent, issued = proof
        received, sample, now = msg.clock_receive_s, msg.sample_time_s, self.clock()
        if not all(math.isfinite(v) for v in (received,sample,now)):
            raise ValueError('Non-finite source clock')
        if received < sent or received-sent > 2. or sample < received:
            raise ValueError('Impossible clock exchange')
        elapsed = now-issued
        if not 0 <= elapsed <= self.MAX_EXCHANGE_AGE:
            raise ValueError('Clock exchange expired')
        age_upper = now-(sample+issued-received)+elapsed*self.DRIFT
        if not -.001 <= age_upper <= self.MAX_AGE:
            raise ValueError('Source command expired or future dated')
        return max(0.,age_upper)
