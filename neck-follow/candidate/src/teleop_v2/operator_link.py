"""Bounded operator clock/feedback lanes over the authenticated native link.

The four timestamps originate in the browser and robot native process. No
operator-gateway monotonic origin substitutes for the robot clock. Only the
robot's owned native process may deliver the resulting ClockProof to its owner.
"""
from collections import OrderedDict
from dataclasses import dataclass
import json
from queue import Empty, Full, Queue
import time

from .transport import ClockProof, _exact, _identity, _integer, _unique_object

CLOCK_REQUEST = 'teleop.clock.request.v1'
CLOCK_REPLY = 'teleop.clock.reply.v1'
FEEDBACK = 'teleop.feedback.v1'
RESET_BLOCKERS = frozenset(('b_release','clock','feedback_left','feedback_right','focus','grip_left','grip_right','health','neutral','rest','tracking_left','tracking_right','unknown','video'))
LABELS = ('Ready','Active','Holding','Stopping','Stopped','Resuming','Disconnected','Fault','Disabled','Parking','Parked')

def unpack(raw):
    if type(raw) is not bytes or not 1 <= len(raw) <= 4096:
        raise ValueError('bounded_operator_link_packet_required')
    try:value = json.loads(raw, object_pairs_hook=_unique_object)
    except (RecursionError,UnicodeDecodeError) as error:raise ValueError('operator_link_encoding_or_depth') from error
    if type(value) is not dict:
        raise ValueError('operator_link_object_required')
    return value

def pack(value):
    raw = json.dumps(value, separators=(',', ':'), allow_nan=False).encode()
    unpack(raw)
    return raw

def feedback(raw):
    value = unpack(raw)
    v3=value.get('schema')=='operator-feedback-v3'
    v2=value.get('schema') in ('operator-feedback-v2','operator-feedback-v3')
    fields={'schema','robot_id','participant_id','stamp','grab_generations','clock_epoch',
        'original_ns','label','observation_sequence','stationary'}
    _exact(value,fields|({'lifecycle'}if v2 else set())|({'reset_blockers'}if v3 else set()),'feedback')
    if value['schema'] not in ('operator-feedback-v1','operator-feedback-v2','operator-feedback-v3') or value['label'] not in LABELS:
        raise ValueError('feedback_schema_or_label')
    for key in ('robot_id','participant_id','clock_epoch'):
        _identity(value[key], key)
    _exact(value['stamp'], {'session_epoch','grab_generation','stop_generation','config_hash','model_hash',
        'scene_revision','calibration_revision'}, 'feedback_stamp')
    for key in ('session_epoch','config_hash','model_hash'):
        _identity(value['stamp'][key], key)
    for key in ('grab_generation','stop_generation','scene_revision','calibration_revision'):
        _integer(value['stamp'][key], key)
    if value['stamp']['grab_generation'] != 0:
        raise ValueError('feedback_global_stamp')
    for key in ('grab_generations','stationary'):
        if type(value[key]) is not list or len(value[key]) != 2:
            raise ValueError('feedback_both_arms')
    for x in value['grab_generations']:
        _integer(x, 'feedback_grab')
    if any(type(x) is not bool for x in value['stationary']):
        raise ValueError('feedback_measured_rest')
    if value['label'] in ('Stopped','Parked') and not all(value['stationary']):
        raise ValueError('stopped_requires_bilateral_measured_rest')
    _integer(value['original_ns'], 'feedback_original_ns')
    _integer(value['observation_sequence'], 'feedback_observation_sequence')
    if v3:
        blockers=value['reset_blockers']
        if (type(blockers) is not list or len(blockers)>len(RESET_BLOCKERS) or
                any(type(x) is not str or x not in RESET_BLOCKERS for x in blockers) or
                blockers!=sorted(set(blockers))):
            raise ValueError('feedback_reset_blockers')
    if v2:
        life=value['lifecycle']
        _exact(life,{'observed_ns','support_enabled','operator_enabled','phase','operation_generation','reason'},'owner_lifecycle')
        _integer(life['observed_ns'],'owner_lifecycle_original_ns')
        _integer(life['operation_generation'],'owner_lifecycle_generation')
        _identity(life['reason'],'owner_lifecycle_reason')
        if (life['observed_ns']<value['original_ns'] or
                any(type(life[k])is not bool for k in ('support_enabled','operator_enabled')) or
                life['phase']not in ('disabled','enabled','parking','supported_hold','parked_disabled')):
            raise ValueError('owner_lifecycle_state')
        support,enabled,phase=life['support_enabled'],life['operator_enabled'],life['phase']
        if ((phase in ('disabled','parked_disabled') and(support or enabled)) or
                (phase in ('parking','supported_hold')and(not support or enabled)) or
                (phase=='enabled'and not support) or
                (value['label']in ('Ready','Active')and not enabled) or
                (value['label']=='Disabled'and(support or enabled)) or
                (value['label']=='Parking'and phase!='parking') or
                (value['label']=='Parked'and phase!='parked_disabled')):
            raise ValueError('owner_lifecycle_inconsistent')
    return value

@dataclass(frozen=True)
class OperatorEndpoint:
    clock_out: object
    clock_in: object
    feedback_in: object
    action_sender: object
    intent_sender: object
    ack_receiver: object

@dataclass(frozen=True)
class ClockExchange:
    nonce: str
    browser_epoch: str
    robot_sent_ns: int
    browser_received_ns: int
    browser_sent_ns: int
    robot_received_ns: int

    def __post_init__(self):
        _identity(self.nonce,'clock_nonce')
        self.proof

    @property
    def proof(self):
        return ClockProof.from_exchange(self.browser_epoch,self.robot_sent_ns,self.browser_received_ns,
            self.browser_sent_ns,self.robot_received_ns,lifetime_ns=1_000_000_000)

class NativeOperatorLink:
    def __init__(self, channels, browser_epoch, *, latency_profile_name="local-v1"):
        _identity(browser_epoch, 'browser_epoch')
        from .latency_profile import latency_profile
        self.latency_profile=latency_profile(latency_profile_name)
        self.channels, self.browser_epoch = channels, browser_epoch
        self.replies = Queue(maxsize=8)
        self.challenges = OrderedDict()
        self.counts = dict(requests=0, confirmations=0, replies=0, feedback=0, rejected=0,
                           reply_offer_losses=0)

    def robot_receive(self, raw, now_ns, *, sent_ns=None):
        try:
            v = unpack(raw)
            if v.get('clock_epoch') != self.browser_epoch:
                raise ValueError('browser_clock_identity')
            _identity(v.get('nonce'), 'clock_nonce')
            _integer(now_ns, 'clock_received')
            if v.get('kind') == 'request':
                _exact(v, {'kind','nonce','clock_epoch','local_sent_ns'}, 'clock_request')
                _integer(v['local_sent_ns'], 'browser_sent')
                prior = self.challenges.get(v['nonce'])
                if prior is not None:
                    if prior[0] != raw:
                        raise ValueError('clock_nonce_conflict')
                    reply = prior[1]
                else:
                    sent = time.monotonic_ns() if sent_ns is None else sent_ns
                    _integer(sent, 'clock_reply_sent')
                    if sent < now_ns:
                        raise ValueError('clock_reply_before_receive')
                    reply = pack(dict(kind='reply',nonce=v['nonce'],clock_epoch='local-monotonic',
                        browser_clock_epoch=self.browser_epoch,local_sent_ns=v['local_sent_ns'],
                        source_received_ns=now_ns,source_sent_ns=sent))
                    if len(self.challenges) >= 32:
                        self.challenges.popitem(last=False)
                    self.challenges[v['nonce']] = (raw, reply, sent)
                try:
                    self.replies.put_nowait(reply)
                except Full:
                    self.counts['reply_offer_losses'] += 1
                    return False
                self.counts['requests'] += 1
            elif v.get('kind') == 'confirm':
                _exact(v, {'kind','nonce','clock_epoch','browser_received_ns','browser_sent_ns'}, 'clock_confirm')
                received = _integer(v['browser_received_ns'], 'browser_received')
                sent = _integer(v['browser_sent_ns'], 'browser_sent')
                prior = self.challenges.pop(v['nonce'], None)
                if prior is None or not 0 <= now_ns-prior[2] < (1_000_000_000 if self.latency_profile.name=='wan-mujoco-v1' else 500_000_000):
                    raise ValueError('clock_challenge_missing_or_expired')
                exchange = ClockExchange(v['nonce'],self.browser_epoch,prior[2],received,sent,now_ns)
                self.channels['clock_proofs'].put_nowait(exchange)
                self.counts['confirmations'] += 1
            else:
                raise ValueError('clock_request_kind')
            return True
        except (TypeError,ValueError,OverflowError):
            self.counts['rejected'] += 1
            return False

    def operator_receive(self, raw):
        try:
            v = unpack(raw)
            _exact(v, {'kind','nonce','clock_epoch','browser_clock_epoch','local_sent_ns',
                'source_received_ns','source_sent_ns'}, 'clock_reply')
            if v['kind'] != 'reply' or v['clock_epoch'] != 'local-monotonic' or v['browser_clock_epoch'] != self.browser_epoch:
                raise ValueError('clock_reply_identity')
            _identity(v['nonce'], 'clock_nonce')
            for key in ('local_sent_ns','source_received_ns','source_sent_ns'):
                _integer(v[key], key)
            if v['source_sent_ns'] < v['source_received_ns']:
                raise ValueError('clock_reply_order')
            self.channels['clock_to_browser'].put_nowait(raw)
            self.counts['replies'] += 1
            return True
        except (TypeError,ValueError,OverflowError):
            self.counts['rejected'] += 1
            return False

    def operator_feedback(self, raw):
        try:
            feedback(raw)
            self.channels['view_feedback'].put_nowait(raw)
            self.counts['feedback'] += 1
            return True
        except (TypeError,ValueError,OverflowError):
            self.counts['rejected'] += 1
            return False
