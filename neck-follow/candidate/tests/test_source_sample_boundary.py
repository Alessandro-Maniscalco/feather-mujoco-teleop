"""Deterministic arrivals during the actual bounded source inbox reads."""
import pytest
from teleop_v2.actions import decode_action, encode_action, encode_ack
from test_scripted_actions import ClientRig
import scripted_actions


@pytest.mark.parametrize('kind', ['calibrate', 'stop', 'begin_grab'])
def test_command_arriving_during_inbox_drain_uses_later_live_sample_clock_without_restamping(monkeypatch, kind):
    r = ClientRig(); r.prepare()
    tick = r.rig.now + 17_000_000
    clock = [tick]
    name = '_stop_request' if kind == 'stop' else 'commands'
    original = getattr(r.client, name)
    identity = []
    class Inbox:
        first = True
        def get_nowait(self):
            if self.first:
                self.first = False
                clock[0] += 1
                setattr(r.client, name, original)
                if kind == 'begin_grab':
                    from teleop_v2.actions import WirePresentation
                    identity.append(r.client.request_grab('left',
                        WirePresentation(r.rig.ref, r.rig.now, r.rig.now+1_000_000_000),
                        (0.,0.,0.), (1.,0.,0.), source_ns=clock[0]))
                else:
                    identity.append(getattr(r.client, 'request_'+kind)(source_ns=clock[0]))
                setattr(r.client, name, self)
            return original.get_nowait()
    setattr(r.client, name, Inbox())
    monkeypatch.setattr(scripted_actions.time, 'monotonic_ns', lambda: clock[0])
    r.client.sample()
    found = [decode_action(raw) for raw in r.outgoing if decode_action(raw).action_id==identity[0]]
    assert len(found)==1 and found[0].source_time_ns==tick+1
    assert r.client._last_sample_ns==tick+1
    assert not [x for x in r.client._history if x.get('kind')=='local_reject' and x['action_id']==identity[0]]


@pytest.mark.parametrize('offset', [-200_000_000, -201_000_000, 1])
def test_actual_expired_or_future_command_still_rejects_with_original_clock_evidence(monkeypatch, offset):
    r=ClientRig();r.prepare();tick=r.rig.now+17_000_000
    identity=r.client.request_calibrate(source_ns=tick+offset)
    monkeypatch.setattr(scripted_actions.time,'monotonic_ns',lambda:tick)
    r.client.sample()
    rows=[x for x in r.client._history if x.get('kind')=='local_reject' and x['action_id']==identity]
    assert rows==[{'kind':'local_reject','action_id':identity,'reason':'command_source_expired_or_future',
                  'source_ns':tick+offset,'sample_ns':tick}]
    assert not any(decode_action(raw).action_id==identity for raw in r.outgoing)


def test_ack_arriving_during_inbox_drain_is_checked_at_live_sample_clock(monkeypatch):
    r=ClientRig();r.prepare()
    # Produce a pending action, then acquire its authenticated ACK while the
    # next source sample drains. The response is later than tick-entry time.
    packets=r.step(deliver=False)
    action=decode_action(next(raw for raw in packets if decode_action(raw).action_type=='focus'))
    tick=r.rig.now+17_000_000;clock=[tick]
    ack=r.dispatcher.dispatch(encode_action(action),tick+1,authenticated_participant='operator',proof=r.proof)
    assert ack is not None
    raw=encode_ack(ack);original=r.client.acks
    class Inbox:
        first=True
        def get_nowait(self):
            if self.first:
                self.first=False;clock[0]+=1;original.put_nowait(('simulator',raw))
            return original.get_nowait()
    r.client.acks=Inbox()
    monkeypatch.setattr(scripted_actions.time,'monotonic_ns',lambda:clock[0])
    r.client.sample()
    assert action.action_id not in r.client._pending
    assert any(x.get('kind')=='ack' and x['action_id']==action.action_id for x in r.client._history)
