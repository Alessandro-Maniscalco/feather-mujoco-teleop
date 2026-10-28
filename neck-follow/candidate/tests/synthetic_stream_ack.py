"""Deterministic fabricated ACK; no captured session or participant data."""
from teleop_v2.actions import WireAck,encode_ack
from teleop_v2.domain import GenerationStamp


def synthetic_ack():
    stamp=GenerationStamp('synthetic-session',2,0,'synthetic-config','synthetic-model',0,1)
    return encode_ack(WireAck(action_type='grip',action_id='synthetic-action',sequence=7,
        robot_id='synthetic-robot',participant_id='synthetic-participant',channel='left',
        accepted=True,reason='state_applied',ack_time_ns=123456789,
        stamp=stamp,grab_generations=(2,2)))


if __name__=='__main__':
    import sys
    sys.stdout.buffer.write(synthetic_ack()+b'\n')
