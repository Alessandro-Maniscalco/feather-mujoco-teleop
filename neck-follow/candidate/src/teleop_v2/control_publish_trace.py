"""Bounded original native control timing, written after owned teardown.

Identity timing is diagnostic only. SDK completion is not delivery; callback
entry precedes parsing, not SDK internal reception. No authority is renewed.
"""
import hashlib
import json
from pathlib import Path

COLUMNS = ['sender','dequeued_ns','publish_started_ns','finished_ns',
           'queued_after_dequeue','bytes','preceding_empty_polls','success','items']
IDENTITY_COLUMNS = ['packet_sha256','callback_entry_ns','post_parse_ns']
MAX_IDENTITY_BYTES = 15 * 1024


class ControlPublishTrace:
    def __init__(self, capacity=16384,*,journal=None,identity_timing=False,delivery_provenance=None):
        if type(capacity) is not int or not 1 <= capacity <= 16384:
            raise ValueError('finite control publish trace capacity')
        if type(identity_timing) is not bool:
            raise ValueError('control identity timing selection')
        self.capacity=capacity
        self.rows=[]
        self.dropped=0
        self.journal=journal;self.seen=0
        if delivery_provenance is not None and (type(delivery_provenance)is not dict or delivery_provenance.get('policy')!='owned_native_control_v1'):
            raise ValueError('explicit_owned_delivery_trace_required')
        self.delivery_provenance=delivery_provenance
        self.identity_timing=identity_timing
        self.identity_unavailable=0
        self.producers={}

    def record(self, sender, dequeued_ns, started_ns, finished_ns, queued, size,
               empty_polls, success, items=1,*,packet=None,callback_entry_ns=None,post_parse_ns=None):
        self.seen+=1
        producer=sender if sender in ('send_actions','send_acks','send_stop','receive_actions','receive_acks','local_send_actions','local_send_acks','local_send_stop','local_receive_actions','local_receive_acks') else 'other'
        self.producers[producer]=self.producers.get(producer,0)+1
        row=(sender,dequeued_ns,started_ns,finished_ns,queued,size,empty_polls,success,items)
        if self.identity_timing:
            digest=(hashlib.sha256(packet).hexdigest() if type(packet) is bytes
                    and 0<len(packet)<=MAX_IDENTITY_BYTES else None)
            self.identity_unavailable+=digest is None
            row+=digest,callback_entry_ns,post_parse_ns
        if self.journal is not None:
            if not self.journal.append(list(row)):self.dropped+=1
            if len(self.rows)==64:self.rows.pop(0)
            self.rows.append(row);return
        if len(self.rows)>=self.capacity:
            self.dropped+=1
            return
        self.rows.append(row)

    def record_received(self,packet,callback_entry_ns,post_parse_ns,items,success,*,sender='receive_actions'):
        if self.identity_timing:
            self.record(sender,callback_entry_ns,None,post_parse_ns,0,
                        len(packet),0,success,items,packet=packet,
                        callback_entry_ns=callback_entry_ns,post_parse_ns=post_parse_ns)

    def save_after_close(self,path):
        columns=COLUMNS+(IDENTITY_COLUMNS if self.identity_timing else [])
        if self.journal is not None:
            value={'schema':'control-publish-spans-streamed-v2' if self.identity_timing else 'control-publish-spans-streamed-v1',
                'records':self.seen,'dropped':self.dropped,'columns':columns,
                'archive':self.journal.archive,'stream':self.journal.stream,'debug_tail':self.rows,'scope':__doc__}
        else:
            value={'schema':'control-publish-spans-v3' if self.identity_timing else 'control-publish-spans-v2',
                'columns':columns,'capacity':self.capacity,'dropped':self.dropped,'rows':self.rows,'scope':__doc__}
        if self.delivery_provenance is not None:
            value['schema']='owned-control-delivery-spans-streamed-v1'if self.journal is not None else'owned-control-delivery-spans-v1'
            value['columns']=[{'publish_started_ns':'delivery_started_ns','callback_entry_ns':'local_entry_ns'}.get(k,k)for k in columns]
            value['delivery_provenance']=self.delivery_provenance
            value['scope']='Owned local control delivery, real native-worker entry and parse times. No SDK publish/callback or transport latency claim.'
        if self.identity_timing:
            value.update(records=self.seen,recorded=self.seen-self.dropped,
                         producers=self.producers,identity_unavailable=self.identity_unavailable,
                         identity_complete=self.dropped==0 and self.identity_unavailable==0,
                         receive_success='authenticated packet parsed; individual queue acceptance remains in existing counters')
        with Path(path).open('x')as stream:json.dump(value,stream,separators=(',',':'))
