"""Read-only expected-retirement accounting; never resolves a frame for use."""
from pathlib import Path
from dataclasses import asdict
import hashlib,json,pickle
from teleop_v2.stream_recording import read_records
from teleop_v2.rendering import RenderReceipt


def exact_retirement(rejected,captures,revision_epochs):
    """Return an evidence link only for an exact original and prior cutover."""
    frame_id=rejected.get('frame_id');encoded=rejected.get('original_time_hex')
    observed=rejected.get('observed_ns')
    if (rejected.get('metadata_present')is not True or type(frame_id)is not int or frame_id<0 or
            rejected.get('original_time_size')!=8 or type(encoded)is not str or len(encoded)!=16 or
            type(observed)is not int or observed<0):return None
    try:original=int(encoded,16)
    except ValueError:return None
    candidates=[r for r in captures if r['frame_id']==frame_id and r['capture_ns']==original]
    if len(candidates)!=1:return None
    old=candidates[0]
    if (old.get('retired_receipt')is not True or old['epoch']not in revision_epochs or
            old.get('active_capture_epoch')not in revision_epochs or
            revision_epochs.index(old['active_capture_epoch'])<=revision_epochs.index(old['epoch'])or
            type(old['native_submitted_ns'])is not int or old['native_submitted_ns']<original or
            old['native_submitted_ns']>observed):return None
    prior=[r for r in captures if type(r['native_submitted_ns'])is int and
        old['native_submitted_ns']<r['native_submitted_ns']<=observed]
    if not prior:return None
    current=max(prior,key=lambda r:r['native_submitted_ns'])
    if (current['epoch']==old['epoch']or current['epoch']not in revision_epochs or
            revision_epochs.index(current['epoch'])<=revision_epochs.index(old['epoch'])or
            current['frame_id']<=old['frame_id']or current['capture_ns']<=old['capture_ns']):return None
    return dict(rejected_frame_id=frame_id,original_ns=original,decoded_observed_ns=observed,
        retired_capture=old,registered_successor=current)


def counter_checks(counts,rejections,records,overflow,links,parent_ack_loss):
    return dict(bounded_complete_rejection_records=type(records)is list and len(records)<=32 and overflow==0,
        raw_decoder_count_exact=counts['raw_decoder_events']==counts['eligible_decoder_events']+len(records),
        rejection_count_exact=rejections.get('decoded_without_capture_identity',0)==len(records),
        every_rejected_decode_has_exact_retirement=len(links)==len(records)and all(link is not None for link in links),
        eligible_video_exercised=counts['unique_eligible_decoder_frames']>0,
        no_other_native_rejections=all(value==0 for key,value in rejections.items()if key!='decoded_without_capture_identity'),
        no_actual_native_handoff_drops=all(value==0 for key,value in counts.items()if key.endswith('_dropped')),
        no_parent_ACK_offer_loss=parent_ack_loss==0)


def original_facts(directory):
    d=Path(directory);result_path=d/'preview-result.json';result=json.loads(result_path.read_text())
    transport=result['route']['transport']
    closed=next(e for e in transport['events']if e.get('kind')=='closed')
    streams={};epoch=None;epochs=[];captures={};retired=[]
    for serial,stream,raw in read_records(d/'originals'):
        if stream==0:
            e=pickle.loads(raw);streams[e['stream']]=e;continue
        if streams[stream]['name']!='capture-native-route':continue
        e=pickle.loads(raw)
        if e['kind']=='capture_revision':
            epoch=e['capture_epoch'];epochs.append(epoch)
        if e['kind']=='rendered':
            row={k:e[k]for k in('frame_id','capture_ns','native_submitted_ns')}
            row.update(epoch=epoch,original_record_sequence=serial,record_sha256=hashlib.sha256(raw).hexdigest())
            captures[(row['frame_id'],row['capture_ns'])]=row
        if e['kind']=='retired_render':
            receipt=e.get('receipt')
            if type(receipt)is not RenderReceipt:continue
            cap=receipt.capture
            if e['reference']!=asdict(cap.reference)or e.get('capture_ns')!=cap.source.original:continue
            row=dict(frame_id=cap.reference.frame_id,capture_ns=cap.source.original,epoch=cap.reference.epoch,
                native_submitted_ns=e.get('native_submitted_ns'),active_capture_epoch=e.get('active_capture_epoch'),
                original_record_sequence=serial,record_sha256=hashlib.sha256(raw).hexdigest(),retired_receipt=True)
            key=(row['frame_id'],row['capture_ns'])
            previous=captures.get(key)
            if previous is not None and previous['epoch']!=row['epoch']:raise ValueError('changed_original_capture_epoch')
            captures[key]=row;retired.append(row)
    if len(set(epochs))!=len(epochs):raise ValueError('reused_capture_epoch')
    rejected=closed.get('unidentified_decodes',[])
    links=[exact_retirement(r,list(captures.values()),epochs)for r in rejected]
    counts=closed['counts'];rejections=closed['rejections']
    snapshot=transport['counters_snapshot']
    checks=counter_checks(counts,rejections,rejected,closed.get('unidentified_decodes_overflow'),
        links,snapshot['parent_ack_offer_rejected'])
    checks['terminal_original_counters_agree']=snapshot['native']==counts and snapshot['rejections']==rejections
    return dict(checks=checks,links=links,rejected=rejected,captures=list(captures.values()),epochs=epochs,
        result_sha256=hashlib.sha256(result_path.read_bytes()).hexdigest())

def registered_retirement(captures,event,epochs):
 old,new=event['retired_capture_epoch'],event['active_capture_epoch'];at=event['observed_ns'];entries=event['registered_originals']
 if(type(old)is not str or type(new)is not str or old not in epochs or new not in epochs or epochs.index(new)<=epochs.index(old)or type(at)is not int or at<0 or type(entries)is not tuple or not 1<=len(entries)<=120):raise ValueError('bounded_original_retirement_required')
 updated=[dict(r)for r in captures];last=-1
 for row in entries:
  if(type(row)is not tuple or len(row)!=3 or any(type(v)is not int or v<0 for v in row)or row[0]<=last):raise ValueError('exact_ordered_retired_originals_required')
  frame,capture,submitted=row;last=frame
  matches=[r for r in updated if(r['frame_id'],r['capture_ns'],r['native_submitted_ns'],r['epoch'])==(frame,capture,submitted,old)]
  if len(matches)!=1 or not capture<=submitted<=at:raise ValueError('exact_registered_retirement_link_required')
  c=matches[0]
  if c.get('retired_receipt')and c.get('active_capture_epoch')!=new:raise ValueError('conflicting_retirement_required')
  c.update(retired_receipt=True,active_capture_epoch=new,registered_retirement_ns=at)
 return updated

def originals(directory):
 d=Path(directory);facts=original_facts(d);streams={};events=[]
 for sequence,sid,raw in read_records(d/'originals'):
  if sid==0:
   r=pickle.loads(raw);streams[r['stream']]=r;continue
  if streams[sid]['name']!='capture-native-route':continue
  e=pickle.loads(raw)
  if e['kind']=='capture_epoch_retired':events.append(dict(e,record_sequence=sequence,record_sha256=hashlib.sha256(raw).hexdigest()))
 captures=facts['captures']
 for e in events:captures=registered_retirement(captures,e,facts['epochs'])
 links=[]
 for rejection in facts['rejected']:
  link=exact_retirement(rejection,captures,facts['epochs'])
  if link is not None and'registered_retirement_ns'in link['retired_capture']:
   if link['retired_capture']['registered_retirement_ns']>rejection['observed_ns']:link=None
  links.append(link)
 result=json.loads((d/'preview-result.json').read_text());transport=result['route']['transport'];closed=next(e for e in transport['events']if e.get('kind')=='closed');snapshot=transport['counters_snapshot']
 checks=counter_checks(closed['counts'],closed['rejections'],facts['rejected'],closed.get('unidentified_decodes_overflow'),links,snapshot['parent_ack_offer_rejected'])
 checks['terminal_original_counters_agree']=snapshot['native']==closed['counts']and snapshot['rejections']==closed['rejections']
 return dict(facts,checks=checks,links=links,captures=captures,registered_retirement_events=events)
