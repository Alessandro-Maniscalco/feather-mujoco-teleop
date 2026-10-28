"""Post-close qualification of original latest-notice identities and dispositions.

This oracle grants no runtime authority. It fails incomplete, contradictory or
truncated evidence and preserves every non-replacement native failure.
"""
from hashlib import sha256
import base64
import json

from teleop_v2.audited_latest import APPROVAL_SHA256, SCHEMA,STREAMED_SCHEMA
from teleop_v2.journal_retention import POLICY as STREAMED_JOURNAL_POLICY


POLICY = {"id":"accounted-latest-notices-v1", "approval_sha256":APPROVAL_SHA256}
ENDPOINTS = ("send_left", "send_right", "received_left", "received_right", "decoded")


def require(value, reason):
    if not value:raise ValueError(reason)


def integer(value, minimum=0):
    return type(value) is int and minimum <= value < (1 << 63)


def fingerprint(value):
    return type(value) is str and len(value)==64 and all(c in '0123456789abcdef' for c in value)


def binding(context, sequence, original, payload_fingerprint):
    return sha256(json.dumps((context,sequence,original,payload_fingerprint),separators=(',',':')).encode()).hexdigest()


def journal_rows(value,*,streamed=False,archive_root=None):
    if streamed:
        from teleop_v2.journal_archive import read_rows
        require(type(value)is dict and value.get('schema')=='streamed-original-journal-v1'and archive_root is not None,'streamed_journal_schema')
        require(integer(value.get('queue_capacity'),2)and value['queue_capacity']<=4096 and integer(value.get('maximum_record_bytes'),128)and value['maximum_record_bytes']<=8192,'streamed_journal_queue_bound')
        require(integer(value.get('records'))and integer(value.get('bytes'))and fingerprint(value.get('sha256')),'streamed_journal_terminal_fields')
        from teleop_v2.journal_ring import HEADER,SLOT
        counters=value.get('counters',{})
        require(counters.get('committed')==counters.get('durably_archived')==value['records']
                and counters.get('dropped')==0 and counters.get('health_fault')==0
                and counters.get('state')==4 and counters.get('end_requested')is True
                and integer(counters.get('archive_pid'),1)
                and counters.get('memory_bytes')==HEADER+value['queue_capacity']*(SLOT.size+value['maximum_record_bytes']),
                'streamed_journal_committed_durable_binding')
        return read_rows(value,archive_root)
    require(type(value) is dict and value.get('schema')=='shared-append-journal-v1','journal_schema')
    rows=value.get('rows')
    require(type(rows) is list and integer(value.get('records')) and value['records']==len(rows),'journal_count')
    require(integer(value.get('maximum_records'),1) and len(rows)<=value['maximum_records']<=32768,'journal_bound')
    require(integer(value.get('bytes')) and integer(value.get('capacity_bytes'),4096)
            and value['bytes']<=value['capacity_bytes']<=16_777_216,'journal_byte_bound')
    require(type(value.get('dropped')) is int and value['dropped']==0
            and type(value.get('tail_in_progress_bytes')) is int and value['tail_in_progress_bytes']==0
            and value.get('commit_unchanged') is True,'journal_incomplete')
    require(all(type(row) is list and row and type(row[0]) is str for row in rows),'journal_rows')
    require(sum(4+len(json.dumps(row,separators=(',',':'),allow_nan=False).encode()) for row in rows)==value['bytes'],
            'journal_committed_byte_count')
    return rows


def valid_context(context, endpoint):
    text=lambda x:type(x) is str and 1<=len(x)<=128 and x.isascii() and x.isprintable() and ' ' not in x
    if type(context) is not list:return False
    if endpoint in ('decoded','view_rgb','view_packet'):
        kind={'decoded':'decoded','view_rgb':'rgb-frame','view_packet':'rgb-packet'}[endpoint]
        return (len(context)==5 and context[0]==kind and all(text(x) for x in context[1:3])
                and all(integer(x,1) for x in context[3:]))
    return (len(context)==12 and context[0]=='pose' and context[3]==endpoint.rsplit('_',1)[1]
        and all(text(context[i]) for i in (1,2,3,4,7,8,11))
        and all(integer(context[i]) for i in (5,6,9,10)))


def original_identity(kind, payload):
    """Derive the original fields from retained bytes, not the journal labels."""
    require(type(payload) is dict,'original_payload_schema')
    if kind in ('rgb-frame','rgb-packet'):
        require(set(payload)==({'metadata','rgba_sha256','decode_ns'}|
            ({'packet_sha256'} if kind=='rgb-packet' else set())),'original_rgb_fields')
        if kind=='rgb-packet':require(fingerprint(payload['packet_sha256']),'original_packet_binding')
        meta=payload['metadata'];require(type(meta) is dict and set(meta)=={'schema','capture','raster'} and meta['schema']=='stereo-rgb-v1','original_rgb_metadata')
        c=meta['capture'];ref=c['reference'];source=c['source'];raster=meta['raster']
        require(set(source)=={'clock_epoch','original_ns'} and type(source['original_ns']) is str
            and source['original_ns'].isdigit() and str(int(source['original_ns']))==source['original_ns']
            and integer(int(source['original_ns'])),'original_rgb_time')
        require(integer(ref['frame_id']) and all(integer(raster[k],1) for k in ('width','height'))
            and raster['width']*raster['height']<=1920*600 and integer(payload['decode_ns'])
            and fingerprint(payload['rgba_sha256']),'original_rgb_binding')
        context=[kind,ref['epoch'],ref['profile_hash'],raster['width'],raster['height']]
        fp=sha256(json.dumps(payload,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()
        return context,ref['frame_id'],int(source['original_ns']),fp
    if kind in ('pose-wire','pose-event'):
        from teleop_v2.intent_window import MAX_BYTES,newest
        maximum=4*((MAX_BYTES+2)//3)
        require(set(payload)=={'wire_b64'} and type(payload['wire_b64']) is str and len(payload['wire_b64'])<=maximum,'original_wire_bound')
        raw=base64.b64decode(payload['wire_b64'],validate=True)
        parsed=newest(raw)
        value=json.loads(parsed.raw)
        context=['pose',value['robot_id'],value['participant_id'],value['channel'],value['session_epoch'],
            value['grab_generation'],value['stop_generation'],value['config_hash'],value['model_hash'],
            value['scene_revision'],value['calibration_revision'],value['clock_epoch']]
        return context,value['sequence'],value['source_time_ns'],sha256(raw).hexdigest()
    require(set(payload)=={'epoch','frame_id','profile_hash','capture_ns','decode_ns','width','height'},'original_capture_fields')
    require(all(integer(payload[key]) for key in ('frame_id','capture_ns','decode_ns','width','height'))
            and payload['decode_ns']>=payload['capture_ns'],'original_capture_time')
    context=['decoded',payload['epoch'],payload['profile_hash'],payload['width'],payload['height']]
    fp=sha256(json.dumps((context,payload['frame_id'],payload['capture_ns'],payload['decode_ns']),separators=(',',':')).encode()).hexdigest()
    return context,payload['frame_id'],payload['capture_ns'],fp


def reconcile_endpoint(receipt, endpoint, *, pose_history_policy=None,archive_root=None):
    from teleop_v2.ingress_history import POLICY as HISTORY_POLICY
    require(pose_history_policy is None or pose_history_policy==HISTORY_POLICY,'pose_history_policy')
    from teleop_v2.decoded_rgb import SLOT_BYTES, BROAD_APPROVAL_SHA256
    from teleop_v2.encoded_rgb import PACKET_SLOT_BYTES
    capacity=PACKET_SLOT_BYTES if endpoint=='view_packet' else SLOT_BYTES if endpoint=='view_rgb' else HISTORY_POLICY['received_pose_slot_bytes'] if pose_history_policy is not None and endpoint.startswith('received_') else 4096
    streamed=type(receipt)is dict and receipt.get('schema')==STREAMED_SCHEMA
    require(type(receipt) is dict and receipt.get('schema')in(SCHEMA,STREAMED_SCHEMA)
        and receipt.get('approval_sha256')==(BROAD_APPROVAL_SHA256 if endpoint in ('view_rgb','view_packet') else APPROVAL_SHA256) and receipt.get('endpoint')==endpoint,'endpoint_schema')
    kind='rgb-packet' if endpoint=='view_packet' else 'rgb-frame' if endpoint=='view_rgb' else 'decoded' if endpoint=='decoded' else 'pose-wire' if endpoint.startswith('send_') else 'pose-event'
    require(receipt.get('kind')==kind and type(receipt.get('slot_id')) is str and len(receipt['slot_id'])==32,'endpoint_identity')
    require(receipt.get('capacity_bytes')==capacity,'endpoint_bounds')
    if streamed:
        require(receipt.get('retention_policy')==STREAMED_JOURNAL_POLICY and receipt.get('context_capacity')==8192 and 'journal_capacity'not in receipt,'streamed_endpoint_bounds')
    else:require(integer(receipt.get('journal_capacity'),1)and receipt['journal_capacity']<=8192,'endpoint_bounds')
    taken=receipt.get('taken_ns');require(integer(taken),'endpoint_time')
    require(all(integer(receipt.get(key)) for key in ('slot_version','reader_ack_version','raw_overwrites')),'endpoint_counters')
    contexts=[];cursors={};retired=set();current_decoded=None
    attempts=0;publications={};pending=None;raw_overwrites=0;last_clock=0
    filtered={key:0 for key in ('duplicate','out_of_order','retired_stream')}
    for row in journal_rows(receipt.get('producer'),streamed=streamed,archive_root=archive_root):
        tag=row[0]
        if tag=='context':
            require(pending is None and len(row)==3 and row[1]==len(contexts)<8192
                    and valid_context(row[2],endpoint) and row[2] not in contexts,'context_declaration')
            contexts.append(row[2]);continue
        if tag=='offer':
            require(pending is None and len(row)==12,'offer_without_prior_completion')
            _,attempt,started,context_id,sequence,original,fp,disposition,predecessor,version,overwrite_total,payload=row
            require(integer(attempt,1) and attempt==attempts+1 and integer(started)
                    and last_clock<=started<=taken,'offer_sequence_or_clock')
            require(integer(context_id) and context_id<len(contexts) and integer(sequence) and integer(original)
                    and fingerprint(fp),'offer_original_identity')
            require(original_identity(kind,payload)==(contexts[context_id],sequence,original,fp),'original_payload_identity_mismatch')
            require(all(integer(x) for x in (predecessor,version,overwrite_total))
                    and predecessor==len(publications) and version==2*predecessor
                    and overwrite_total==raw_overwrites,'offer_publication_predecessor')
            attempts=attempt;last_clock=started
            expected='published';previous=cursors.get(context_id)
            if kind in ('decoded','rgb-frame','rgb-packet') and context_id in retired:expected='retired_stream'
            elif previous is not None:
                if (sequence,original)==previous[:2]:
                    expected='duplicate' if kind=='decoded' or fp==previous[2] else 'identity_conflict'
                elif sequence<=previous[0] or original<=previous[1]:expected='out_of_order'
            require(disposition==expected and expected!='identity_conflict','original_order_or_content_conflict')
            item={'attempt':attempt,'started_ns':started,'context_id':context_id,'context':contexts[context_id],
                'sequence':sequence,'original_ns':original,'fingerprint':fp,
                'binding':binding(contexts[context_id],sequence,original,fp),'predecessor':predecessor}
            if expected=='published':pending=item
            else:filtered[expected]+=1
            continue
        require(tag=='publish' and len(row)==7 and pending is not None,'unexpected_or_interrupted_publication')
        _,attempt,publication,finished,version,overwritten,total=row
        require(all(integer(x) for x in (attempt,publication,version,total))
                and attempt==pending['attempt'] and publication==len(publications)+1 and version==2*publication,'publication_chain')
        require(integer(finished) and pending['started_ns']<=finished<=taken
                and type(overwritten) is int and overwritten in (0,1),'publication_clock_or_overwrite')
        require(total==raw_overwrites+overwritten and (publication>1 or overwritten==0),'publication_overwrite_total')
        raw_overwrites=total;last_clock=finished
        pending.update(publication=publication,finished_ns=finished,overwrite=overwritten)
        publications[publication]=pending
        cid=pending['context_id'];cursors[cid]=(pending['sequence'],pending['original_ns'],pending['fingerprint'])
        if kind in ('decoded','rgb-frame','rgb-packet') and current_decoded!=cid:
            if current_decoded is not None:retired.add(current_decoded)
            current_decoded=cid
        pending=None
    require(pending is None and (streamed or attempts<=receipt['journal_capacity']),'incomplete_or_unbounded_publication')
    require(receipt.get('slot_version')==2*len(publications) and receipt.get('raw_overwrites')==raw_overwrites,'final_slot_publication_state')
    copies={};read_count=0;waiting=None;last_clock=0
    for row in journal_rows(receipt.get('consumer'),streamed=streamed,archive_root=archive_root):
        if row[0]=='copy':
            require(waiting is None and len(row)==6,'copy_without_prior_ack')
            _,read_id,publication,started,finished,fp=row
            require(integer(read_id,1) and integer(publication,1) and read_id==read_count+1
                    and publication in publications and publication not in copies
                    and (not copies or publication>max(copies)),'copied_publication_order')
            require(integer(started) and integer(finished) and last_clock<=started<=finished<=taken
                    and finished>=publications[publication]['started_ns'],'copy_clock')
            require(fp==publications[publication]['binding'],'copied_original_identity_changed')
            read_count=read_id;waiting={'read_id':read_id,'publication':publication,'started_ns':started,'finished_ns':finished}
        else:
            require(row[0]=='ack' and len(row)==4 and waiting is not None,'unexpected_or_missing_copy')
            _,read_id,at,version=row
            require(integer(read_id,1) and integer(version) and read_id==waiting['read_id'] and version==2*waiting['publication']
                    and integer(at) and waiting['finished_ns']<=at<=taken,'read_ack_binding')
            waiting['ack_ns']=at;copies[waiting['publication']]=waiting;last_clock=at;waiting=None
    require(waiting is None and (streamed or read_count<=receipt['journal_capacity']),'incomplete_or_unbounded_read')
    require(receipt.get('reader_ack_version')==2*max(copies,default=0),'final_reader_ack_state')
    replacements=[];transitions=[]
    for serial,item in publications.items():
        if serial==1:continue
        previous=publications[serial-1];read=copies.get(serial-1)
        if item['context']!=previous['context']:
            transitions.append({'previous':serial-1,'current':serial,
                'kind':'decoded_stream_retirement' if kind in ('decoded','rgb-frame','rgb-packet') else 'pose_generation_context_change',
                'old_context':previous['context'],'new_context':item['context']})
        if item['overwrite']:
            if read is not None:
                require(read['started_ns']<=item['finished_ns'] and read['ack_ns']>=item['started_ns'],
                        'replacement_read_ack_race_not_evidenced')
                disposition='copied_during_replacement'
            else:disposition='superseded_before_copy' if item['context']==previous['context'] else 'pending_context_retired'
            replacements.append({'old':previous,'new':item,'disposition':disposition,'read':read})
        else:
            require(read is not None and read['started_ns']<=item['finished_ns'],'unexplained_unread_predecessor')
    last=len(publications);pending_value=receipt.get('pending')
    retired_at_close=last>0 and last not in copies
    if retired_at_close:
        require(type(pending_value) is dict and pending_value.get('publication')==last
                and pending_value.get('binding')==publications[last]['binding'],'pending_close_identity')
        expected=[publications[last]['context'],publications[last]['sequence'],publications[last]['original_ns'],publications[last]['fingerprint']]
        require(json.dumps(pending_value.get('identity'),separators=(',',':'),allow_nan=False)
                ==json.dumps(expected,separators=(',',':')),'pending_original_identity')
    else:require(pending_value is None,'unexplained_pending_value')
    return {'endpoint':endpoint,'slot_id':receipt['slot_id'],'attempts':attempts,'publications':last,
        'copies':len(copies),'raw_overwrites':raw_overwrites,'filtered':filtered,
        'replacement_edges':replacements,'context_transitions':transitions,
        'last_pending_retired_at_owned_close':retired_at_close,
        'publication_records':list(publications.values())}


def account_latest_handoffs(endpoints, delivery, *, owned_sources_closed,pose_history_policy=None):
    checks={'latest_handoff_owned_sources_closed':owned_sources_closed is True}
    evidence={'policy':POLICY,'endpoints':{},'errors':{},
        'scope':'Exact SPSC publication/copy/ack and retirement accounting; no executor acceptance or headset presentation inferred.'}
    if type(endpoints) is not dict or set(endpoints)!=set(ENDPOINTS):
        checks['latest_handoff_endpoint_evidence_complete']=False
        return checks,evidence
    for endpoint in ENDPOINTS:
        try:evidence['endpoints'][endpoint]=reconcile_endpoint(endpoints[endpoint],endpoint,pose_history_policy=pose_history_policy)
        except (KeyError,TypeError,ValueError,IndexError) as error:evidence['errors'][endpoint]=type(error).__name__+':'+str(error)
    checks['latest_handoff_endpoint_evidence_complete']=not evidence['errors']
    checks['latest_handoff_nonvacuous']=not evidence['errors'] and all(row['publications']>0 for row in evidence['endpoints'].values())
    matched=not evidence['errors']
    if matched:
        try:
            for side in ('before','after'):
                snapshot=delivery[side]['transport'];at=snapshot['sample_ns'];require(integer(at),'counter_snapshot_clock')
                for key,names in (('intent_handoff_replaced',('received_left','received_right')),('decoded_handoff_replaced',('decoded',))):
                    expected=sum(p['overwrite'] for name in names for p in evidence['endpoints'][name]['publication_records'] if p['finished_ns']<=at)
                    require(snapshot['native'].get(key)==expected,'counter_snapshot_publication_mismatch:'+side+':'+key)
        except (KeyError,TypeError,ValueError) as error:
            matched=False;evidence['errors']['counters']=type(error).__name__+':'+str(error)
    checks['latest_handoff_raw_counters_match_journals']=matched
    for endpoint in evidence['endpoints'].values():endpoint.pop('publication_records')
    return checks,evidence


def finalize_latest_handoffs(result, configuration):
    if configuration.get('latest_handoff_policy')!=POLICY:return
    checks=result.setdefault('checks',{})
    native=result.get('native_route',{});transport=native.get('transport') or {}
    operator=result.get('operator',{});actions=result.get('action_route',{}).get('client',{})
    closed=(operator.get('alive') is False and actions.get('alive') is False
        and type(transport.get('native_exit_code')) is int
        and transport.get('owned_ports_closed') is True)
    delivery=result.get('delivery_counters',{})
    history_policy=configuration.get('original_pose_history')
    if history_policy is not None:
        checks['original_pose_history_transport_binding']=transport.get('received_pose_history_policy')==history_policy
    receipt_checks,evidence=account_latest_handoffs(transport.get('latest_handoffs'),delivery,owned_sources_closed=closed,
        pose_history_policy=history_policy)
    checks.update(receipt_checks)
    evidence['legacy_zero_replacement_predicate']=checks.get('no_nominal_native_rejection_or_handoff_loss')
    deltas=delivery.get('native_deltas',{})
    excluded={'intent_handoff_replaced','decoded_handoff_replaced'}
    zero_actual_losses=(bool(deltas) and all(type(value) is int and value==0 for key,value in deltas.items() if key not in excluded))
    checks['no_nominal_native_rejection_or_handoff_loss']=bool(
        all(receipt_checks.values()) and zero_actual_losses
        and checks.get('delivery_counter_endpoints_fresh') and checks.get('nominal_delivery_counters_coherent'))
    evidence['zero_actual_native_losses']=zero_actual_losses
    result['latest_handoff_accounting']=evidence
