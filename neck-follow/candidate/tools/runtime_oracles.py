"""Independent, non-vacuous summaries for the scripted integration diagnostic.

These are fixture checks, not complete gate or actual headset acceptance.
"""
from __future__ import annotations

import numpy as np

SCHEDULE = {"first_grab": .1, "left_loss": 1.5, "left_release": 2.6,
            "stop": 2.8, "stop_release": 3.0, "reset_hold": 3.7,
            "reset_release": 5.75, "second_grab": 5.9, "video_freeze": 7.5}


def distribution(values):
    values = np.asarray(values, dtype=float)
    if values.size == 0:
        return {"n": 0}
    return {"n": int(values.size), **{name: float(np.percentile(values, p))
            for name, p in (("p50", 50), ("p95", 95), ("p99", 99))},
            "max": float(np.max(values))}


def owner_timing_oracle(records,profile):
    from teleop_v2.timing_policy import timing_limits
    limits=timing_limits(profile)
    work=[row.get('owner_cycle_wall_ns') for row in records]
    starts=[row.get('owner_cycle_started_ns') for row in records]
    valid=bool(records) and all(type(t) is int and t>=0 for t in work+starts)
    gap=np.diff(starts) if valid else np.array([])
    evidence={'limits':limits,'samples':len(records),'target_period_miss_count':sum(t>limits['period_ns'] for t in work) if valid else None,
        'work_distribution_ns':distribution(work) if valid else {},'start_gap_distribution_ns':distribution(gap) if valid else {}}
    if not limits['separate_ceiling']:return {},evidence
    return {'nominal_owner_timing_evidence_complete':bool(valid and len(records)>=100),
        'nominal_owner_target_p99':bool(valid and len(records)>=100 and np.percentile(work,99)<=limits['p99_ns']),
        'nominal_owner_start_gap_ceiling':bool(valid and len(gap)>0 and np.all((gap>0)&(gap<=limits['start_gap_ns'])))},evidence


def received_stop_oracle(actions,profile):
    from teleop_v2.timing_policy import timing_limits
    limit=min(timing_limits(profile)['work_ns'],65_000_000)
    rows=[a for a in actions if a.get('action')=='priority-stop-dispatch' and a.get('accepted') is True]
    valid=bool(rows)
    for row in rows:
        times=[row.get(k) for k in ('source_ns','native_received_ns','dispatch_started_ns','dispatch_finished_ns')]
        valid=bool(valid and all(type(t) is int for t in times) and times==sorted(times)
            and times[-1]-times[1]<=limit and row.get('latched_after') is True)
    return ({'received_stop_recognition_within_owner_budget':valid,
            'received_stop_new_latch_exercised':any(a.get('latched_before') is False and a.get('latched_after') is True for a in rows)},
        {'budget_ns':limit,'rows':rows,'scope':'Original native receipt to completed owner dispatch; source-to-receipt delay remains separately visible.'})


def integration_oracles(records, actions, profile):
    checks, evidence = {}, {}
    source_rows = [(row, channel, row.get("committed_sources", {}).get(channel)) for row in records
                   for channel in ("left", "right") if row["modes"][channel] == "pursuit"]
    ages = [row["time_ns"]-source["earliest_ns"] for row, _, source in source_rows if source is not None]
    checks["committed_original_source_expiry"] = bool(ages) and len(ages) == len(source_rows) and all(0 <= age < 200_000_000 for age in ages)
    evidence["pursuit_conservative_source_age_ns"] = distribution(ages)
    for name, start, end, channels, expected_reasons in (
        ("left_source_loss", SCHEDULE["left_loss"], SCHEDULE["left_release"], ("left",), {"source_expired", "pursuit_authority_boundary"}),
        ("moving_stop", SCHEDULE["stop"], SCHEDULE["second_grab"], ("right",), {"stop"}),
        ("presentation_freeze", SCHEDULE["video_freeze"], float("inf"), ("left", "right"), {"video_stale"}),
    ):
        before = [r for r in records if start-.15 <= r["elapsed_s"] < start]
        after = [r for r in records if start <= r["elapsed_s"] < end]
        details = {}
        for channel in channels:
            index = slice(0, 7) if channel == "left" else slice(7, 14)
            active = [r for r in before if r["modes"][channel] == "pursuit"
                      and max(abs(v) for v in r["reference_velocity"][index]) > 1e-4]
            stopped = [r for r in after if r["modes"][channel] == "hold"
                       and max(abs(v) for v in r["velocity"][index]) <= profile["stationary_velocity_rad_s"]
                       and max(abs(a) for a in r["acceleration"][index]) <= profile["stationary_acceleration_rad_s2"]]
            details[channel] = {"active_before_injection": bool(active),
                "measured_rest_after_injection": bool(stopped),
                "first_measured_rest_s": None if not stopped else stopped[0]["elapsed_s"],
                "braking_seen": any(r["modes"][channel] == "braking" for r in after),
                "expected_reason_seen": any(r.get("reasons", {}).get(channel) in expected_reasons for r in after),
                "no_reacceleration": bool(stopped) and all(r["modes"][channel] != "pursuit"
                    and max(abs(v) for v in r["velocity"][index]) <= profile["stationary_velocity_rad_s"]
                    for r in after if r["elapsed_s"] >= stopped[0]["elapsed_s"])}
        evidence[name] = details
        checks[name+"_exercised_while_moving"] = all(d["active_before_injection"] for d in details.values())
        checks[name+"_reached_measured_rest"] = all(d["measured_rest_after_injection"] for d in details.values())
        checks[name+"_expected_reason"] = all(d["expected_reason_seen"] for d in details.values())
        checks[name+"_no_reacceleration"] = all(d["no_reacceleration"] for d in details.values())
    right = [r for r in records if SCHEDULE["left_loss"]+.2 <= r["elapsed_s"] < SCHEDULE["left_release"]]
    right_travel = 0. if len(right) < 2 else float(np.max(np.abs(
        np.asarray(right[-1]["position"])[7:]-np.asarray(right[0]["position"])[7:])))
    evidence["right_joint_travel_after_left_expiry_rad"] = right_travel
    reference_travel = np.zeros(7) if len(right)<2 else np.asarray(right[-1]["reference"])[7:]-np.asarray(right[0]["reference"])[7:]
    measured_travel = np.zeros(7) if len(right)<2 else np.asarray(right[-1]["position"])[7:]-np.asarray(right[0]["position"])[7:]
    checks["right_continues_after_left_expiry"] = (right_travel > 1e-4 and np.max(np.abs(reference_travel)) > 1e-4
        and float(np.dot(reference_travel,measured_travel)) > 0
        and sum(r["modes"]["right"] == "pursuit" for r in right) >= 10)
    checks["both_grabs_accepted"] = all(any(a.get("action")==label and a.get("channel")==channel and a.get("accepted")
        for a in actions) for label in ("first-grab","second-grab") for channel in ("left","right"))
    evidence["executor_wall_ns"] = distribution([r["executor_call_wall_ns"] for r in records])
    evidence["executor_thread_cpu_ns"] = distribution([r["executor_thread_cpu_ns"] for r in records])
    evidence["scheduler_lateness_ns"] = distribution([r["scheduler_lateness_ns"] for r in records])
    for key in ("media_poll_wall_ns", "media_poll_thread_cpu_ns", "action_dispatch_wall_ns", "action_dispatch_thread_cpu_ns", "owner_cycle_wall_ns", "owner_cycle_thread_cpu_ns"):
        evidence[key] = distribution([r[key] for r in records if key in r])
    evidence["limitations"] = ["Fault rest checks are not a complete worst-case braking proof",
        "Scripted virtual presentation is not actual headset display evidence",
        "Per-substep runtime guard evidence is required in addition to these 100 Hz observations"]
    return checks, evidence


def delivery_counters_oracle(before,after,nominal_end_ns):
    """Fresh rejection counters, not a sent/received/ACK identity ledger."""
    checks={}
    deltas={}
    fresh=(isinstance(after.get('source_sample_ns'),int)
        and after['source_sample_ns']>nominal_end_ns
        and isinstance(after.get('transport',{}).get('sample_ns'),int)
        and after['transport']['sample_ns']>nominal_end_ns)
    checks['delivery_counter_endpoints_fresh']=fresh
    paths=[('source',name) for name in ('send_offer_rejected','local_command_rejected','pending_expired')]
    paths += [('owner',name) for name in ('input_offer_drops','ack_offer_drops')]
    paths += [('parent_source',name) for name in ('command_offer_rejected','ack_offer_rejected')]
    paths += [('transport','parent_ack_offer_rejected')]
    valid=True
    for group,key in paths:
        old=before.get(group,{}).get(key);new=after.get(group,{}).get(key)
        if type(old) is not int or type(new) is not int or new<old:
            valid=False;deltas[group+'.'+key]=None
        else:deltas[group+'.'+key]=new-old
    old_rejections=before.get('transport',{}).get('rejections')
    new_rejections=after.get('transport',{}).get('rejections')
    if not isinstance(old_rejections,dict) or not isinstance(new_rejections,dict):valid=False
    else:
        for key in old_rejections.keys()|new_rejections.keys():
            if not key.endswith('_capacity'):continue
            old,new=old_rejections.get(key,0),new_rejections.get(key,0)
            if type(old) is not int or type(new) is not int or new<old:
                valid=False;deltas['native.'+key]=None
            else:deltas['native.'+key]=new-old
    checks['no_nominal_offer_or_capacity_loss']=fresh and valid and all(v==0 for v in deltas.values())
    native_deltas={}
    if isinstance(old_rejections,dict) and isinstance(new_rejections,dict):
        for key in old_rejections.keys()|new_rejections.keys():
            old,new=old_rejections.get(key,0),new_rejections.get(key,0)
            if type(old) is not int or type(new) is not int or new<old:
                valid=False;native_deltas['rejections.'+key]=None
            else:native_deltas['rejections.'+key]=new-old
    for key in ('intent_handoff_dropped','intent_handoff_replaced','decoded_handoff_dropped','decoded_handoff_replaced'):
        old=before.get('transport',{}).get('native',{}).get(key)
        new=after.get('transport',{}).get('native',{}).get(key)
        if type(old) is not int or type(new) is not int or new<old:
            valid=False;native_deltas[key]=None
        else:native_deltas[key]=new-old
    checks['nominal_delivery_counters_coherent']=valid
    checks['no_nominal_native_rejection_or_handoff_loss']=fresh and valid and all(v==0 for v in native_deltas.values())
    return checks,{'before':before,'after':after,'deltas':deltas,'nominal_end_ns':nominal_end_ns,
        'native_deltas':native_deltas,
        'scope':'cumulative rejection/offer/capacity/handoff counters only, not end-to-end completion; startup totals retained; final endpoints may include bounded post-window draining'}


def action_completion_oracle(client, start_ns, end_ns):
    """Join offered source identities to ACKs validated by the client core.

    A qualified server rejection is a completed exchange, not successful
    requested behavior. Acquisition/reset and motion oracles remain separate.
    """
    offered={}
    duplicate_ids=[]
    history=client.get('history',[])
    for row in history:
        if row.get('kind')!='sent' or row.get('offered') is not True:continue
        source=row.get('source_ns')
        if type(source) is not int or not start_ns<=source<=end_ns:continue
        identity=row.get('action_id')
        if identity in offered:duplicate_ids.append(identity)
        offered[identity]=row
    acknowledged={}
    mismatches=[]
    for row in history:
        identity=row.get('action_id')
        if row.get('kind')!='ack' or identity not in offered:continue
        sent=offered[identity]
        if any(row.get(key)!=sent.get(key) for key in ('action_type','channel')):
            mismatches.append(identity)
        else:acknowledged[identity]=row
    missing=sorted(offered.keys()-acknowledged.keys())
    complete=(client.get('history_truncated')==0 and bool(offered)
        and not missing and not mismatches and not duplicate_ids)
    return {'nominal_actions_client_acknowledged':complete},{
        'scope':'offered original-source identities inside nominal window; authenticated client-core ACKs, including server rejections',
        'window_start_ns':start_ns,'window_end_ns':end_ns,'offered':len(offered),
        'acknowledged':len(acknowledged),'accepted':sum(row.get('accepted') is True for row in acknowledged.values()),
        'rejected':sum(row.get('accepted') is False for row in acknowledged.values()),
        'missing_ids':missing,'mismatched_ids':mismatches,'duplicate_sent_ids':duplicate_ids,
        'history_truncated':client.get('history_truncated')}
