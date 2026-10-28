import test from 'node:test';
import assert from 'node:assert/strict';
import {G4ActionEvidence, retainMotionMarkers, grabGenerationOrder, terminalEvidenceDrained} from './g4_ack_evidence.mjs';

function ack(evidence,type,side,pressed,source,actionId=`${type}-${side}-${pressed}-${source}`){
  const action={action_id:actionId,action_type:type,channel:side,sequence:source,
    source_time_ns:BigInt(source),payload:{pressed}};
  evidence.offer(action);
  evidence.acknowledge({action_id:actionId,action_type:type,channel:side,sequence:source,
    accepted:true,ack_time_ns:BigInt(source+1)},
  {client_admitted:true,received_ns:source+2});
  return actionId;
}

test('repeated state heartbeats stay bounded and preserve fresh event witnesses',()=>{
  const evidence=new G4ActionEvidence();
  let source=0;
  for(let i=0;i<25_000;i++){
    ack(evidence,'tracking','left',true,++source);
    ack(evidence,'tracking','right',true,++source);
    ack(evidence,'release','left',false,++source);
    ack(evidence,'release','right',false,++source);
    assert.ok(evidence.counts.states<=8);
    assert.equal(evidence.counts.pending,0);
  }
  assert.deepEqual(evidence.counts,{pending:0,grabs:0,states:4});
  const floor=BigInt(source);
  const losses={
    tracking_left:ack(evidence,'tracking','left',false,++source),
    release_left:ack(evidence,'release','left',false,++source),
    tracking_right:ack(evidence,'tracking','right',false,++source),
    release_right:ack(evidence,'release','right',false,++source),
  };
  const restores={
    tracking_left:ack(evidence,'tracking','left',true,++source),
    tracking_right:ack(evidence,'tracking','right',true,++source),
  };
  for(const side of ['left','right']){
    const trackingLoss=evidence.stateAck('tracking',side,false,floor)[0];
    const gripLoss=evidence.stateAck('release',side,false,floor)[0];
    const trackingRestore=evidence.stateAck('tracking',side,true,floor)[0];
    assert.equal(trackingLoss.action.action_id,losses[`tracking_${side}`]);
    assert.equal(gripLoss.action.action_id,losses[`release_${side}`]);
    assert.equal(trackingRestore.action.action_id,restores[`tracking_${side}`]);
    assert.ok(trackingLoss.action.source_time_ns>=floor);
    assert.ok(trackingRestore.action.source_time_ns>trackingLoss.action.source_time_ns);
  }
  assert.deepEqual(evidence.counts,{pending:0,grabs:0,states:6});
  for(let i=0;i<200;i++){
    const side=i%2?'right':'left';
    const actionId=`grant-${i}`;
    const action={action_id:actionId,action_type:'begin_grab',channel:side,sequence:i+1,
      source_time_ns:BigInt(++source),payload:{selection:{mode:'direct_proximity_v1'}}};
    evidence.offer(action);
    evidence.acknowledge({action_id:actionId,action_type:'begin_grab',channel:side,
      sequence:i+1,accepted:true,ack_time_ns:BigInt(source+1)},
    {client_admitted:true,received_ns:source+2});
  }
  assert.deepEqual(evidence.counts,{pending:0,grabs:200,states:6});
});

test('restore must follow both original losses and survives later heartbeats',()=>{
  for(const releaseFirst of [false,true]){
    const e=new G4ActionEvidence();
    ack(e,'tracking','left',true,5);
    ack(e,releaseFirst?'release':'tracking','left',false,10);
    ack(e,releaseFirst?'tracking':'release','left',false,10);
    const losses=[...e.stateAck('tracking','left',false),...e.stateAck('release','left',false)];
    assert.equal(e.freshRestore('left',losses),null);
    const restored=ack(e,'tracking','left',true,20);
    const frozen=e.freshRestore('left',losses);
    assert.equal(frozen.action.action_id,restored);
    ack(e,'tracking','left',true,30);
    // Grab source25 is after the retained restore; a newer heartbeat cannot erase it.
    assert.ok(frozen.action.source_time_ns<25n);
    assert.ok(e.freshRestore('left',losses).action.source_time_ns>25n);
    assert.throws(()=>e.freshRestore('right',losses),/Both original/);
  }
});
test('drained motion markers retain just two independent original witnesses',()=>{
  const held=new Map(),queue=[{name:'motion_start',source_ns:'10'},{name:'event',source_ns:'11'}];
  retainMotionMarkers(held,queue.splice(0));
  assert.equal(queue.length,0);assert.equal(held.size,1);
  const end={name:'motion_end',source_ns:'7210000000010'};
  retainMotionMarkers(held,[end]);end.source_ns='changed';
  assert.equal(held.get('motion_start').source_ns,'10');
  assert.equal(held.get('motion_end').source_ns,'7210000000010');
  assert.equal(held.size,2);
  assert.throws(()=>retainMotionMarkers(held,[{name:'motion_start'}]),/duplicate/);
});
test('original accepted generations may skip but cannot repeat, regress or change sides',()=>{
  const rows=[3,7].map((generation,i)=>({action:{channel:'left'},ack:{channel:'left',action_id:`g${i}`,grab_generations:[generation,1]}}));
  assert.deepEqual(grabGenerationOrder(rows,'left'),[3,7]);
  for(const generation of [3,2]){
    const bad=structuredClone(rows);bad[1].ack.grab_generations[0]=generation;
    assert.throws(()=>grabGenerationOrder(bad,'left'),/distinct_monotonic/);
  }
  const duplicate=structuredClone(rows);duplicate[1].ack.action_id='g0';
  assert.throws(()=>grabGenerationOrder(duplicate,'left'),/distinct_monotonic/);
  assert.throws(()=>grabGenerationOrder(rows,'right'),/distinct_monotonic/);
});

test('terminal original drain waits for raw ACKs and every transport queue',()=>{
  const evidence=new G4ActionEvidence();
  const empty={pendingActions:0,pendingPoses:0,ordinaryTransport:{failed:false},
    stream:{pendingOffers:0,pendingBytes:0,bufferedBytes:0}};
  assert.equal(terminalEvidenceDrained(empty,evidence),true);
  for(const field of ['pendingActions','pendingPoses'])
    assert.equal(terminalEvidenceDrained({...empty,[field]:1},evidence),false);
  for(const field of ['pendingOffers','pendingBytes','bufferedBytes'])
    assert.equal(terminalEvidenceDrained({...empty,stream:{...empty.stream,[field]:1}},evidence),false);
  assert.equal(terminalEvidenceDrained({...empty,ordinaryTransport:{failed:true}},evidence),false);
  const action={action_id:'last-state',action_type:'tracking',channel:'left',sequence:1,
    source_time_ns:1n,payload:{pressed:true}};
  evidence.offer(action);assert.equal(terminalEvidenceDrained(empty,evidence),false);
  evidence.acknowledge({...action,accepted:true,ack_time_ns:2n},{received_ns:3,client_admitted:false});
  assert.equal(terminalEvidenceDrained(empty,evidence),true);
  assert.equal(evidence.rows().length,0); // Received stale ACK grants no event/authority.
});

test('active event keeps first losses and first subsequent restore despite heartbeats',()=>{
 const e=new G4ActionEvidence();e.beginEvent(10n);
 ack(e,'tracking','left',true,11);
 const firstTracking=ack(e,'tracking','left',false,12);
 const firstRelease=ack(e,'release','left',false,13);
 ack(e,'tracking','left',false,14);ack(e,'release','left',false,15);
 const firstRestore=ack(e,'tracking','left',true,16);ack(e,'tracking','left',true,17);
 const losses=[e.stateAck('tracking','left',false,10n)[0],e.stateAck('release','left',false,10n)[0]];
 assert.deepEqual(losses.map(x=>x.action.action_id),[firstTracking,firstRelease]);
 assert.equal(e.freshRestore('left',losses).action.action_id,firstRestore);
 e.endEvent();assert.equal(e.stateAck('tracking','left',true)[0].action.source_time_ns,17n);
});
