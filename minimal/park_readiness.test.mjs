import {test} from 'node:test';import assert from 'node:assert/strict';import {writeJson} from '../neck-follow/candidate/operator/camera/control-wire.mjs';import {createParkReadiness} from './park_readiness.mjs';
const to64=x=>Buffer.from(writeJson(x)).toString('base64');
function fixture(){
 const stamp={session_epoch:'session',config_hash:'config',model_hash:'model',stop_generation:0,scene_revision:0,calibration_revision:1};const gens=[5,5];
 const state={stamp,grabGenerations:gens,enabled:true,stopped:false,calibrated:true,granted:[],feedback:{label:'Ready'}};
 const rows=[];
 for(const [type,channel,generation] of [['focus','global',0],['tracking','left',5],['tracking','right',5]]){
  const a={...stamp,kind:'action',version:1,action_type:type,channel,grab_generation:generation,robot_id:'sim',participant_id:'operator',action_id:type+channel,sequence:3,source_time_ns:1100,clock_epoch:'browser',payload:{pressed:true,edge_generation:0,edge_source_ns:1000}};
  const ack={...stamp,kind:'action_ack',version:1,action_type:type,channel,grab_generation:generation,robot_id:'sim',participant_id:'operator',action_id:a.action_id,sequence:a.sequence,accepted:true,reason:'state_applied',ack_time_ns:8000,grab_generations:[...gens],anchor:null,observation_sequence:null,reference:null,reset_serial:null};
  rows.push({kind:'offer-receipt',accepted:true,packet:{kind:'action',bytes:to64(a)}},{kind:'ack-receipt',sender:'simulator',clientAdmitted:true,bytes:to64(ack)});
 }
 return {original_ns:'1200',state,http:{rows}};
}
test('all fresh exact owner joins are required',()=>{const row=fixture(),p=createParkReadiness('1000','session','wan-mujoco-v2');p.observe(row);assert.equal(p.ready(row),true);});
for(const [name,change] of [
 ['missing tracking ACK',r=>r.http.rows.pop()],
 ['rejected tracking ACK',r=>{const q=r.http.rows[5],v=JSON.parse(Buffer.from(q.bytes,'base64'));v.accepted=false;q.bytes=to64(v)}],
 ['not admitted by browser',r=>r.http.rows[5].clientAdmitted=false],
 ['wrong ACK sender',r=>r.http.rows[5].sender='operator'],
 ['unmatched ACK identity',r=>{const q=r.http.rows[5],v=JSON.parse(Buffer.from(q.bytes,'base64'));v.action_id='other';q.bytes=to64(v)}],
 ['wrong sequence',r=>{const q=r.http.rows[5],v=JSON.parse(Buffer.from(q.bytes,'base64'));v.sequence++;q.bytes=to64(v)}],
 ['wrong ACK authority',r=>{const q=r.http.rows[5],v=JSON.parse(Buffer.from(q.bytes,'base64'));v.calibration_revision++;q.bytes=to64(v)}],
 ['old generation',r=>r.state.grabGenerations=[6,5]],
 ['pre-release source',r=>{const q=r.http.rows[4],v=JSON.parse(Buffer.from(q.packet.bytes,'base64'));v.source_time_ns=1000;q.packet.bytes=to64(v)}],
 ['source expiry',r=>r.original_ns='500001100'],
 ['stopped',r=>r.state.stopped=true],
 ['grip remains',r=>r.state.granted=['left']],
 ['bad receipt bytes',r=>r.http.rows[5].bytes='!']
])test(name,()=>{const row=fixture();change(row);const p=createParkReadiness('1000','session','wan-mujoco-v2');p.observe(row);assert.equal(p.ready(row),false)});
test('a subsequent changed generation invalidates old witnesses',()=>{const row=fixture(),p=createParkReadiness('1000','session','wan-mujoco-v2');p.observe(row);assert.equal(p.ready(row),true);row.state.grabGenerations=[6,6];assert.equal(p.ready(row),false)});
test('bounded map cannot make unoffered ACK match',()=>{const row=fixture(),p=createParkReadiness('1000','session','wan-mujoco-v2');row.http.rows=row.http.rows.filter(q=>q.kind==='ack-receipt');p.observe(row);assert.equal(p.ready(row),false)});

for(const [profile,limit] of [['local-v1',200000000],['wan-mujoco-v1',400000000],['wan-mujoco-v2',500000000]]){
 test(`${profile} original source expiry is exact`,()=>{const row=fixture(),p=createParkReadiness('1000','session',profile);p.observe(row);row.original_ns=String(1100+limit-1);assert.equal(p.ready(row),true);row.original_ns=String(1100+limit);assert.equal(p.ready(row),false)});
}
test('unknown profile fails closed',()=>assert.throws(()=>createParkReadiness('1000','session','unknown')));

test('high-uptime exact owner ACK time above 2^53 is accepted without rounding',()=>{
 const row=fixture(),ownerTime=9007199254740993n;
 for(const r of row.http.rows.filter(r=>r.kind==='ack-receipt')){
  const ack=JSON.parse(Buffer.from(r.bytes,'base64').toString('utf8'));ack.ack_time_ns=ownerTime;r.bytes=to64(ack);
 }
 const p=createParkReadiness('1000','session','wan-mujoco-v2');p.observe(row);assert.equal(p.ready(row),true);
});
test('high-uptime source and release retain exact nanosecond boundary',()=>{
 const row=fixture(),base=9007199254740993n;
 for(const r of row.http.rows.filter(r=>r.kind==='offer-receipt')){
  const a=JSON.parse(Buffer.from(r.packet.bytes,'base64').toString('utf8'));
  a.source_time_ns=base+1n;a.payload.edge_source_ns=base;r.packet.bytes=to64(a);
 }
 row.original_ns=String(base+1n+499999999n);
 const p=createParkReadiness(base,'session','wan-mujoco-v2');p.observe(row);assert.equal(p.ready(row),true);
 row.original_ns=String(base+1n+500000000n);assert.equal(p.ready(row),false);
 const p2=createParkReadiness(base+1n,'session','wan-mujoco-v2');p2.observe(row);assert.equal(p2.ready(row),false);
});
