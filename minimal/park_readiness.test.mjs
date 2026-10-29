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

function healthPair(slot,pressed,source,id){
 const template=fixture(),index=slot==='focus:global'?0:slot==='tracking:left'?2:4;
 const action=JSON.parse(Buffer.from(template.http.rows[index].packet.bytes,'base64').toString('utf8'));
 action.action_id=id;action.sequence=source;action.source_time_ns=BigInt(source);action.payload.pressed=pressed;action.payload.edge_generation=1;action.payload.edge_source_ns=BigInt(source);
 const ack=JSON.parse(Buffer.from(template.http.rows[index+1].bytes,'base64').toString('utf8'));
 ack.action_id=id;ack.sequence=source;
 return [{kind:'offer-receipt',accepted:true,packet:{kind:'action',bytes:to64(action)}},{kind:'ack-receipt',sender:'simulator',clientAdmitted:true,bytes:to64(ack)}];
}
for(const slot of ['focus:global','tracking:left','tracking:right'])for(const path of ['accepted','refused-offer','local-refusal']){
 test(`${slot} ${path} false fences a previous witness until newer acknowledged true`,()=>{
  const row=fixture(),p=createParkReadiness('1000','session','wan-mujoco-v2');p.observe(row);assert.equal(p.ready(row),true);
  const [loss]=healthPair(slot,false,1200,'loss'+slot);if(path==='refused-offer')loss.accepted=false;if(path==='local-refusal'){loss.kind='local-action-rejection';delete loss.accepted;loss.reason='action_capacity';}
  row.original_ns='1250';row.http.rows=[loss];p.observe(row);assert.equal(p.ready(row),false);
  row.original_ns='1400';row.http.rows=healthPair(slot,true,1300,'new'+slot);p.observe(row);assert.equal(p.ready(row),true);
 });
}
test('late positive ACK from before a tracking loss cannot restore readiness',()=>{
 const row=fixture(),p=createParkReadiness('1000','session','wan-mujoco-v2'),late=row.http.rows[3];
 row.http.rows.splice(3,1);p.observe(row);assert.equal(p.ready(row),false);
 row.http.rows=[healthPair('tracking:left',false,1200,'loss')[0],late];row.original_ns='1250';p.observe(row);assert.equal(p.ready(row),false);
 row.http.rows=healthPair('tracking:left',true,1300,'new');row.original_ns='1400';p.observe(row);assert.equal(p.ready(row),true);
});
for(const slot of ['focus:global','tracking:left','tracking:right'])test(`${slot} genuine sampled loss fences readiness even without a transport record`,()=>{
 const row=fixture(),p=createParkReadiness('1000','session','wan-mujoco-v2');p.observe(row);assert.equal(p.ready(row),true);
 const sample={source_ns:'1200',focus:true,controllers:{left:{tracked:true},right:{tracked:true}},state:{stamp:row.state.stamp}};
 if(slot==='focus:global')sample.focus=false;else sample.controllers[slot.split(':')[1]].tracked=false;
 row.samples=[sample];row.http.rows=[];row.original_ns='1250';p.observe(row);assert.equal(p.ready(row),false);
 row.samples=[];row.http.rows=healthPair(slot,true,1300,'new');row.original_ns='1400';p.observe(row);assert.equal(p.ready(row),true);
});
test('older delayed positive ACK cannot replace newer witness',()=>{
 const row=fixture(),p=createParkReadiness('1000','session','wan-mujoco-v2');p.observe(row);
 const [older,olderAck]=healthPair('tracking:left',true,1200,'older');
 row.http.rows=[older,...healthPair('focus:global',true,1300,'focus-new'),...healthPair('tracking:right',true,1300,'right-new'),...healthPair('tracking:left',true,1300,'newer')];p.observe(row);
 row.http.rows=[olderAck];p.observe(row);row.original_ns='500001250';assert.equal(p.ready(row),true);
});
test('loss at same original time as positive witness remains fenced',()=>{
 const row=fixture(),p=createParkReadiness('1000','session','wan-mujoco-v2');p.observe(row);
 row.http.rows=[healthPair('tracking:left',false,1100,'equal-loss')[0]];p.observe(row);assert.equal(p.ready(row),false);
});
test('pre-release sampled loss is ignored regardless of stamp',()=>{
 const row=fixture(),p=createParkReadiness('1000','session','wan-mujoco-v2');p.observe(row);
 row.http.rows=[];row.samples=[{source_ns:'1000',focus:false,controllers:{left:{tracked:true},right:{tracked:true}}}];
 p.observe(row);assert.equal(p.ready(row),true);
});
test('sampled loss uses exact original time beyond Number safe integer',()=>{
 const row=fixture(),base=9007199254740993n,p=createParkReadiness(base,'session','wan-mujoco-v2');
 for(const r of row.http.rows.filter(r=>r.kind==='offer-receipt')){
  const a=JSON.parse(Buffer.from(r.packet.bytes,'base64').toString('utf8'));a.source_time_ns=base+1n;a.payload.edge_source_ns=base;r.packet.bytes=to64(a);
 }
 row.original_ns=String(base+1n);p.observe(row);assert.equal(p.ready(row),true);
 row.http.rows=[];row.samples=[{source_ns:String(base+2n),focus:false,state:{stamp:{session_epoch:'session'}}}];row.original_ns=String(base+2n);p.observe(row);assert.equal(p.ready(row),false);
});
test('a delayed older false cannot fence a newer acknowledged true',()=>{
 const row=fixture(),p=createParkReadiness('1000','session','wan-mujoco-v2');p.observe(row);assert.equal(p.ready(row),true);
 row.http.rows=[healthPair('tracking:left',false,1050,'older-loss')[0]];p.observe(row);assert.equal(p.ready(row),true);
});

function capturedSample(){return {source_ns:'1200',focus:true,neutral:true,y:false,b:false,x:false,controllers:{left:{tracked:true},right:{tracked:true}},state:{stamp:{session_epoch:'session'}}};}
for(const [name,mutate] of [
 ['foreign session',s=>s.state.stamp.session_epoch='other'],
 ['missing state',s=>delete s.state],
 ['missing stamp',s=>delete s.state.stamp],
])test(`${name} cannot hide a sampled loss`,()=>{
 const row=fixture(),p=createParkReadiness('1000','session','wan-mujoco-v2');p.observe(row);assert.equal(p.ready(row),true);
 const sample=capturedSample();sample.focus=false;mutate(sample);row.samples=[sample];row.http.rows=[];row.original_ns='1250';p.observe(row);assert.equal(p.ready(row),false);
});
for(const [name,mutate] of [
 ['missing focus',s=>delete s.focus],['null focus',s=>s.focus=null],['nonboolean focus',s=>s.focus=1],
 ['missing controllers',s=>delete s.controllers],['null controllers',s=>s.controllers=null],
 ['missing left controller',s=>delete s.controllers.left],['null left controller',s=>s.controllers.left=null],
 ['missing left tracked',s=>delete s.controllers.left.tracked],['null left tracked',s=>s.controllers.left.tracked=null],
 ['missing right tracked',s=>delete s.controllers.right.tracked],['null right tracked',s=>s.controllers.right.tracked=null],
])test(`${name} is not healthy`,()=>{
 const row=fixture(),p=createParkReadiness('1000','session','wan-mujoco-v2');p.observe(row);assert.equal(p.ready(row),true);
 const sample=capturedSample();mutate(sample);row.samples=[sample];row.http.rows=[];row.original_ns='1250';p.observe(row);assert.equal(p.ready(row),false);
});
for(const [name,value] of [['missing',undefined],['null',null],['number',1200],['bigint',1200n],['empty',''],['negative','-1'],['exponent','1e3'],['overflow','9223372036854775808']])test(`invalid ${name} original sample time throws`,()=>{
 const row=fixture(),p=createParkReadiness('1000','session','wan-mujoco-v2');p.observe(row);const sample=capturedSample();sample.source_ns=value;row.samples=[sample];row.http.rows=[];
 assert.throws(()=>p.observe(row),/invalid original sample time/);
});
test('newer exact TRUE/ACK restores readiness after unknown sampled health',()=>{
 const row=fixture(),p=createParkReadiness('1000','session','wan-mujoco-v2');p.observe(row);assert.equal(p.ready(row),true);
 const sample=capturedSample();sample.controllers=null;row.samples=[sample];row.http.rows=[];row.original_ns='1250';p.observe(row);assert.equal(p.ready(row),false);
 row.samples=[];row.http.rows=[...healthPair('tracking:left',true,1300,'left-new'),...healthPair('tracking:right',true,1300,'right-new')];row.original_ns='1400';p.observe(row);assert.equal(p.ready(row),true);
});
