import test from 'node:test';
import assert from 'node:assert/strict';
import {CapturedStereo,ClockProof,FrameSelection,ViewOrigin,point,ns,drawingBufferReady,drawMatchesFrame} from './rgb-view.mjs';

const I=[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1];
const expected={model:'model',mount:'measured-camera',profile:'profile'};
function fixture({id=1,time='1000000000',epoch='capture-1',baseline=.064}={}) {
  const left=I.slice(),right=I.slice();left[3]=-baseline/2;right[3]=baseline/2;
  const capture={reference:{epoch,frame_id:id,profile_hash:expected.profile},
    source:{clock_epoch:'robot-clock',original_ns:time},model_hash:expected.model,mount_hash:expected.mount,
    left:{width:320,height:240,fx:225,fy:225,cx:170,cy:120},
    right:{width:320,height:240,fx:225,fy:225,cx:155,cy:125},left_world:left,right_world:right,
    wrists_world:[['left',[-.15,.1,.8],[1,0,0,0,1,0,0,0,1]],['right',[.15,.1,.8],[1,0,0,0,1,0,0,0,1]]]};
  return {metadata:{schema:'stereo-rgb-v1',capture,raster:{width:640,height:240}},
    decoded:{reference:structuredClone(capture.reference),original_ns:time,clock_epoch:'robot-clock',width:640,height:240}};
}
function frame(options) {const {metadata,decoded}=fixture(options);return new CapturedStereo(metadata,decoded,expected);}
test('causal receipt qualifies fresh RGB without extending its original expiry',()=>{
  const f=frame(),now='1001000000';
  const wide=new ClockProof({epoch:'robot-clock',localSent:'980000000',sourceReceived:'980000000',sourceSent:'980000000',localReceived:'1000000000',lifetime:'1000000000',driftPpm:0});
  assert.equal(f.usable(now,wide),false);
  f.noteReceipt(now);
  assert.equal(f.usable(now,wide),true);
  assert.equal(f.validUntilNs(now,wide),1500000000n);
  assert.equal(f.usable('1500000000',wide),false);
  assert.throws(()=>f.noteReceipt('1100000000'));
  const future=frame({time:'1100000000'});future.noteReceipt(now);
  assert.equal(future.usable(now,wide),false);
  const contradictory=new ClockProof({epoch:'robot-clock',localSent:'980000000',sourceReceived:'880000000',sourceSent:'880000000',localReceived:'1000000000',lifetime:'1000000000',driftPpm:0});
  assert.equal(f.usable(now,contradictory),false);
  assert.equal(f.usable(now,null),false);
});
function proof({offset=0n,driftPpm=0,delay=0n}={}) {
  return new ClockProof({epoch:'robot-clock',localSent:String(900000000n+offset-delay),sourceReceived:'900000000',
    sourceSent:'900000000',localReceived:String(900000000n+offset+delay),lifetime:'2000000000',driftPpm});
}
test('a slower authenticated exchange retains valid clock knowledge with exact drift widening',()=>{
  const first=new ClockProof({epoch:'r',localSent:'998000000',sourceReceived:'1000000000',sourceSent:'1000000000',localReceived:'1002000000',lifetime:'1000000000',driftPpm:100});
  const second=new ClockProof({epoch:'r',localSent:'1100000000',sourceReceived:'1200000000',sourceSent:'1200000000',localReceived:'1300000000',lifetime:'1000000000',driftPpm:100});
  const refined=second.refine(first),widening=29800n;
  assert.equal(refined.lower,first.lower-widening);
  assert.equal(refined.upper,first.upper+widening);
  assert.equal(refined.established,second.established);assert.equal(refined.expires,second.expires);
  assert.ok(Object.isFrozen(refined));assert.equal(first.upper,2000400n);
  const [early,late]=refined.bounds('1180000000','1300000000');
  assert.ok(early<=1180000000n&&late>=1180000000n);
  assert.ok(late-early<5000000n);assert.ok(second.upper-second.lower>200000000n);
  assert.throws(()=>refined.bounds('1180000000','2300000001'),/expired/);
});
test('clock refinement refuses contradictions and different epoch, drift or order',()=>{
  const make=(args={})=>new ClockProof({epoch:'r',localSent:'1000000000',sourceReceived:'1000000000',sourceSent:'1000000000',localReceived:'1000000000',lifetime:'1000000000',driftPpm:0,...args});
  const first=make();
  assert.throws(()=>first.refine(first),/order/);
  for(const change of[{epoch:'other'},{driftPpm:100}])
    assert.throws(()=>make({localSent:'1200000000',sourceReceived:'1200000000',sourceSent:'1200000000',localReceived:'1200000000',...change}).refine(first),/identity/);
  assert.throws(()=>make({localSent:'1200000000',sourceReceived:'1190000000',sourceSent:'1190000000',localReceived:'1200000000'}).refine(first),/conflict/);
  const expired=make({localSent:'2100000000',sourceReceived:'2090000000',sourceSent:'2090000000',localReceived:'2100000000'});
  assert.equal(expired.refine(first),expired);assert.equal(expired.refine(null),expired);
});
test('refinement cannot make original stale pixels current',()=>{
  const f=frame();f.noteReceipt('1001000000');
  const first=proof();
  const next=new ClockProof({epoch:'robot-clock',localSent:'1200000000',sourceReceived:'1200000000',sourceSent:'1200000000',localReceived:'1400000000',lifetime:'1000000000',driftPpm:0}).refine(first);
  assert.equal(f.usable('1400000000',next),true);
  assert.equal(f.validUntilNs('1400000000',next),1500000000n);
  assert.equal(f.usable('1500000000',next),false);
});
const near=(a,b,tol=1e-9)=>assert.ok(Math.abs(a-b)<=tol,`${a} != ${b}`);

const graphics=()=>({drawingBufferWidth:640,drawingBufferHeight:480,NO_ERROR:0,isContextLost:()=>false,getError:()=>0});
test('valid desktop and XR buffers require actual live dimensions and no GL error',()=>{
  const gl=graphics();assert.equal(drawingBufferReady(gl,640,480),true);assert.equal(drawingBufferReady(gl),true);
});
for(const [name,change]of [
  ['lost',g=>g.isContextLost=()=>true],['zero width',g=>g.drawingBufferWidth=0],
  ['zero height',g=>g.drawingBufferHeight=0],['wrong width',g=>g.drawingBufferWidth=639],
  ['wrong height',g=>g.drawingBufferHeight=479],['noninteger',g=>g.drawingBufferWidth=640.5],
  ['boolean dimension',g=>g.drawingBufferHeight=true],['context error',g=>g.getError=()=>37442],
  ['query throws',g=>g.isContextLost=()=>{throw Error('unavailable');}],
])test('unusable draw refuses: '+name,()=>{const gl=graphics();change(gl);assert.equal(drawingBufferReady(gl,640,480),false);});
test('absent renderer and invalid requested raster never produce a draw',()=>{
  assert.equal(drawingBufferReady(null,640,480),false);assert.equal(drawingBufferReady(graphics(),true,480),false);
});
test('a presentation is tied to the exact successfully drawn original frame',()=>{
  const f=frame(),draw={displayed:true,reference:f.reference,originalNs:String(f.originalNs)};
  assert.equal(drawMatchesFrame(draw,f),true);
  for(const changed of [null,{}, {...draw,displayed:false},{...draw,reference:'other'},
    {...draw,originalNs:String(f.originalNs+1n)}])assert.equal(drawMatchesFrame(changed,f),false);
  assert.equal(drawMatchesFrame(draw,frame({id:2})),false);assert.equal(drawMatchesFrame(draw,{}),false);
});

test('desired goal projection uses the measured capture base rotation and translation for both eyes',()=>{
  const {metadata,decoded}=fixture();
  metadata.capture.base_world=[0,-1,0,.1,1,0,0,.05,0,0,1,.2,0,0,0,1];
  metadata.capture.wrists_world[0][1]=[-.1,.15,.8];
  const f=new CapturedStereo(metadata,decoded,expected),goal={position:[.1,.2,.6],orientation:[0,0,0,1]};
  for(const eye of ['left','right']){
    const measured=f.projectMeasuredWrist(eye,'left'),desired=f.projectGoalInBase(eye,goal);
    desired.pixel.forEach((x,i)=>near(x,measured.pixel[i]));desired.surface.forEach((x,i)=>near(x,measured.surface[i]));
    assert.equal(desired.measured,false);assert.equal(measured.measured,true);assert.equal(desired.sceneDepth,false);
  }
  metadata.capture.base_world[3]=9;assert.notEqual(f.capture().base_world[3],9);
});
test('missing capture base pose hides goal without replacing a missing measured wrist',()=>{
  const {metadata,decoded}=fixture();metadata.capture.wrists_world=[];
  const f=new CapturedStereo(metadata,decoded,expected);
  assert.equal(f.projectGoalInBase('left',{position:[0,0,.8]}),null);
  assert.equal(f.projectMeasuredWrist('left','left'),null);
});
test('invalid capture base reflection or mutable nonmatrix cannot qualify projection',()=>{
  for(const value of [[],I.slice(0,15),[...I.slice(0,15),2],I.map((x,i)=>i===0?-1:x)]){
    const {metadata,decoded}=fixture();metadata.capture.base_world=value;
    assert.throws(()=>new CapturedStereo(metadata,decoded,expected));
  }
});

test('calibrated RGB surfaces preserve every corner ray for both cropped eyes without depth',()=>{
  const f=frame();
  for(const side of ['left','right'])for(const d of [.25,1,4]) {
    const c=f.capture(),intr=c[side],T=c[side+'_world'],s=f.surface(side,d);
    assert.equal(s.sceneDepth,false);assert.equal(s.index.length,6);
    for(const [k,[u,v]] of [[0,0],[320,0],[0,240],[320,240]].entries()) {
      const p=[...s.positions.slice(3*k,3*k+3)];near(intr.fx*(p[0]-T[3])/p[2]+intr.cx,u,2e-5);
      near(intr.fy*p[1]/p[2]+intr.cy,v,2e-5);
    }
  }
});
test('visual scale changes only with IPD/baseline, not translation control gain',()=>{
  for(const baseline of [.058,.064,.070])for(const ipd of [.058,.064,.070]) {
    const f=frame({baseline});near(f.visualScale(ipd)*baseline,ipd);
    assert.throws(()=>f.visualScale(NaN));assert.throws(()=>f.visualScale(.1));
  }
});
test('finite metadata that overflows GPU positions cannot produce a drawable surface',()=>{
  const {metadata,decoded}=fixture();metadata.capture.left.cx=1e308;
  const f=new CapturedStereo(metadata,decoded,expected);
  assert.throws(()=>f.surface('left'),/Unrepresentable/);
});
test('measured wrist projection lands on the same captured-image ray at any surface distance',()=>{
  const f=frame();
  for(const side of ['left','right'])for(const wrist of ['left','right'])for(const distance of [.25,1,4]) {
    const ring=f.projectMeasuredWrist(side,wrist,distance),c=f.capture(),g=c[side],p=c.wrists_world.find(r=>r[0]===wrist)[1];
    near(ring.pixel[0],g.fx*(p[0]-c[side+'_world'][3])/p[2]+g.cx);
    near(ring.pixel[1],g.fy*p[1]/p[2]+g.cy);
    near((ring.surface[0]-c[side+'_world'][3])/distance,(p[0]-c[side+'_world'][3])/p[2]);
    assert.equal(ring.reference,f.reference);assert.equal(ring.originalNs,'1000000000');
  }
});
test('missing, behind-camera or off-image measured wrists never synthesize a ring',()=>{
  for(const mode of ['missing','behind','outside']) {
    const {metadata,decoded}=fixture();
    if(mode==='missing')metadata.capture.wrists_world=[];
    else for(const row of metadata.capture.wrists_world)row[1]=mode==='behind'?[0,0,-1]:[10,0,1];
    const f=new CapturedStereo(metadata,decoded,expected);assert.equal(f.projectMeasuredWrist('left','left'),null);
  }
});
test('input mutations and returned geometry cannot move or retimestamp the capture',()=>{
  const {metadata,decoded}=fixture(),f=new CapturedStereo(metadata,decoded,expected),before=f.capture();
  metadata.capture.left_world[3]=99;metadata.capture.source.original_ns='999';decoded.original_ns='999';
  f.capture().left_world[3]=77;f.surface('left').positions[0]=100;
  assert.deepEqual(f.capture(),before);assert.equal(f.originalNs,1000000000n);assert.ok(Object.isFrozen(f));
});
for(const [name,mutate] of Object.entries({
  'wrong epoch':(m,d)=>d.reference.epoch='old',
  'wrong frame':(m,d)=>d.reference.frame_id++,
  'wrong profile':(m,d)=>d.reference.profile_hash='old',
  'wrong time':(m,d)=>d.original_ns='1000000001',
  'wrong clock':(m,d)=>d.clock_epoch='old',
  'decoder resize':(m,d)=>d.width=320,
  'metadata resize':m=>m.raster.width=320,
  'depth payload':m=>m.depth={data:[]},
  'foreign clock bounds':m=>m.capture.source.earliest_ns='1000000000',
  'unsafe numeric time':m=>m.capture.source.original_ns=1000000000,
  'commanded mount':m=>m.capture.mount_hash='commanded-camera',
  'reflected camera':m=>m.capture.left_world[0]=-1,
  'nonparallel stereo':m=>m.capture.right_world=[0,-1,0,.032,1,0,0,0,0,0,1,0,0,0,0,1],
  'eye swap':m=>[m.capture.left_world,m.capture.right_world]=[m.capture.right_world,m.capture.left_world],
  'invalid focal':m=>m.capture.left.fx=0,
  'invalid wrist rotation':m=>m.capture.wrists_world[0][2][0]=-1,
  'duplicate wrist':m=>m.capture.wrists_world[1][0]='left',
})) test(`reject ${name}`,()=>{
  const {metadata,decoded}=fixture();mutate(metadata,decoded);assert.throws(()=>new CapturedStereo(metadata,decoded,expected));
});
test('500ms selected-frame expiry uses worst-case remote capture time including clock uncertainty',()=>{
  const f=frame(),p=proof({offset:5_000_000_000n});
  assert.equal(f.usable('5999999999',p),false);assert.equal(f.usable('6000000000',p),true);
  assert.equal(f.usable('6499999999',p),true);assert.equal(f.usable('6500000000',p),false);assert.equal(f.usable('6500000001',p),false);
  const uncertain=proof({offset:5_000_000_000n,delay:20_000_000n});
  assert.equal(f.usable('6019999999',uncertain),false);
  assert.equal(f.usable('6479999999',uncertain),true);assert.equal(f.usable('6480000000',uncertain),false);assert.equal(f.usable('6480000001',uncertain),false);
});
test('renewing a clock proof never refreshes an old frame; disconnect removes selection',()=>{
  const selection=new FrameSelection(),f=frame();selection.select(f);
  assert.equal(selection.current('1400000000',proof()),f);
  const renewed=new ClockProof({epoch:'robot-clock',localSent:'1600000000',sourceReceived:'1600000000',
    sourceSent:'1600000000',localReceived:'1600000000',lifetime:'1000000000',driftPpm:0});
  assert.equal(selection.current('1600000000',renewed),null);
  selection.disconnect();assert.equal(selection.current('1400000000',proof()),null);
  assert.throws(()=>selection.select(f));
});
test('frame/clock/calibration/epoch replay fences survive disconnect and missing frames',()=>{
  const selection=new FrameSelection();selection.select(frame());
  selection.select(frame({id:9,time:'1200000000',epoch:'capture-2'}));
  for(const options of [{id:10,time:'1300000000',epoch:'capture-1'},{id:8,time:'1400000000'},
      {id:11,time:'1100000000'},{id:12,time:'1400000000',baseline:.070}])assert.throws(()=>selection.select(frame(options)));
  selection.disconnect();assert.throws(()=>selection.select(frame()));
});
test('clock drift covers old events at renewal and invalid proofs fail closed',()=>{
  const p=new ClockProof({epoch:'robot-clock',localSent:'2000000000',sourceReceived:'2000000000',sourceSent:'2000000000',
    localReceived:'2000000000',lifetime:'1000000000',driftPpm:100});
  const [a,b]=p.bounds('1000000000','2000000000');assert.ok(a<1000000000n && b>1000000000n);
  assert.throws(()=>p.bounds('1000000000','3000000001'));
  assert.equal(frame().usable('2000000000',null),false);
  assert.throws(()=>ns('001'));assert.throws(()=>ns('9223372036854775808'));
});
test('display recenter permits either active grab and preserves head direction',()=>{
  const o=new ViewOrigin(),head=[0,0,1,.2,0,1,0,.3,-1,0,0,.4,0,0,0,1];
  for(const [i,grips] of [[false,false],[true,false],[false,true],[true,true]].entries()){
    o.recenter([.2,.3,.4],{leftReleased:!grips[0],rightReleased:!grips[1]});
    const after=o.view(head);assert.equal(after.revision,i+1);
    for(let j=0;j<16;j++)near(after.matrix[j],j%4===3&&j<12?0:head[j]);
  }
  assert.deepEqual(head,[0,0,1,.2,0,1,0,.3,-1,0,0,.4,0,0,0,1]);
});

test('fresh capture epoch can restart its local ID while source time and retired epochs stay fenced',()=>{
 const selection=new FrameSelection();selection.select(frame({id:150,time:'1000000000',epoch:'old'}));selection.disconnect();
 const restarted=frame({id:1,time:'1100000000',epoch:'new'});selection.select(restarted);
 assert.throws(()=>selection.select(frame({id:151,time:'1200000000',epoch:'old'})));
 assert.throws(()=>selection.select(frame({id:1,time:'1200000000',epoch:'new'})));
 assert.throws(()=>selection.select(frame({id:1,time:'1100000000',epoch:'newer'})));
 assert.throws(()=>selection.select(frame({id:1,time:'1099999999',epoch:'newer'})));
 selection.select(frame({id:2,time:'1200000000',epoch:'new'}));
});
test('ID reset cannot disguise a new profile, raster, camera calibration or source clock',()=>{
 for(const change of [m=>m.capture.left.fx++,m=>m.capture.source.clock_epoch='foreign',m=>m.capture.reference.profile_hash='foreign']){
  const selection=new FrameSelection();selection.select(frame({id:150}));const {metadata,decoded}=fixture({id:1,time:'1100000000',epoch:'new'});change(metadata);
  if(metadata.capture.reference.profile_hash==='foreign')assert.throws(()=>new CapturedStereo(metadata,decoded,expected));
  else {if(metadata.capture.source.clock_epoch==='foreign')decoded.clock_epoch='foreign';assert.throws(()=>selection.select(new CapturedStereo(metadata,decoded,expected)));}
 }
});
