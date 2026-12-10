import assert from 'node:assert/strict';
import worker from './index.ts';

const env = { LIVEKIT_URL:'wss://fixture.invalid', LIVEKIT_API_KEY:'fixture',
  LIVEKIT_API_SECRET:'fixture-only-secret', OPERATOR_PASSWORD:'fixture-password',
  ROOM_NAME:'preserved-simulation-room', PHYSICAL_PREVIEW_ROOM:'separate-camera-room',
  PHYSICAL_ROBOT_ROOM:'separate-physical-control-room' };
let requestId=0;
async function request(robot: unknown, password='fixture-password', binding=env) {
  const response=await worker.fetch(new Request('https://fixture.invalid/api/session/token/operator',{
    method:'POST', headers:{'CF-Connecting-IP':'fixture-'+(++requestId)},
    body:JSON.stringify({robot_id:robot,password}) }),binding);
  return { status:response.status, body:await response.json() as Record<string,any> };
}
for (const [robot,room] of [['carm-sim','preserved-simulation-room'],['carm-preview','separate-camera-room'],['carm-robot','separate-physical-control-room']]) {
  const response=await request(robot);
  assert.equal(response.status,200);assert.equal(response.body.room,room);
  const grant=JSON.parse(Buffer.from(response.body.token.split('.')[1],'base64url').toString()).video;
  assert.equal(grant.room,room);assert.equal(grant.canPublish,false);
  assert.equal(grant.canSubscribe,true);assert.equal(grant.canPublishData,true);
}
assert.equal((await request('carm-preview','bad')).status,401);
assert.equal((await request('physical-robot')).status,400);
assert.equal((await request(['carm-preview'])).status,400);
assert.equal((await request('carm-preview','fixture-password',{...env,PHYSICAL_PREVIEW_ROOM:''})).status,503);
assert.equal((await request('carm-sim','fixture-password',{...env,PHYSICAL_PREVIEW_ROOM:''})).status,200);
assert.equal((await request('carm-robot','fixture-password',{...env,PHYSICAL_ROBOT_ROOM:''})).status,503);
assert.equal((await request('carm-preview','fixture-password',{...env,PHYSICAL_ROBOT_ROOM:''})).status,200);
assert.equal((await request('carm-robot','bad')).status,401);
const trial={...env,PREVIEW_LIVEKIT_URL:'wss://preview-fixture.invalid',
  PREVIEW_LIVEKIT_API_KEY:'preview-fixture',PREVIEW_LIVEKIT_API_SECRET:'preview-fixture-secret'};
for (const robot of ['carm-preview','carm-sim','carm-robot']) {
  const response=await request(robot,'fixture-password',trial);
  assert.equal(response.status,200);
  assert.equal(response.body.livekit_url,robot==='carm-preview'?trial.PREVIEW_LIVEKIT_URL:env.LIVEKIT_URL);
  const claims=JSON.parse(Buffer.from(response.body.token.split('.')[1],'base64url').toString());
  assert.equal(claims.iss,robot==='carm-preview'?trial.PREVIEW_LIVEKIT_API_KEY:env.LIVEKIT_API_KEY);
  assert.equal(claims.video.canPublish,false);
}
for (const key of ['PREVIEW_LIVEKIT_URL','PREVIEW_LIVEKIT_API_KEY','PREVIEW_LIVEKIT_API_SECRET']) {
  const incomplete={...trial,[key]:''};
  assert.equal((await request('carm-preview','fixture-password',incomplete)).status,503);
  assert.equal((await request('carm-sim','fixture-password',incomplete)).status,200);
}
console.log('Preview token tests passed: separate rooms, no video publish grant, legacy preserved, invalid credentials/identity rejected.');

const both={...trial,ROBOT_LIVEKIT_URL:'wss://robot-fixture.invalid',
  ROBOT_LIVEKIT_API_KEY:'robot-fixture',ROBOT_LIVEKIT_API_SECRET:'robot-fixture-secret'};
for (const robot of ['carm-preview','carm-sim','carm-robot']) {
  const response=await request(robot,'fixture-password',both);
  assert.equal(response.status,200);
  const claims=JSON.parse(Buffer.from(response.body.token.split('.')[1],'base64url').toString());
  assert.equal(response.body.livekit_url,robot==='carm-robot'?both.ROBOT_LIVEKIT_URL:robot==='carm-preview'?trial.PREVIEW_LIVEKIT_URL:env.LIVEKIT_URL);
  assert.equal(claims.iss,robot==='carm-robot'?both.ROBOT_LIVEKIT_API_KEY:robot==='carm-preview'?trial.PREVIEW_LIVEKIT_API_KEY:env.LIVEKIT_API_KEY);
  assert.equal(claims.video.room,robot==='carm-robot'?env.PHYSICAL_ROBOT_ROOM:robot==='carm-preview'?env.PHYSICAL_PREVIEW_ROOM:env.ROOM_NAME);
  assert.equal(claims.video.canPublish,false);
}
for (const key of ['ROBOT_LIVEKIT_URL','ROBOT_LIVEKIT_API_KEY','ROBOT_LIVEKIT_API_SECRET']) {
  const incomplete={...both,[key]:''};
  assert.equal((await request('carm-robot','fixture-password',incomplete)).status,503);
  assert.equal((await request('carm-preview','fixture-password',incomplete)).status,200);
  assert.equal((await request('carm-sim','fixture-password',incomplete)).status,200);
}
console.log('Physical token tests passed: independent project, exact room/grants, incomplete bindings fail closed, preview/simulation preserved.');
