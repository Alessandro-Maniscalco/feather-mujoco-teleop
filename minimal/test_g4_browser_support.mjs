import test from 'node:test';
import assert from 'node:assert/strict';
import {EventEmitter} from 'node:events';
import vm from 'node:vm';
import * as THREE from '../neck-follow/candidate/operator/preview/node_modules/three/build/three.module.js';
import {bindFreshGrants, controllerPoseAt, writeWithBackpressure, bodyControlsForPhase, ReacquisitionSettling, armMotifPhase} from './g4_browser_support.mjs';
import fs from 'node:fs';

const regrab = JSON.parse(fs.readFileSync(new URL('./g4_reacquisition_fixture.json', import.meta.url)));
test('arm phase freezes only while released/untracked and resumes at physical squeeze before ACK', () => {
  const state = {start: null, grip: true, tracking: true, phase: 'course'};
  assert.equal(armMotifPhase(state, 90n), 0n);
  state.start = 100n;
  assert.equal(armMotifPhase(state, 120n), 20n);
  state.grip = false;
  assert.equal(armMotifPhase(state, 130n), 30n);
  state.phase = 'acquire';
  assert.equal(armMotifPhase(state, 500n), 30n);
  state.grip = true;
  assert.equal(armMotifPhase(state, 550n), 30n);
  assert.equal(armMotifPhase(state, 560n), 40n);
  state.tracking = false;
  assert.equal(armMotifPhase(state, 570n), 50n);
  assert.equal(armMotifPhase(state, 800n), 50n);
  state.tracking = true;
  assert.equal(armMotifPhase(state, 850n), 50n);
  assert.equal(armMotifPhase(state, 860n), 60n);
  assert.equal(state.start, 100n);
  const sandbox = {};
  vm.runInNewContext('globalThis.phase = (' + armMotifPhase.toString() + ')', sandbox);
  assert.equal(sandbox.phase({start: 100n, grip: true, tracking: true}, 150n), 50n);
});

test('100 fresh squeezes preserve original wall time without advancing the released arm motif', () => {
  const state = {start: 0n, grip: true, tracking: true};
  let source = 0n, active = 0n;
  for (let grab = 0; grab < 100; grab++) {
    source += 36000000000n; active += 36000000000n;
    assert.equal(armMotifPhase(state, source), active);
    state.grip = false;
    assert.equal(armMotifPhase(state, source), active);
    source += 982300001n;
    assert.equal(armMotifPhase(state, source), active);
    state.grip = true; state.phase = 'acquire';
    assert.equal(armMotifPhase(state, source), active);
  }
  assert.equal(source - active, 98230000100n);
});
const capture = (frame, ns, x = 0, angle = 0, epoch = 'capture') => ({
  reference: {epoch, frame_id: frame, profile_hash: 'profile'}, model_hash: 'model', mount_hash: 'mount',
  source: {clock_epoch: 'owner', original_ns: String(ns)},
  wrists_world: ['left', 'right'].map(side => [side, [x, side === 'left' ? .2 : -.2, .4],
    new THREE.Matrix3().setFromMatrix4(new THREE.Matrix4().makeRotationZ(angle)).toArray()])
});

test('released reacquisition neutralizes only body sticks and preserves ordinary course/head/X source', () => {
  const controls = {left_stick: [.65, .65], right_stick: [0, .7], x: true};
  for (const phase of ['paired_tracking_loss', 'paired_tracking_restored', 'paired_routine_release', 'acquire']) {
    assert.deepEqual(bodyControlsForPhase(controls, phase), {left_stick: [0, 0], right_stick: [0, 0], x: true});
  }
  assert.equal(bodyControlsForPhase(controls, 'course'), controls);
  assert.deepEqual(controls.left_stick, [.65, .65]);
  const sandbox = {};
  vm.runInNewContext('globalThis.controls = (' + bodyControlsForPhase.toString() + ')', sandbox);
  assert.deepEqual(Array.from(sandbox.controls(controls, 'acquire').right_stick), [0, 0]);
});

test('settling needs advancing original captures spanning100ms; repeated frames never count', () => {
  const settled = new ReacquisitionSettling();
  assert.equal(settled.observe(capture(1, 1000000000)), false);
  assert.equal(settled.observe(capture(2, 1050000000)), false);
  for (let i = 0; i < 20; i++) assert.equal(settled.observe(capture(2, 1050000000)), false);
  assert.equal(settled.observe(capture(3, 1100000000)), true);
});

test('moving, rotating, stale, regressing or new-identity capture restarts settling', () => {
  for (const change of [capture(2, 1050000000, .002), capture(2, 1050000000, 0, .02),
      capture(2, 1300000001), capture(2, 900000000), capture(2, 1050000000, 0, 0, 'new')]) {
    const settled = new ReacquisitionSettling(); settled.observe(capture(1, 1000000000));
    assert.equal(settled.observe(change), false);
  }
  const settled = new ReacquisitionSettling();
  assert.equal(settled.observe(capture(1, 1000000000)), false);
  assert.equal(settled.observe(capture(2, 1050000000, .002)), false);
  assert.equal(settled.observe(capture(3, 1100000000, .002)), false);
  assert.equal(settled.observe(capture(4, 1150000000, .002)), true);
});

test('frozen moving-base routine regrab never satisfies the new capture-settling predicate', () => {
  const settled = new ReacquisitionSettling();
  assert.ok(regrab.moving_captures.length > 20);
  assert.ok(regrab.moving_captures.every(c => settled.observe(c) === false));
});

test('invalid geometry discards prior settling history', () => {
  const settled = new ReacquisitionSettling(); settled.observe(capture(1, 1000000000));
  const malformed = capture(2, 1050000000); malformed.wrists_world[0][1][0] = NaN;
  assert.equal(settled.observe(malformed), false);
  assert.equal(settled.observe(capture(3, 1100000000)), false);
  assert.equal(settled.observe(capture(4, 1200000000)), true);
});

test('settling and squeeze share the original4000ms acquisition budget', async () => {
  const source = fs.readFileSync(new URL('./g4_browser.mjs', import.meta.url), 'utf8');
  const first = source.indexOf('  const acquire = async () => {');
  const end = source.indexOf('  const waitForAcks =', first);
  assert.ok(first >= 0 && end > first);
  for (const setupMs of [25, 4001]) {
    let now = 0; const budgets = [];
    const sandbox = {ReacquisitionSettling, performance: {now: () => now},
      page: {evaluate: async () => {now += setupMs;}},
      pulse: async (ms, predicate) => {
        budgets.push(ms);
        if (budgets.length === 1) {
          assert.equal(predicate({capture: capture(1, 1000000000)}), false);
          now = 200;
          assert.equal(predicate({capture: capture(2, 1100000000)}), true);
        } else assert.equal(predicate({phase: 'course'}), true);
      }};
    vm.runInNewContext(source.slice(first, end) + 'globalThis.acquire = acquire;', sandbox);
    if (setupMs === 25) {
      await sandbox.acquire(); assert.deepEqual(budgets, [4000, 3775]);
    } else {
      await assert.rejects(sandbox.acquire(), /completion_not_observed_within_4000ms/);
      assert.deepEqual(budgets, [4000]);
    }
  }
});

test('visible grant keys cannot bind without current bilateral authority', () => {
  let fresh = false;
  const grant = side => ({anchor: [1, 2, 3], controllerAnchor: [4, 5, 6],
    actionId: side, reference: {sequence: 1}, observationSequence: 7});
  globalThis.teleopCamera = {nsNow: () => '123', control: {
    snapshot: () => ({granted: ['left', 'right']}),
    authority: (side, now) => {assert.equal(now, 123n); return side === 'right' && !fresh ? null : grant(side);}
  }};
  globalThis.qualification = {start: 0n, lastInput: {course_time_s: 36.5},
    grants: {}, currentGrant: {}, controllerBasis: {left: {}, right: {}}, requestBases:Object.fromEntries(['left','right'].map(side=>[side,{action_id:side,source_ns:'100',rotation_bx:[1,0,0,0]}])), rotation: [1, 0, 0, 0], phase: 'acquire', goalAt: t => ({t})};
  try {
    assert.equal(bindFreshGrants(), false);
    assert.deepEqual(qualification.grants, {});
    assert.equal(qualification.bindings, undefined);
    fresh = true;
    assert.equal(bindFreshGrants(), true);
    assert.deepEqual(qualification.bindings.map(x => [x.side, x.observed_ns]), [['left', '123'], ['right', '123']]);
    assert.equal(qualification.phase, 'course');
    assert.equal(qualification.currentGrant.left.action_id, 'left');
    assert.equal(qualification.currentGrant.right.action_id, 'right');
  } finally {delete globalThis.teleopCamera; delete globalThis.qualification;}
});

test('repeated drain waits remove their paired error listeners', async () => {
  const stream = new EventEmitter();
  stream.write = () => {queueMicrotask(() => stream.emit('drain')); return false;};
  for (let i = 0; i < 100; i++) {
    await writeWithBackpressure(stream, Buffer.from('original'));
    assert.equal(stream.listenerCount('error'), 0);
    assert.equal(stream.listenerCount('drain'), 0);
  }
});

test('backpressure errors reject and remove drain listeners', async () => {
  const stream = new EventEmitter();
  stream.write = () => {queueMicrotask(() => stream.emit('error', Error('writer_failed'))); return false;};
  await assert.rejects(writeWithBackpressure(stream, Buffer.alloc(0)), /writer_failed/);
  assert.equal(stream.listenerCount('error'), 0);
  assert.equal(stream.listenerCount('drain'), 0);
});

test('physical reacquisition continues before bilateral ACK without changing grant evidence', () => {
  const basis = {controller_anchor: {position: [1, 2, 3], orientation: [0, 0, 0, 1]},
    rotation_bx: [[0, 0, -1], [-1, 0, 0], [0, 1, 0]],
    source_goal: {position: [0, 0, 0], orientation: [0, 0, 0, 1]}};
  const before = structuredClone(basis);
  const goal = t => ({position: [.2 * t, .1 * t, 0],
    orientation: new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), .3 * t).toArray()});
  const pose = t => controllerPoseAt(THREE, basis, goal(t), 2, [.03, -.01, .02]);
  let fresh = false;
  const receiptPose = pose(.1);
  globalThis.teleopCamera = {nsNow: () => '123', control: {
    authority: side => fresh ? {anchor: goal(.1), controllerAnchor: receiptPose,
      actionId: side, reference: {sequence: 7}, observationSequence: 8} : null
  }};
  globalThis.qualification = {start: 0n, lastInput: {course_time_s: .1}, grants: {},
    currentGrant: {}, controllerBasis: {left: {}, right: {}}, requestBases:Object.fromEntries(['left','right'].map(side=>[side,{action_id:side,source_ns:'100',rotation_bx:basis.rotation_bx}])), rotation: basis.rotation_bx, phase: 'acquire', goalAt: goal};
  try {
    assert.equal(bindFreshGrants(), false);
    assert.deepEqual(qualification.currentGrant, {});
    assert.deepEqual(pose(0), basis.controller_anchor);
    for (const t of [.0167, .0333, .05, .0667, .0833, .1]) {
      assert.ok(Math.hypot(...pose(t).position.map((x, i) => x - basis.controller_anchor.position[i])) > 0);
    }
    const immediatelyBefore = pose(.1);
    fresh = true;
    assert.equal(bindFreshGrants(), true);
    assert.deepEqual(pose(.1), immediatelyBefore);
    assert.deepEqual(qualification.currentGrant.left.controller_anchor, receiptPose);
    assert.deepEqual(qualification.currentGrant.left.anchor, goal(.1));
    assert.deepEqual(basis, before);
    assert.notDeepEqual(pose(.1167), immediatelyBefore);
  } finally {delete globalThis.teleopCamera; delete globalThis.qualification;}
});

test('physical stimulus matches course translation and orientation through calibrated basis and attachment', () => {
  const B = new THREE.Matrix3().set(0, 0, -1, -1, 0, 0, 0, 1, 0);
  const attachment = new THREE.Vector3(.03, -.01, .02), gain = 2;
  const basis = {controller_anchor: {position: [1, 2, 3],
      orientation: new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), .2).toArray()},
    rotation_bx: [[0, 0, -1], [-1, 0, 0], [0, 1, 0]],
    source_goal: {position: [.5, -.2, .3],
      orientation: new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), -.1).toArray()}};
  const target = {position: [.6, -.15, .27],
    orientation: new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), .25).toArray()};
  const p = controllerPoseAt(THREE, basis, target, gain, attachment.toArray());
  const controlPoint = pose => new THREE.Vector3(...pose.position).add(
    attachment.clone().applyQuaternion(new THREE.Quaternion(...pose.orientation)));
  const mapped = controlPoint(p).sub(controlPoint(basis.controller_anchor)).applyMatrix3(B)
    .multiplyScalar(gain).add(new THREE.Vector3(...basis.source_goal.position));
  assert.ok(mapped.distanceTo(new THREE.Vector3(...target.position)) < 1e-12);
  const qB = new THREE.Quaternion().setFromRotationMatrix(new THREE.Matrix4().setFromMatrix3(B));
  const q = qB.clone().multiply(new THREE.Quaternion(...p.orientation))
    .multiply(new THREE.Quaternion(...basis.controller_anchor.orientation).invert())
    .multiply(qB.clone().invert()).multiply(new THREE.Quaternion(...basis.source_goal.orientation));
  assert.ok(q.angleTo(new THREE.Quaternion(...target.orientation)) < 1e-7);
});

test('physical stimulus serializes without a module closure for browser execution', () => {
  const sandbox = {THREE};
  vm.runInNewContext('globalThis.controllerPoseAt = (' + controllerPoseAt.toString() + ')', sandbox);
  const pose = sandbox.controllerPoseAt(THREE, {
    controller_anchor: {position: [0, 0, 0], orientation: [0, 0, 0, 1]},
    rotation_bx: [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
    source_goal: {position: [0, 0, 0], orientation: [0, 0, 0, 1]}
  }, {position: [.2, 0, 0], orientation: [0, 0, 0, 1]}, 2, [0, 0, 0]);
  assert.deepEqual(Array.from(pose.position), [.1, 0, 0]);
  assert.deepEqual(Array.from(pose.orientation), [0, 0, 0, 1]);
});
