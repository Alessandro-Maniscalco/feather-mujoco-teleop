// Continuous G4 browser stimulus over the existing source family. No robot model here.
import fs from 'node:fs';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {once} from 'node:events';
import {Transform} from 'node:stream';
import {finished} from 'node:stream/promises';
import zlib from 'node:zlib';
import crypto from 'node:crypto';
import {installRenderStages} from './g4_render_stages.mjs';
import {loadG4Playwright} from './g4_network_observer.mjs';
import {RollingBrowserOriginals} from './rolling_browser.mjs';
import {G4ActionEvidence, retainMotionMarkers, grabGenerationOrder, terminalEvidenceDrained} from './g4_ack_evidence.mjs';
import {observeGrabRequestBases, bindFreshGrants, controllerPoseAt, writeWithBackpressure, bodyControlsForPhase, ReacquisitionSettling, armMotifPhase, projectPageCourse, captureTorso, frameReferenceKey, observeTorsoCapture, recordOriginalCapture, browserMemoryScalars, BrowserMemoryJournal, BrowserMemoryObserver, browserProcessIdentity} from './g4_browser_support.mjs';

const [out, coursePath, retentionPath, retentionSha, wirePath,
  url='http://127.0.0.1:17890/', diagnosticArg='0'] = process.argv.slice(2);
if (!out || !coursePath || !retentionPath || !retentionSha || !wirePath)
  throw Error('usage: g4_browser.mjs OUT COURSE RETENTION RETENTION_SHA256 CONTROL_WIRE [URL]');
const course = JSON.parse(fs.readFileSync(coursePath, 'utf8'));
if(course.periodic_source?.arm_frame_policy !== 'original_capture_torso_coherent_v1') throw Error('torso_coherent_course_required');
const retentionRaw = fs.readFileSync(retentionPath);
const retention = JSON.parse(retentionRaw);
const rolling=retention.retention_mode==='rolling60';
const diagnostic=diagnosticArg==='90';
if(!['0','90'].includes(diagnosticArg))throw Error('exact_90s_diagnostic_or_formal_required');
const sourceTarget=diagnostic?90:7210;
if (crypto.createHash('sha256').update(retentionRaw).digest('hex') !== retentionSha ||
    retention.schema !== (rolling?'minimal-g4-rolling-retention-v1':diagnostic?'minimal-g4-diagnostic-retention-v1':'minimal-g4-retention-v2') || retention.motion_seconds !== 7200 ||
    retention.session_seconds !== 7350 || retention.browser_uncompressed_limit_bytes !== 12 * 1024 ** 3 ||
    retention.browser_retained_allowance_bytes !== ((rolling||diagnostic)?64*1024**2:5 * 1024 ** 3 / 4) || retention.browser_gzip_level !== 6 || retention.complete_originals_required !== !rolling)
  throw Error('exact-pinned-full-original-G4-retention-required');
if (course.schema !== 'minimal-g4-endurance-course-v1' || course.duration_s !== 7200 ||
    course.owner_session_seconds !== 7350 || course.driver_motion_seconds !== 7210 || course.source_hz !== 60 ||
    course.motif_duration_s !== 180 || course.motif_sample_count !== 10801 ||
    course.motif?.samples?.length !== 10801 || course.event_schedule?.length !== 99 ||
    course.windows_s?.length !== 240 || course.retention_source?.sha256 !== retentionSha ||
    path.resolve(course.retention_source?.path ?? '') !== path.resolve(retentionPath))
  throw Error('exact-bounded-G4-source-required');
if (!/^http:\/\/(127\.0\.0\.1|localhost):17890\/?$/.test(url)) throw Error('declared-local-route-required');

const {chromium,observer:networkObserver} = await loadG4Playwright(process.env.TELEOP_PLAYWRIGHT_MODULE ||
  '/home/alessandro/teleop-rebuild-2026-10-16/teleop-v2/operator/preview/node_modules/playwright/index.mjs');
const {decodeAction, decodeAck} = await import(pathToFileURL(path.resolve(wirePath)).href);
fs.mkdirSync(out, {recursive: true});
const archive=rolling?new RollingBrowserOriginals(out,path.join(path.dirname(out),'rolling-evidence')):null;
const file = rolling?null:fs.createWriteStream(path.join(out, 'browser-originals.jsonl.gz'), {flags: 'wx'});
const gzip = rolling?null:zlib.createGzip({level: retention.browser_gzip_level});
let compressedBytes = 0;
const compressedLimit = retention.browser_retained_allowance_bytes;
const compressedLimiter = new Transform({transform(chunk, _encoding, callback) {
  compressedBytes += chunk.length;
  if (compressedBytes > compressedLimit) callback(Error('g4_compressed_browser_originals_quota_exceeded'));
  else callback(null, chunk);
}});
if(!rolling)gzip.pipe(compressedLimiter).pipe(file);
let rawBytes = 0;
const rawLimit = retention.browser_uncompressed_limit_bytes;
async function writeOriginal(row) {
  const raw = Buffer.from(JSON.stringify(row, (_key, value) =>
    typeof value === 'bigint' ? String(value) : value) + '\n');
  rawBytes += raw.length;
  if (rawBytes > rawLimit) throw Error('g4_raw_browser_originals_quota_exceeded');
  if(rolling){await archive.write(raw);compressedBytes=archive.total;return;}
  await writeWithBackpressure(gzip, raw);
  if (compressedBytes > compressedLimit) throw Error('g4_compressed_browser_originals_quota_exceeded');
}

const browser = await chromium.launch({headless: true,
  executablePath: process.env.TELEOP_CHROMIUM ||
    '/home/alessandro/.cache/ms-playwright/chromium-1243/chrome-linux64/chrome',
  args: ['--use-gl=angle', '--use-angle=vulkan', '--enable-features=Vulkan',
    '--disable-vulkan-surface', '--disable-gpu-compositing']});
let page;
let memoryJournal=null,memoryObserver=null,memorySetupError=null;
try {
  memoryJournal=new BrowserMemoryJournal(fs.createWriteStream(path.join(out,'browser-memory-scalars.jsonl'),{flags:'wx'}));
  memoryObserver=new BrowserMemoryObserver({
    browserSession:()=>browser.newBrowserCDPSession(),
    pageSession:()=>page.context().newCDPSession(page),journal:memoryJournal,
    processIdentity:pid=>browserProcessIdentity(pid,id=>fs.readFileSync('/proc/'+id+'/stat','utf8')),
    bindings:{playwright_module:process.env.TELEOP_PLAYWRIGHT_MODULE ||
      '/home/alessandro/teleop-rebuild-2026-10-16/teleop-v2/operator/preview/node_modules/playwright/index.mjs',
      browser_executable:process.env.TELEOP_CHROMIUM ||
      '/home/alessandro/.cache/ms-playwright/chromium-1243/chrome-linux64/chrome',
      harness_sha256:crypto.createHash('sha256').update(fs.readFileSync(new URL('./g4_browser.mjs',import.meta.url))).digest('hex'),
      support_sha256:crypto.createHash('sha256').update(fs.readFileSync(new URL('./g4_browser_support.mjs',import.meta.url))).digest('hex')}});
} catch(error){memorySetupError=String(error).slice(0,256);}
let observedClientBundle=null;
const errors = [];
// Keep all200 accepted grab ACKs and only the latest state witness per
// (type, arm, pressed) tuple. Every raw offer/ACK remains in the gzip stream.
const actionEvidence = new G4ActionEvidence();
const events = [];
const selectedEventIds=new Set(),pendingEventIds=[];
function selectEventActions(rows){if(!rolling)return;for(const row of rows){const id=row.ack.action_id;if(!selectedEventIds.has(id)){selectedEventIds.add(id);pendingEventIds.push(id);}}}
const originalMotionMarkers = new Map();
let expectedClockStart = 0, expectedSessionStart = 0, expectedHttpStart = 0;
let browserTimerStart = 0;
let result = {schema: 'minimal-g4-browser-execution-v1', verdict: 'Incomplete',
  g4_admission: false, motion_seconds_required: 7200, browser_source_target_seconds: 7210,
  owner_session_seconds_required: 7350};

function decodeBase64(value) { return new Uint8Array(Buffer.from(value, 'base64')); }
function absorbHttp(receipt) {
  for (const row of receipt?.rows ?? []) {
    if (row.kind === 'offer-receipt' && row.packet?.kind === 'action') {
      const action = decodeAction(decodeBase64(row.packet.bytes));
      actionEvidence.offer(action);
    } else if (row.kind === 'ack-receipt') {
      const ack = decodeAck(decodeBase64(row.bytes));
      actionEvidence.acknowledge(ack,{received_ns:row.received_ns,
        client_admitted:row.clientAdmitted===true});
    }
  }
}
function ackRows(predicate) {
  return actionEvidence.rows().filter(predicate);
}
function stateAck(type, side, pressed, afterSource = 0n) {
  return actionEvidence.stateAck(type,side,pressed,afterSource);
}
function grabAck(side, afterSource = 0n) {
  return ackRows(row => row.action.action_type === 'begin_grab' && row.action.channel === side &&
    row.action.source_time_ns >= afterSource && row.action.payload?.selection?.mode === 'direct_proximity_v1');
}

try {
  page = await browser.newPage({viewport: {width: 640, height: 480}});
  page.on('pageerror', error => errors.push(String(error)));
  // Transfer/parse the complete fixture before the document starts ordinary control.
  await page.addInitScript({content: `Object.defineProperty(globalThis,'qualificationCourse',{value:${JSON.stringify({...projectPageCourse(course), periodic_source: course.periodic_source})}});globalThis.qualificationObserveGrabRequestBases=(${observeGrabRequestBases.toString()});globalThis.qualificationBindFreshGrants=(${bindFreshGrants.toString()});globalThis.qualificationControllerPoseAt=(${controllerPoseAt.toString()});globalThis.qualificationBodyControlsForPhase=(${bodyControlsForPhase.toString()});globalThis.qualificationArmMotifPhase=(${armMotifPhase.toString()});globalThis.qualificationCaptureTorso=(${captureTorso.toString()});globalThis.qualificationFrameReferenceKey=(${frameReferenceKey.toString()});globalThis.qualificationObserveTorsoCapture=(${observeTorsoCapture.toString()});globalThis.qualificationRecordOriginalCapture=(${recordOriginalCapture.toString()});globalThis.qualificationMemoryScalars=(${browserMemoryScalars.toString()});globalThis.qualificationInstallRenderStages=(${installRenderStages.toString()});`});
  await page.goto(url);
  await page.waitForFunction(() => globalThis.teleopCamera?.frames >= 4 && teleopCamera.view.proof,
    null, {timeout: 20000});
  await networkObserver.disableAfterReady(page);
  observedClientBundle=await page.evaluate(async()=> (await import('/client-build.mjs')).CLIENT_BUNDLE);
  await page.evaluate(async () => {
    const course = globalThis.qualificationCourse;
    const THREE = await import('three');
    const app = teleopCamera, motif = course.motif.samples;
    const p = globalThis.qualification = {phase: 'disabled', y: false, b: false, grip: false,
      tracking: true, anchors: {}, grants: {}, currentGrant: {}, controllerBasis: {}, rotation: null, start: null,
      stopped: false, errors: [], samples: [], markers: [], draws: [], captures: [],
      lastCapture: null, bindings: [], activeEvent: null};
    globalThis.qualificationObserveGrabRequestBases();
    const ns = () => BigInt(app.nsNow()), period = 16666667n;
    let next = ns();
    const sourcePair = t => {
      const familyTime = t <= 2 ? t : 2 + ((t - 2) % 10);
      const sampleTime = Math.max(0, familyTime * 60);
      const index = Math.min(10799, Math.floor(sampleTime));
      const a = motif[index], b = motif[index + 1];
      const u = Math.min(1, Math.max(0, (familyTime - a.time_s) / (b.time_s - a.time_s)));
      return {a, b, u};
    };
    p.nominalGoalAt = t => {
      const {a, b, u} = sourcePair(t), result = {};
      for (const side of ['left', 'right']) result[side] = {
        position: a.goals[side].position.map((x, i) => x + u * (b.goals[side].position[i] - x)),
        orientation: new THREE.Quaternion(...a.goals[side].orientation)
          .slerp(new THREE.Quaternion(...b.goals[side].orientation), u).toArray()};
      return result;
    };
    p.goalAt = t => {const goals=p.nominalGoalAt(t); for(const side of ['left','right']) goals[side].position[2] += (p.torsoHeight ?? 0)-(p.torsoOrigin ?? 0); return goals;};
    p.mark = (name, details = {}, original = ns()) => {
      const proof = app.view.proof, at = BigInt(original);
      if(name==='motion_end')p.motionEnd=at;
      p.markers.push({name, original_ns: at, course_time_s: p.start === null ? null :
        Math.max(0, Number(at - p.start) / 1e9), session_epoch: app.session.bootstrap.stamp.session_epoch,
        clock_proof: proof ? {epoch: proof.epoch, lower: proof.lower, upper: proof.upper,
          established: proof.established, expires: proof.expires, drift: proof.drift} : null, ...details});
    };
    const stages=globalThis.qualificationInstallRenderStages(app.view,ns);
    p.closeRenderStages=()=>stages.close();
    for (const method of ['renderDesktop', 'renderXR']) {
      const original = app.view[method].bind(app.view);
      app.view[method] = (...args) => {
        const began = ns();stages.begin();
        let draw;try {draw = original(...args);} catch(error) {stages.cancel();throw error;}
        const finished = ns(), render_stages=stages.finish(began,finished);
        p.draws.push({began_ns: began, finished_ns: finished, phase: p.phase, ...draw,
          ...(render_stages ? {render_stages} : {})});
        if (draw.displayed) {
          const capture=app.view.frame.capture(),key=globalThis.qualificationFrameReferenceKey(draw.reference);
          if(key!==globalThis.qualificationFrameReferenceKey(capture.reference))throw Error('draw_capture_reference_mismatch');
          globalThis.qualificationRecordOriginalCapture(p,capture,finished,key);
        }
        if (p.draws.length > 512 || p.captures.length > 512) throw Error('display_recorder_not_drained');
        return draw;
      };
    }
    p.mark('ready');
  p.maybeEnable=source=>{if(p.enableRequested&&app.control.enableReady(source,app.view.proof)){p.enableRequested=false;p.y=true;p.phase='enable';}};
    function currentTime(source) {
      return p.start === null ? 0 : Math.min(7210, Math.max(0, Number(source - p.start) / 1e9));
    }
    function controlsAt(t) {
      const phase = t % 20;
      return {left_stick: [phase >= 11 && phase < 13 ? .65 : phase >= 15 && phase < 17 ? -.65 : 0,
          phase >= .5 && phase < 4 ? -.65 : phase >= 6 && phase < 9.5 ? .65 : 0],
        right_stick: [0, phase >= 1 && phase < 5 ? -.7 : phase >= 8 && phase < 12 ? .7 : 0],
        x: t < 20 ? (t >= 6 && t < 6.1 || t >= 13 && t < 13.1) :
          ([1, 6, 13].some(at => phase >= at && phase < at + .1))};
    }
    const tick = () => {
      try {
        const source = ns(), t = currentTime(source), armPhase = globalThis.qualificationArmMotifPhase(p, source);
        const capture=app.view.frame?.capture(), proof=app.view.proof;
        const captureNs=BigInt(capture.source.original_ns),key=globalThis.qualificationFrameReferenceKey(capture.reference);
        const beforeMotion=p.start===null && !p.grip && ['disabled','enable_released','enable_wait_ready','enable','calibrating'].includes(p.phase);
        const afterMotion=p.motionEnd!==undefined && source>=p.motionEnd && ['end_stop','stopped'].includes(p.phase) && (p.b || app.control.snapshot().stopped);
        globalThis.qualificationObserveTorsoCapture(p,capture,source,proof,beforeMotion||afterMotion,key);
        p.torsoHeight=globalThis.qualificationCaptureTorso(THREE,capture,course.periodic_source.torso_geometry);p.torsoOrigin ??= p.torsoHeight;
        globalThis.qualificationRecordOriginalCapture(p,capture,source,key);
        const torso={reference:structuredClone(capture.reference),source_ns:captureNs,height_m:p.torsoHeight,baseline_m:p.torsoOrigin};
        const goals = p.goalAt(Number(armPhase) / 1e9), controllers = {};
        p.maybeEnable(source);
        // Bind at input cadence; file-drain/bookkeeping latency must not hold the controllers still.
        if (p.phase === 'acquire') globalThis.qualificationBindFreshGrants();
        const controls = globalThis.qualificationBodyControlsForPhase(controlsAt(t), p.phase);
        for (const side of ['left', 'right']) {
          let position = p.anchors[side], orientation = [0, 0, 0, 1];
          if (!position) {
            const wrist = app.view.frame?.capture().wrists_world.find(x => x[0] === side);
            if (!wrist) throw Error('missing_current_measured_wrist');
            app.view.scene.updateMatrixWorld(true);
            position = new THREE.Vector3(...wrist[1]).applyMatrix4(app.view.images.matrixWorld)
              .applyMatrix4(app.view.rig.matrixWorld.clone().invert()).toArray();
            position = position.map((x, k) => x - (app.session.bootstrap.attachment ?? [0, 0, 0])[k]);
          }
          const basis = p.controllerBasis[side];
          if (p.tracking && p.grip && basis) {
            ({position, orientation} = globalThis.qualificationControllerPoseAt(THREE, basis,
              goals[side], app.session.bootstrap.translation_gain ?? 2,
              app.session.bootstrap.attachment ?? [0, 0, 0]));
          }
          const stick = p.tracking ? (side === 'left' ? controls.left_stick : controls.right_stick) : [0, 0];
          controllers[side] = {tracked: p.tracking, grip: p.grip,
            pose: {position, orientation}, aim: {position: [99, 99, 99], orientation: [0, 0, 0, 1]},
            stick, stick_pressed: false};
        }
        const yaw = .24 * Math.sin(t), pitch = .15 * Math.sin(.7 * t), ya = yaw / 2, pi = pitch / 2;
        const input = {source_ns: source, focus: true,
          neutral: controllers.left.stick.every(x => x === 0) && controllers.right.stick.every(x => x === 0),
          y: p.y, b: p.b, x: controls.x, controllers,
          head: {position: [0, 0, 0], orientation: [Math.cos(ya) * Math.sin(pi),
            Math.sin(ya) * Math.cos(pi), -Math.sin(ya) * Math.sin(pi), Math.cos(ya) * Math.cos(pi)]}};
        const acquiredState = app.acceptSample(input);
        p.lastInput = {...structuredClone(input), arm_phase_ns: armPhase, torso, arm_goals: structuredClone(goals), course_time_s: p.start === null ? null : t};
        p.samples.push({...structuredClone(input), state: acquiredState, presented_frame: app.shown,
          phase: p.phase, arm_phase_ns: armPhase, torso, arm_goals: structuredClone(goals), course_time_s: p.start === null ? null : t});
        if (p.samples.length > 512) throw Error('input_recorder_not_drained');
      } catch (error) { if (p.errors.length < 32) p.errors.push(String(error)); }
      if (!p.stopped) {
        next += period;
        const now = ns(); while (next < now) next += period;
        p.timer = setTimeout(tick, Math.max(1, Math.ceil(Number(next - now) / 1e6)));
      }
    };
    tick();
  });

  const observe = async (terminal=false) => {
    networkObserver.assertActive();
    const memoryDue=memoryObserver?.due() ?? false;
    const memoryRequestNs=memoryDue?String(process.hrtime.bigint()):null;
    const row = JSON.parse(await page.evaluate(collectMemory => {
      const app = teleopCamera, p = qualification, proof = app.view.proof;
      let memory=null;
      if(collectMemory)try{memory=globalThis.qualificationMemoryScalars();}
      catch(error){memory={error:String(error).slice(0,256)};}
      return JSON.stringify({memory_observation:memory,kind: 'browser_snapshot', original_ns: app.nsNow(), phase: p.phase,
        course_time_s: p.start === null ? null : Math.max(0, Number(BigInt(app.nsNow()) - p.start) / 1e9),
        state: app.control.snapshot(), frames: app.frames, shown: app.shown,
        capture: app.view.frame?.capture(), interaction: app.view.interactionReceipt,
        samples: p.samples.splice(0, 512), markers: p.markers.splice(0, 32),
        grant_bindings: p.bindings.splice(0, p.bindings.length), attachment: app.session.bootstrap.attachment ?? [0, 0, 0],
        translation_gain: app.session.bootstrap.translation_gain ?? 2,
        draws: p.draws.splice(0, 512), captures: p.captures.splice(0, 512),
        frameHistory: app.drainFrameHistory(512), frameRequests: app.drainFrameRequestHistory(512),
        http: app.http.drainHistory(2048), http_transport: app.http.snapshot(),
        clocks: app.drainClockHistory(256), sessions: app.sessions,
        session_events: app.drainSessionEvents(64), errors: app.errors, probe_errors: p.errors,
        clock_proof: proof ? {epoch: proof.epoch, lower: proof.lower, upper: proof.upper,
          established: proof.established, expires: proof.expires, drift: proof.drift} : null},
        (_key, value) => typeof value === 'bigint' ? String(value) : value);
    },memoryDue));
    const memoryResponseNs=memoryDue?String(process.hrtime.bigint()):null;
    const memory=row.memory_observation;delete row.memory_observation;
    if(memory){
      Object.assign(memory,{frame_drain_end:row.frameHistory.end,frame_request_drain_end:row.frameRequests.end,
        clock_drain_end:row.clocks.end,session_drain_end:row.session_events.end,
        frame_dropped:row.frameHistory.dropped,frame_request_dropped:row.frameRequests.dropped,
        clock_dropped:row.clocks.dropped,session_dropped:row.session_events.dropped});
    }
    if (row.clocks.start !== expectedClockStart || row.clocks.end !== row.clocks.start + row.clocks.rows.length ||
        row.clocks.dropped !== 0) throw Error('clock_original_drain_sequence_or_loss');
    if (row.session_events.start !== expectedSessionStart ||
        row.session_events.end !== row.session_events.start + row.session_events.rows.length ||
        row.session_events.dropped !== 0) throw Error('session_event_original_drain_sequence_or_loss');
    if (row.http.start !== expectedHttpStart || row.http.end !== row.http.start + row.http.rows.length ||
        row.http.remaining !== 0 || row.http.counts.historyDropped !== 0) throw Error('http_original_drain_sequence_or_loss');
    expectedClockStart = row.clocks.end;
    expectedSessionStart = row.session_events.end;
    expectedHttpStart = row.http.end;
    if(rolling)row.selected_event_action_ids=pendingEventIds.splice(0);
    await writeOriginal(row);
    retainMotionMarkers(originalMotionMarkers, row.markers);
    absorbHttp(row.http);
    if(memory)memoryObserver?.offer(memory,{terminal,request_ns:memoryRequestNs,response_ns:memoryResponseNs,original_snapshot_ns:row.original_ns,phase:row.phase});
    if (row.errors.length || row.probe_errors.length) throw Error('browser errors: ' + JSON.stringify([row.errors, row.probe_errors]));
    return row;
  };

  const sleep = ms => new Promise(resolve => setTimeout(resolve, ms));
  const pulse = async (ms, predicate = null) => {
    const end = performance.now() + ms;
    do {
      await sleep(Math.min(100, Math.max(1, end - performance.now())));
      const row = await observe();
      if (predicate && predicate(row)) return row;
    } while (performance.now() < end);
    if (predicate) throw Error('completion_not_observed_within_' + ms + 'ms');
  };
  const set = async fields => page.evaluate(fields => Object.assign(qualification, fields), fields);
  const mark = async (name, details = {}) => page.evaluate(({name, details}) => qualification.mark(name, details), {name, details});
  const beginGrabCount = side => grabAck(side).length;
  const enable = async () => {
    await set({y: false, enableRequested: false, grip: false, tracking: true, start: null, anchors: {}, grants: {},
      currentGrant: {}, phase: 'enable_released'});
    await pulse(300);
    await set({enableRequested: true, phase: 'enable_wait_ready'});
    await pulse(3000, row => row.state.enabled);
    await set({y: false, phase: 'calibrating'});
    await pulse(4000, row => row.state.calibrated && row.state.enabled);
    await pulse(300);
  };
  const acquire = async () => {
    const deadline = performance.now() + 4000, settled = new ReacquisitionSettling();
    await pulse(4000, row => settled.observe(row.capture));
    await page.evaluate(() => {
      const app = teleopCamera, p = qualification, t = p.start === null ? 0 : Number(p.lastInput.arm_phase_ns) / 1e9;
      p.rotation = app.view.controlRotation(); p.grants = {}; p.currentGrant = {};
      p.anchors = {left: structuredClone(p.lastInput.controllers.left.pose.position),
        right: structuredClone(p.lastInput.controllers.right.pose.position)};
      // Physical controller motion follows the source from squeeze onward,
      // independently of when the owner's original grab ACK becomes visible.
      p.controllerBasis = Object.fromEntries(['left', 'right'].map(side => [side, {
        source_ns: p.lastInput.source_ns, controller_anchor: structuredClone(p.lastInput.controllers[side].pose),
        rotation_bx: structuredClone(p.rotation), source_goal: structuredClone(p.goalAt(t)[side])
      }]));
      p.grip = true; p.phase = 'acquire';
    });
    const remaining = Math.floor(deadline - performance.now());
    if (remaining <= 0) throw Error('completion_not_observed_within_4000ms');
    await pulse(remaining, row => row.phase === 'course');
  };
  const waitForAcks = async (deadlineMs, predicate, label) => {
    const end = performance.now() + deadlineMs;
    while (performance.now() < end) {
      if (predicate()) return;
      await sleep(100);
      await observe();
    }
    if (!predicate()) throw Error('original_owner_ack_deadline:' + label);
  };

  await pulse(350, row => !row.state.enabled && !row.state.stopped);
  await mark('disabled_observed');
  await enable();
  await acquire();
  await waitForAcks(2500, () => ['left', 'right'].every(side => grabAck(side).length === 1),
    'accepted_original_initial_grab_pair');
  await page.evaluate(() => {
    const p = qualification;
    p.phase = 'course'; p.start = BigInt(teleopCamera.nsNow()); p.mark('motion_start', {}, p.start);
  });
  browserTimerStart = performance.now();

  for (const event of course.event_schedule) {
    if(diagnostic && event.at_s>=sourceTarget)break;
    let triggerRow;
    while (true) {
      const row = await observe();
      if (row.course_time_s >= event.at_s) { triggerRow = row; break; }
      if (row.course_time_s >= sourceTarget) throw Error('event_schedule_after_motion_end');
      await sleep(100);
    }
    const eventFloor = BigInt(triggerRow.original_ns);
    actionEvidence.beginEvent(eventFloor);
    const eventStartCount = {left: beginGrabCount('left'), right: beginGrabCount('right')};
    await mark('event_' + event.event_id + '_requested', {event_id: event.event_id,
      event_kind: event.kind, scheduled_at_s: event.at_s});
    let lossRows, trackingRestoreRows = [];
    if (event.counts_as_recovery) {
      await set({tracking: false, grip: false, anchors: {}, grants: {}, currentGrant: {},
        phase: 'paired_tracking_loss'});
      await waitForAcks(2500, () => ['left', 'right'].every(side =>
        stateAck('tracking', side, false, eventFloor).length > 0 && stateAck('release', side, false, eventFloor).length > 0),
        'paired_tracking_loss_' + event.event_id);
      lossRows = ['left', 'right'].flatMap(side => [
        ...stateAck('tracking', side, false, eventFloor).slice(0, 1), ...stateAck('release', side, false, eventFloor).slice(0, 1)]);
      selectEventActions(lossRows);
      await mark('event_' + event.event_id + '_loss_acked', {event_id: event.event_id,
        source_ns: String(lossRows.reduce((a, b) => a.action.source_time_ns < b.action.source_time_ns ? a : b).action.source_time_ns),
        action_ids: lossRows.map(x => x.ack.action_id)});
      await set({tracking: true, grip: false, anchors: {}, grants: {}, currentGrant: {},
        phase: 'paired_tracking_restored'});
      await waitForAcks(2500, () => ['left', 'right'].every(side =>
        actionEvidence.freshRestore(side, lossRows) !== null),
        'paired_tracking_restore_' + event.event_id);
      trackingRestoreRows = ['left', 'right'].map(side => actionEvidence.freshRestore(side, lossRows));
      selectEventActions(trackingRestoreRows);
      await pulse(80);
    } else {
      await set({grip: false, anchors: {}, grants: {}, currentGrant: {}, phase: 'paired_routine_release'});
      await waitForAcks(2500, () => ['left', 'right'].every(side => stateAck('release', side, false, eventFloor).length > 0),
        'paired_routine_release_' + event.event_id);
      lossRows = ['left', 'right'].map(side => stateAck('release', side, false, eventFloor)[0]);
      selectEventActions(lossRows);
      await pulse(80);
    }
    await acquire();
    await waitForAcks(2500, () => ['left', 'right'].every(side =>
      grabAck(side).length >= eventStartCount[side] + 1), 'paired_direct_grab_' + event.event_id);
    const pair = ['left', 'right'].map(side => grabAck(side).at(-1));
    selectEventActions(pair);
    if (pair.some(row => row.action.payload.selection.mode !== 'direct_proximity_v1'))
      throw Error('direct_proximity_grab_ack_required');
    const completionSource = pair.reduce((a, b) => a.action.source_time_ns > b.action.source_time_ns ? a : b)
      .action.source_time_ns;
    if (event.counts_as_recovery && (trackingRestoreRows.some((row, index) => !row ||
          row.action.source_time_ns >= pair[index].action.source_time_ns) ||
        new Set(trackingRestoreRows.map(row => row.ack.action_id)).size !== 2))
      throw Error('accepted_fresh_tracking_restore_must_precede_each_new_grab');
    for (let i = 0; i < pair.length; i++)
      if (lossRows.filter(row => row.action.channel === pair[i].action.channel)
          .some(row => row.action.source_time_ns >= pair[i].action.source_time_ns))
        throw Error('accepted_release_must_precede_fresh_grab');
    const beginSource = lossRows.reduce((a, b) => a.action.source_time_ns < b.action.source_time_ns ? a : b)
      .action.source_time_ns;
    events.push({event_id: event.event_id, kind: event.kind, recovery: event.counts_as_recovery,
      scheduled_at_s: event.at_s, loss_source_ns: String(beginSource), completion_grab_source_ns: String(completionSource),
      loss_or_release_action_ids: lossRows.map(x => x.ack.action_id),
      tracking_restore_action_ids: trackingRestoreRows.map(x => x.ack.action_id),
      fresh_grab_action_ids: pair.map(x => x.ack.action_id),
      fresh_grab_generations: pair.map(x => String(x.ack.grab_generations[x.action.channel === 'left' ? 0 : 1]))});
    actionEvidence.endEvent();
    await mark('event_' + event.event_id + '_complete', {event_id: event.event_id,
      recovery: event.counts_as_recovery, completion_grab_source_ns: String(completionSource)});
  }

  while (true) {
    const row = await observe();
    if (row.course_time_s >= sourceTarget) break;
    await sleep(100);
  }
  await mark('motion_end');
  await set({b: true, phase: 'end_stop'});
  await pulse(5000, row => row.state.stopped);
  await set({b: false, phase: 'stopped'});
  await pulse(1000);
  // Stop new source acquisitions before archiving the final ACK receipts.
  await page.evaluate(() => { qualification.stopped = true; clearTimeout(qualification.timer); qualification.closeRequestBases?.(); qualification.closeRenderStages?.(); });
  await observe();
  const drainMs = 3000;
  const drainEnd = performance.now() + drainMs;
  let drained = false;
  do {
    const row = await observe();
    if (terminalEvidenceDrained(row.http_transport, actionEvidence)) { drained = true; break; }
    if (performance.now() >= drainEnd) break;
    await page.evaluate(() => teleopCamera.http.requestReceipts());
    await sleep(Math.min(100, Math.max(0, drainEnd - performance.now())));
  } while (performance.now() < drainEnd);
  if (!drained) throw Error(`terminal_receipts_not_drained_within_${drainMs}ms`);
  await mark('end');
  const final = await observe(true);
  const grabs = Object.fromEntries(['left', 'right'].map(side => [side, grabAck(side).length]));
  const expectedGrabs=diagnostic?2:100;
  if (grabs.left !== expectedGrabs || grabs.right !== expectedGrabs) throw Error('exactly_100_fresh_original_grab_acks_per_arm_required:' + JSON.stringify(grabs));
  if (actionEvidence.counts.grabs !== (diagnostic?4:200)) throw Error('exactly_200_distinct_original_grab_ack_ids_required');
  const generationOrder = {};
  for (const side of ['left', 'right']) {
    const rows = grabAck(side).sort((a, b) => a.action.source_time_ns < b.action.source_time_ns ? -1 : 1);
    generationOrder[side] = grabGenerationOrder(rows, side);
  }
  if (events.filter(row => row.recovery).length !== (diagnostic?1:50) || events.filter(row => !row.recovery).length !== (diagnostic?0:49))
    throw Error('exact_50_paired_tracking_recoveries_and_49_paired_routine_regrabs_required');
  if (final.state.grabGenerations?.length !== 2 || !final.state.stopped)
    throw Error('terminal_stop_and_complete_grab_generation_receipts_required');
  const motionStart = originalMotionMarkers.get('motion_start');
  const motionEnd = originalMotionMarkers.get('motion_end');
  if (!motionStart || !motionEnd) throw Error('complete_original_motion_endpoints_required');
  const durationNs = BigInt(motionEnd.original_ns) - BigInt(motionStart.original_ns);
  if (durationNs < (diagnostic?90_000_000_000n:7200_000_000_000n)) throw Error('original_browser_motion_under_7200_seconds');
  result = {schema: 'minimal-g4-browser-execution-v1', verdict: diagnostic?'Pass diagnostic stimulus only':'Pass browser stimulus only', diagnostic_seconds:diagnostic?90:null, client_bundle: observedClientBundle,
    g4_admission: false, course_sha256: crypto.createHash('sha256').update(fs.readFileSync(coursePath)).digest('hex'),
    retention_sha256: retentionSha, motion_start_ns: String(motionStart.original_ns),
    motion_end_ns: String(motionEnd.original_ns), motion_duration_ns: String(durationNs),
    motion_duration_s: Number(durationNs) / 1e9, browser_source_target_seconds: sourceTarget,
    owner_session_seconds_required: 7350,
    fresh_grab_acks_per_arm: grabs, paired_tracking_recoveries: events.filter(row => row.recovery).length,
    owner_grab_generation_order: generationOrder,
    paired_routine_regrabs: events.filter(row => !row.recovery).length, events,
    clock_drain_end: expectedClockStart, session_event_drain_end: expectedSessionStart,
    http_history_drain_end: expectedHttpStart, raw_original_bytes: rawBytes,
    compressed_original_bytes: compressedBytes, wall_motion_seconds: (performance.now() - browserTimerStart) / 1000,
    stop_observed: final.state.stopped, errors};
} catch (error) {
  result = {...result, verdict: 'Fail', error: String(error), stack: error.stack, errors};
} finally {
  if (page) await page.evaluate(() => { qualification.stopped = true; clearTimeout(qualification.timer); qualification.closeRequestBases?.(); qualification.closeRenderStages?.(); }).catch(error => {result.grab_request_observer_cleanup_error=String(error);result.verdict='Fail';});
  memoryObserver?.stop();
  try {await browser.close();}
  catch(error){result.browser_close_error=String(error);result.verdict='Fail';}
  networkObserver.close();result.network_observer=networkObserver.status();
  try {
    if(rolling){await archive.close(result.verdict==='Fail'?(result.error??result.browser_close_error):null);compressedBytes=archive.total;}else{gzip.end(); await finished(file);}
  } catch (error) { result.gzip_error = String(error); }
  if(memoryJournal)try{await memoryJournal.close();}catch(error){memorySetupError ??=String(error).slice(0,256);}
  result.memory_observation={setup_error:memorySetupError,...(memoryObserver?.status() ?? {status:'unavailable'})};
  result.raw_original_bytes = rawBytes;
  result.compressed_original_bytes = compressedBytes;
  fs.writeFileSync(path.join(out, 'browser-result.json'), JSON.stringify(result, null, 2) + '\n', {flag: 'wx'});
}
console.log(JSON.stringify(result));
if (result.verdict !== (diagnostic?'Pass diagnostic stimulus only':'Pass browser stimulus only')) process.exitCode = 1;
