// Loopback desktop-only proof of document and session retirement; no input.
import {chromium} from '../neck-follow/candidate/operator/preview/node_modules/playwright/index.mjs';

const target = new URL(process.argv[2] ?? 'http://127.0.0.1:17890/');
if (target.protocol !== 'http:' || target.hostname !== '127.0.0.1' || target.port !== '17890')
  throw Error('local preview URL required');
const executablePath = process.env.TELEOP_CHROMIUM_EXECUTABLE;
const browser = await chromium.launch({headless:true, ...(executablePath ? {executablePath} : {}),
  args:['--no-sandbox','--use-angle=swiftshader','--enable-webgl','--enable-unsafe-swiftshader']});
const result = {scope:'loopback desktop; no XR or operator input', errors:[]};
try {
  const first = await browser.newPage({viewport:{width:960,height:540}});
  first.on('pageerror', error => result.errors.push(String(error)));
  await first.goto(target.href, {waitUntil:'domcontentloaded', timeout:10000});
  await first.waitForFunction(() => window.teleopCamera?.frames > 0 && window.teleopCamera?.shown,
    undefined, {timeout:12000});
  const old = await first.evaluate(async () => ({
    headers:(await import('/control-http.mjs')).clientHeaders,
    session:window.teleopCamera.session.bootstrap.stamp.session_epoch,
    clock:window.teleopCamera.session.bootstrap.clock_epoch,
    state:window.teleopCamera.control.snapshot(), frames:window.teleopCamera.frames
  }));
  await first.close();
  const second = await browser.newPage({viewport:{width:960,height:540}});
  second.on('pageerror', error => result.errors.push(String(error)));
  const started = performance.now();
  await second.goto(target.href, {waitUntil:'domcontentloaded', timeout:10000});
  await second.waitForFunction(oldSession => window.teleopCamera?.frames > 0 && window.teleopCamera?.shown &&
    window.teleopCamera?.session?.bootstrap?.stamp?.session_epoch !== oldSession, old.session, {timeout:15000});
  const fresh = await second.evaluate(async () => ({
    headers:(await import('/control-http.mjs')).clientHeaders,
    session:window.teleopCamera.session.bootstrap.stamp.session_epoch,
    clock:window.teleopCamera.session.bootstrap.clock_epoch,
    state:window.teleopCamera.control.snapshot(), frames:window.teleopCamera.frames
  }));
  result.firstFrameAfterSecondOpenMs = performance.now() - started;
  async function controlStatus(headers, session) {
    const response = await fetch(new URL('/control',target), {headers:{...headers,'X-Teleop-Session-Epoch':session},
      signal:AbortSignal.timeout(2000)});
    await response.arrayBuffer();
    return response.status;
  }
  result.status = {
    oldDocumentOldSession:await controlStatus(old.headers,old.session),
    oldDocumentNewSession:await controlStatus(old.headers,fresh.session),
    newDocumentOldSession:await controlStatus(fresh.headers,old.session),
    newDocumentNewSession:await controlStatus(fresh.headers,fresh.session)
  };
  result.old = old; result.fresh = fresh;
  if (old.session===fresh.session || old.clock===fresh.clock || old.headers['X-Teleop-Document-Epoch']===fresh.headers['X-Teleop-Document-Epoch'] ||
      fresh.state.enabled || result.errors.length || result.status.oldDocumentOldSession!==409 ||
      result.status.oldDocumentNewSession!==409 || result.status.newDocumentOldSession!==409 || result.status.newDocumentNewSession!==200)
    throw Error('rejoin authority assertion failed');
  console.log(JSON.stringify(result));
} catch (error) {
  console.error(JSON.stringify({...result,error:String(error)}));
  process.exitCode=1;
} finally {
  await browser.close();
}
