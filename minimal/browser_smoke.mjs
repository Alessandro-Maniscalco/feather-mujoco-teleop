// Read-only local browser check: no XR session, controller input or Enable.
import {chromium} from '../neck-follow/candidate/operator/preview/node_modules/playwright/index.mjs';

const target = new URL(process.argv[2] ?? 'http://127.0.0.1:17890/');
const attempts = Number(process.argv[3] ?? '1');
if (target.protocol !== 'http:' || target.hostname !== '127.0.0.1' || target.port !== '17890' || ![1,2].includes(attempts)) {
  throw Error('local preview URL and one or two connections required');
}
const executablePath = process.env.TELEOP_CHROMIUM_EXECUTABLE;
const browser = await chromium.launch({headless:true, ...(executablePath ? {executablePath} : {}),
  args:['--no-sandbox','--use-angle=swiftshader','--enable-webgl','--enable-unsafe-swiftshader']});
const results = [];
try {
  for (let attempt=1; attempt<=attempts; attempt++) {
    const page = await browser.newPage({viewport:{width:960,height:540}});
    const pageErrors = [], frameStreamStatuses = [];
    page.on('pageerror', error => pageErrors.push(String(error)));
    page.on('response', response => {
      if (new URL(response.url()).pathname === '/frame-stream' && frameStreamStatuses.length < 32)
        frameStreamStatuses.push(response.status());
    });
    try {
      await page.goto(target.href, {waitUntil:'domcontentloaded', timeout:10000});
      await page.waitForFunction(() => window.teleopCamera && window.teleopCamera.frames > 0 && window.teleopCamera.shown,
        undefined, {timeout:12000});
      const result = await page.evaluate(() => ({frames:window.teleopCamera.frames,
        shown:Boolean(window.teleopCamera.shown),errors:window.teleopCamera.errors,
        media:window.teleopCamera.media,canvas:!!document.querySelector('canvas')}));
      if (!result.canvas || !result.shown || result.frames < 1 || result.errors.length || pageErrors.length) {
        throw Error(JSON.stringify({result,pageErrors}));
      }
      results.push({attempt,...result,pageErrors,frameStreamStatuses});
    } catch (error) {
      const state = await page.evaluate(() => ({cameraPresent:!!window.teleopCamera,
        frames:window.teleopCamera?.frames ?? null, shown:!!window.teleopCamera?.shown,
        errors:window.teleopCamera?.errors ?? [], media:window.teleopCamera?.media ?? null})).catch(() => null);
      console.error(JSON.stringify({attempt,error:String(error),state,pageErrors,frameStreamStatuses,priorResults:results}));
      process.exitCode = 1;
      break;
    } finally {
      await page.close();
    }
  }
  if (!process.exitCode) console.log(JSON.stringify({scope:'local desktop browser; no Quest or operator input',results}));
} finally {
  await browser.close();
}
