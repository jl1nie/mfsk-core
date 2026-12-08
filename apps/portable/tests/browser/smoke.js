// A phone-sized browser against a running `mfsk-portable --sim call`: the page goes live, a CQ row is tapped, CALL is confirmed, the QSO completes. By hand, not in CI (it needs a
// Chromium and playwright-core). Last run 2026-12-08, Chromium 140, 390x844 touch: all lines printed as below, no page errors.
//
//   cargo run --release -p mfsk-portable -- --sim call --snr -10 --slots 60 --http 127.0.0.1:8080 --speed 10 --account u:p &
//   NODE_PATH=<dir with playwright-core> CHROME=<path to chrome> node apps/portable/tests/browser/smoke.js
//
// expected: "CQ rows: [ '00:30-131000CQ W1AW FN31' ]", "callbar shows: W1AW true", "after CALL: phase CALLING · W1AW", "later: phase OFF | count 1", "errors: []"
const { chromium } = require('playwright-core');
const base = process.env.BASE || 'http://127.0.0.1:8080';
(async () => {
  const b = await chromium.launch({ executablePath: process.env.CHROME });
  const ctx = await b.newContext({ viewport: { width: 390, height: 844 }, hasTouch: true, httpCredentials: { username: 'u', password: 'p' } });
  const p = await ctx.newPage();
  const errs = [];
  p.on('pageerror', e => errs.push(String(e)));
  p.on('console', m => m.type() === 'error' && errs.push(m.text()));
  await p.goto(base + '/');
  await p.waitForSelector('#rows .hr.cq', { timeout: 40000 });
  console.log('CQ rows:', await p.locator('#rows .hr.cq').allTextContents());
  await p.tap('#rows .hr.cq >> nth=0');
  console.log('callbar shows:', await p.textContent('#callwho'), await p.isVisible('#callbar'));
  await p.tap('#callgo');
  await p.waitForTimeout(1500);
  console.log('after CALL: phase', await p.textContent('#phase'), '| toast:', await p.textContent('#toast'));
  await p.waitForTimeout(40000);
  console.log('later: phase', await p.textContent('#phase'), '| count', await p.textContent('#logged'));
  console.log('errors:', errs);
  await b.close();
})();
