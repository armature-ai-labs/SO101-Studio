// Walks the whole wizard in a headless browser against a CALIBRATOR_FAKE=1 server: calibrate and save one arm,
// then start and cancel another. Fails on any page error or console error.
//   CALIBRATOR_FAKE=1 ./calibrator/start.sh &
//   PLAYWRIGHT_CORE=/path/to/node_modules/playwright-core CHROMIUM=/path/to/chrome-headless-shell \
//     SHOTS=/tmp/shots node calibrator/tests/wizard_e2e.cjs
const path = require('path');
const fs = require('fs');
const { chromium } = require(process.env.PLAYWRIGHT_CORE || 'playwright-core');

const BASE = process.env.BASE_URL || 'http://localhost:8090';
const SHOTS = process.env.SHOTS || path.join(__dirname, 'screenshots');
const VIEWPORT = { width: 1440, height: 900 };
const APPROACH_MS = 2500;      // the pretend hand is part way to the middle pose: some joints still off
const MID_SWEEP_MS = 7000;     // a few joints recorded, the next one highlighted
const SWEEP_TIMEOUT_MS = 40000;

async function main() {
  fs.mkdirSync(SHOTS, { recursive: true });
  const browser = await chromium.launch({
    executablePath: process.env.CHROMIUM,
    args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'],
  });
  const page = await browser.newPage({ viewport: VIEWPORT, colorScheme: 'dark' });
  const problems = [];
  page.on('pageerror', e => problems.push(`pageerror: ${e.message}`));
  page.on('console', m => { if (m.type() === 'error') problems.push(`console: ${m.text()}`); });
  const shot = async (name) => {
    const file = path.join(SHOTS, `${name}.png`);
    await page.screenshot({ path: file });
    console.log('screenshot', file);
  };
  const stepBody = () => page.locator('#step-body').innerText();

  await page.goto(BASE, { waitUntil: 'networkidle' });
  await page.waitForSelector('.arm-card');
  await page.waitForTimeout(1500);   // STL meshes
  await shot('1-pick');

  await page.click('[data-role="right_follower"]');
  await page.waitForSelector('[data-action="confirm"]');
  await shot('2-safety');
  await page.click('[data-action="confirm"]');
  await page.waitForSelector('[data-action="set_middle"]');
  await page.waitForTimeout(APPROACH_MS);
  await shot('3-middle');
  await page.waitForFunction(() => document.querySelectorAll('.guide-list .is-bad').length === 0, null, { timeout: 15000 });

  await page.click('[data-action="set_middle"]');
  await page.waitForSelector('.range-list');
  await page.waitForTimeout(MID_SWEEP_MS);
  await shot('4-range');
  await page.waitForFunction(() => document.querySelectorAll('.range-row.is-ok').length === 6, null, { timeout: SWEEP_TIMEOUT_MS });
  await page.click('[data-action="finish"]');
  await page.waitForSelector('.review-table');
  await shot('5-review');
  if (!(await page.locator('.review-table td.is-changed').count())) problems.push('review: no changed value highlighted');

  await page.click('[data-action="save"]');
  await page.waitForSelector('.saved-card');
  await shot('5-saved');
  const saved = await stepBody();
  if (!saved.includes('matches')) problems.push(`saved: read-back not confirmed:\n${saved}`);
  await page.click('[data-action="reconnect"]');
  await page.waitForFunction(() => document.querySelector('#step-body').innerText.includes('Studio: Fake mode'));
  await page.click('[data-action="done"]');
  await page.waitForSelector('.arm-card');
  const card = await page.locator('[data-role="right_follower"]').innerText();
  if (!card.includes('Calibrated')) problems.push(`card after save: ${card}`);

  await page.click('[data-role="left_leader"]');
  await page.click('[data-action="confirm"]');
  await page.waitForSelector('[data-action="set_middle"]');
  await page.click('[data-action="set_middle"]');
  await page.waitForSelector('.range-list');
  await page.click('[data-action="cancel"]');
  await page.waitForSelector('#outcome:not([hidden])');
  await shot('cancelled');
  const outcome = await page.locator('#outcome').innerText();
  if (!outcome.includes('Calibration cancelled') || !outcome.includes('Torque off')) problems.push(`cancel outcome: ${outcome}`);

  await browser.close();
  if (problems.length) {
    console.error(problems.join('\n'));
    process.exit(1);
  }
  console.log('wizard e2e: OK, 0 page errors');
}

main().catch(e => { console.error(e); process.exit(1); });
