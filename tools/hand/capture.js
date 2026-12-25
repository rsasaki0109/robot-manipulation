// Captures the hand demo from the page: the same query three times, with a
// stepped frame clock (every frame advances the page exactly 1/30 s).
//   blind:  planned without the hand's forecast, played up to where it hits
//   wait:   with the forecast, the straight path only: it waits
//   around: with the forecast, the default pipeline: it goes around
const { chromium } = require('playwright');
const fs = require('fs');
const OUT = __dirname;
const STEP = 1000 / 30;
const INIT = () => {
  const real = performance.now.bind(performance);
  let virt = real(), at = real(), queue = [], id = 0;
  performance.now = () => virt + (real() - at);
  window.requestAnimationFrame = (cb) => { queue.push([++id, cb]); return id; };
  window.cancelAnimationFrame = (k) => { queue = queue.filter(([i]) => i !== k); };
  window.__pump = (ms) => {
    virt += ms; at = real();
    const q = queue; queue = [];
    for (const [, cb] of q) cb(virt);
  };
};
(async () => {
  const b = await chromium.launch({ args: ['--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });
  const p = await b.newPage({ viewport: { width: 1280, height: 720 }, deviceScaleFactor: 1 });
  const errs = [];
  p.on('pageerror', (e) => errs.push(e.message));
  p.on('console', (m) => { if (m.type() === 'error') errs.push(m.text()); });
  await p.addInitScript(INIT);
  await p.goto('http://localhost:8765/');
  for (let i = 0; i < 600; i++) {
    if (await p.evaluate(() => window.__ready === true)) break;
    await p.evaluate(() => window.__pump(33)); await p.waitForTimeout(100);
  }
  const pump = (ms) => p.evaluate((m) => window.__pump(m), ms);
  const pumpN = async (n) => { for (let i = 0; i < n; i++) await pump(STEP); };
  const busy = () => p.evaluate(() => document.querySelector('#tabs button').disabled);
  const statusNow = () => p.evaluate(() => document.getElementById('status').innerText);
  async function scene(name, act, holdS = 1.5) {
    const dir = `${OUT}/${name}`;
    fs.rmSync(dir, { recursive: true, force: true });
    fs.mkdirSync(dir, { recursive: true });
    const frames = [];
    let t = 0;
    const shot = async () => {
      await p.screenshot({ path: `${dir}/f_${String(frames.length).padStart(4, '0')}.jpg`, type: 'jpeg', quality: 90 });
      frames.push({ t, status: await statusNow() });
    };
    const frame = async () => { await pump(STEP); t += STEP / 1000; await shot(); };
    await shot();
    await act();
    for (let i = 0; i < 3; i++) await frame();
    // the blind replay holds the red hand for 1.5 s of real time
    while (await busy()) { await frame(); if (name === 'blind') await p.waitForTimeout(STEP); }
    for (let i = 0; i < Math.round(holdS * 30); i++) await frame();
    fs.writeFileSync(`${dir}/frames.json`, JSON.stringify(frames));
    fs.writeFileSync(`${dir}/stats.txt`, await p.$eval('#stats', (e) => e.innerText));
    console.log(name, frames.length, 'frames', t.toFixed(1), 's');
  }
  await p.selectOption('#scene', 'free');
  await pumpN(10);
  await p.check('#handon');
  await pumpN(10);
  // closer, from the side the hand is seen across
  await p.evaluate(() => window.__view([1.25, -0.95, 0.85], [0.35, 0.05, 0.3]));
  await pumpN(5);
  const reset = async () => { await p.evaluate(() => window.__setArm()); await pumpN(5); };
  // a first plan, to have its blind twin
  await p.click('#plan');
  while (await busy()) await pump(STEP);
  await reset();
  await scene('blind', () => p.click('#handblind'));
  await reset();
  await p.uncheck('#handaround');
  await scene('wait', () => p.click('#plan'));
  await reset();
  await p.check('#handaround');
  await scene('around', () => p.click('#plan'));
  console.log(await p.$eval('#log', (e) => e.innerText.split('\n').slice(0, 6).join('\n')));
  console.log('ERRORS', errs.join(' | '));
  await b.close();
})();
