// Captures the "Your robot" page (web/site/urdf.html) with a stepped frame
// clock (every frame advances the page exactly 1/30 s):
//   so101: the SO-101's folder chosen, loaded, then planned to random goals
//   g1:    the Unitree G1's folder: the arm finder picks the torso, the
//          left arm's links are typed in, then it is planned
// The robots' folders: SO101_DIR (holding so101.urdf and meshes/) and
// G1_DIR (holding g1_23dof.urdf and meshes/).
const { chromium } = require('playwright');
const fs = require('fs');
const path = require('path');
const OUT = __dirname;
const STEP = 1000 / 30;
const SO101 = process.env.SO101_DIR;
const G1 = process.env.G1_DIR;
if (!SO101 || !G1) throw new Error('set SO101_DIR and G1_DIR');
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
const folder = (dir, urdf) => [path.join(dir, urdf),
  ...fs.readdirSync(path.join(dir, 'meshes')).map((f) => path.join(dir, 'meshes', f))];

(async () => {
  const b = await chromium.launch({ args: ['--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });
  const p = await b.newPage({ viewport: { width: 1280, height: 720 }, deviceScaleFactor: 1 });
  const errs = [];
  p.on('pageerror', (e) => errs.push(e.message));
  p.on('console', (m) => { if (m.type() === 'error') errs.push(m.text()); });
  await p.addInitScript(INIT);
  await p.goto('http://localhost:8765/urdf.html');
  const pump = (ms) => p.evaluate((m) => window.__pump(m), ms);
  for (let i = 0; i < 600; i++) {
    if (await p.evaluate(() => typeof window.__idle === 'function'
      && !document.getElementById('controls').hidden)) break;
    await pump(33); await p.waitForTimeout(100);
  }
  const info = {};
  async function take(name, act, holdS = 1.0) {
    const dir = `${OUT}/${name}`;
    fs.rmSync(dir, { recursive: true, force: true });
    fs.mkdirSync(dir, { recursive: true });
    const frames = [];
    let t = 0;
    let moving = false; // frames of a planned move, which the video slows
    const shot = async () => {
      await p.screenshot({ path: `${dir}/f_${String(frames.length).padStart(4, '0')}.jpg`, type: 'jpeg', quality: 90 });
      frames.push({ t, moving });
    };
    const frame = async () => { await pump(STEP); t += STEP / 1000; await shot(); };
    const frames_ = async (n) => { for (let i = 0; i < n; i++) await frame(); };
    // the panel scrolled to its top or bottom over `n` frames
    const scroll = async (to, n = 15) => {
      const from = await p.evaluate(() => document.getElementById('panel').scrollTop);
      const end = to === 'top' ? 0 : await p.evaluate(() => {
        const el = document.getElementById('panel');
        return el.scrollHeight - el.clientHeight;
      });
      for (let i = 1; i <= n; i++) {
        const s = from + (end - from) * (1 - Math.cos((Math.PI * i) / n)) / 2;
        await p.evaluate((v) => { document.getElementById('panel').scrollTop = v; }, s);
        await frame();
      }
    };
    // a robot's files chosen: the drop zone lit, then loaded
    const choose = async (list, until) => {
      await scroll('top', 10);
      await p.evaluate(() => document.getElementById('drop').classList.add('over'));
      await frames_(15);
      await p.evaluate(() => document.getElementById('drop').classList.remove('over'));
      await p.setInputFiles('#fileinput', list);
      for (let i = 0; i < 400; i++) {
        if (await p.evaluate((u) => document.getElementById('log').textContent.includes(u), until)) break;
        await pump(STEP); await p.waitForTimeout(50);
      }
      await frames_(20);
    };
    // to a random goal, shown, then planned and played to its end
    const planRandom = async () => {
      await p.evaluate(() => document.getElementById('randgoal').click());
      await frames_(12);
      await p.evaluate(() => document.getElementById('plan').click());
      const t0 = Date.now();
      moving = true;
      do { await frame(); } while (!(await p.evaluate(() => window.__idle())) && Date.now() - t0 < 120000);
      moving = false;
      await frames_(6);
      return p.evaluate(() => document.getElementById('log').firstChild.textContent);
    };
    await shot();
    info[name] = await act({ frame, frames_, choose, planRandom, scroll });
    await frames_(Math.round(holdS * 30));
    fs.writeFileSync(`${dir}/frames.json`, JSON.stringify(frames));
    console.log(name, frames.length, 'frames', JSON.stringify(info[name]));
  }

  await take('so101', async ({ choose, planRandom, scroll }) => {
    await choose(folder(SO101, 'so101.urdf'), 'so101.urdf:');
    await scroll('bottom');
    const stats = await p.textContent('#stats');
    const plans = [];
    for (let i = 0; i < 4; i++) plans.push(await planRandom());
    return { stats, plans };
  });

  await take('g1', async ({ frames_, choose, planRandom, scroll }) => {
    await choose(folder(G1, 'g1_23dof.urdf'), 'g1_23dof.urdf:');
    await scroll('bottom');
    await frames_(30);
    await scroll('top', 10);
    const auto = await p.textContent('#stats');
    for (const [id, text] of [['#base', 'torso_link'], ['#tip', 'left_wrist_roll_rubber_hand']]) {
      for (let k = 0; k <= text.length; k++) {
        await p.evaluate(([sel, v]) => { const el = document.querySelector(sel); el.value = v; el.focus({ preventScroll: true }); }, [id, text.slice(0, k)]);
        await frames_(1);
      }
    }
    await p.evaluate(() => document.getElementById('reload').click());
    for (let i = 0; i < 400; i++) {
      if (await p.evaluate(() => document.getElementById('stats').textContent.includes('left_wrist'))) break;
      await pump(STEP); await p.waitForTimeout(50);
    }
    await frames_(10);
    await scroll('bottom');
    const stats = await p.textContent('#stats');
    const plans = [];
    for (let i = 0; i < 3; i++) plans.push(await planRandom());
    return { auto, stats, plans };
  });

  fs.writeFileSync(`${OUT}/info.json`, JSON.stringify(info, null, 1));
  console.log('errors:', errs);
  await b.close();
})();
