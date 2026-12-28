// Ranks MoveIt 2's colliding shelf paths by how much of them the page sees
// go through a board (the page checks this crate's model at every frame).
//   SO101_DIR=... node scan.js QUERIES MOVEIT1 MOVEIT2
const { chromium } = require('playwright');
const fs = require('fs');
const path = require('path');
const [Q, ...RUNS] = process.argv.slice(2);
const SO101 = process.env.SO101_DIR;
const queries = JSON.parse(fs.readFileSync(Q));
(async () => {
  const b = await chromium.launch({ args: ['--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });
  const p = await b.newPage({ viewport: { width: 1280, height: 720 } });
  await p.goto('http://localhost:8765/urdf.html');
  await p.waitForFunction(() => typeof window.__idle === 'function' && !document.getElementById('controls').hidden, null, { timeout: 120000 });
  await p.setInputFiles('#fileinput', [path.join(SO101, 'so101.urdf'),
    ...fs.readdirSync(path.join(SO101, 'meshes')).map((f) => path.join(SO101, 'meshes', f))]);
  await p.waitForFunction(() => document.getElementById('log').textContent.includes('so101.urdf:'), null, { timeout: 120000 });
  const shelves = queries.scenes.find((s) => s.name === 'shelves').boxes;
  const rows = [];
  for (const [k, file] of RUNS.entries()) {
    for (const r of JSON.parse(fs.readFileSync(file)).results) {
      if (!r.success || r.mesh_free) continue;
      const q = queries.queries[r.index];
      rows.push(await p.evaluate(([way, boxes, q, run, index]) => {
        const s = [way[0]];
        for (let i = 1; i < way.length; i++) {
          const a = way[i - 1], c = way[i];
          const n = Math.max(1, Math.ceil(Math.max(...a.map((x, j) => Math.abs(c[j] - x))) * 30));
          for (let m = 1; m <= n; m++) s.push(a.map((x, j) => x + ((c[j] - x) * m) / n));
        }
        const hits = s.filter((x) => window.__call({ cmd: 'urdf_check', q: x, boxes }).colliding).length;
        let ours = null;
        try {
          const o = window.__call({ cmd: 'urdf_plan', start: q.start, goal: q.goal, boxes, seed: 1 });
          ours = { proposer: o.info.proposer, hits: o.q.filter((x) => window.__call({ cmd: 'urdf_check', q: x, boxes }).colliding).length };
        } catch (e) { ours = e.message; }
        return { run, index, frames: s.length, hits, ours };
      }, [r.waypoints, shelves, q, k + 1, r.index]));
    }
  }
  rows.sort((a, c) => c.hits - a.hits);
  for (const r of rows) console.log(JSON.stringify(r));
  await b.close();
})();
