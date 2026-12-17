// Headless reference recorder for the tissue physics in ../index.html.
//
// Runs the browser's own physics code (math → end of step(), sliced out of index.html unchanged, with the body
// models' data) in Node at its native 1/2000 s step through a fixed set of scripted motions, and writes:
//   <out>/<config>.json         parameters, scenario boundaries, layout of the binary files
//   <out>/<config>.input.bin    Float64 per step: torso.p (3), torso.R row-major (9)
//   <out>/<config>.output.bin   Float64 every OUT_EVERY steps: t, node displacement u per side/node (2×3×3),
//                               ligament tension T per side (2×4)
//   <out>/<config>.ripple.bin   Float64 at the same samples: early and delayed offsets per side (2×2)
// The C# port replays the recorded torso pose and is compared against the recorded node motion.
//
// usage: node tools/record_reference.mjs [outDir]
import fs from 'node:fs';
import path from 'node:path';
import vm from 'node:vm';
import { fileURLToPath } from 'node:url';

const here = path.dirname(fileURLToPath(import.meta.url));
const outDir = path.resolve(process.argv[2] || path.join(here, 'out'));
const html = fs.readFileSync(path.join(here, '..', 'index.html'), 'utf8');

const BEGIN = '// ---------- math ----------', END = '// ---------- render ----------';
const i0 = html.indexOf(BEGIN), i1 = html.indexOf(END);
if (i0 < 0 || i1 < i0) throw new Error('physics section markers not found in index.html');
const physics = html.slice(i0, i1);
// the body models (MODELS) and the selected one (MODEL), as the page's own script defines them
const m0 = html.indexOf('const MODELS = [];'), m1 = html.indexOf('// ---- END MODELS ----');
if (m0 < 0 || m1 < m0) throw new Error('MODELS data not found in index.html');
const models = html.slice(m0, m1);

const OUT_EVERY = 2;   // 1000 Hz output

// Scenarios: [name, seconds, setup()]. setup runs inside the sandbox (string), before the scenario's steps.
const SCENARIOS = [
  ['settle', 3, ''],
  ['walk', 6, "mode = 'walk';"],
  ['run', 6, "mode = 'run';"],
  ['jump', 5, "mode = 'jump'; jump.timer = 0;"],
  ['sway', 5, "mode = 'sway';"],
  ['surge', 5, "mode = 'surge';"],
  ['bow', 9, "mode = 'bow';"],
  ['idle', 2, "mode = 'idle';"],
  ['shake', 4, "drag.v[0] += 1.8; drag.v[1] += 1.2; drag.v[2] += 0.4;"]
];

const CONFIGS = {
  default: { model: 'clothed', P: {}, ANCH: {} },
  variant: {
    // the other model, softer, septum on, stronger fold ligament, stiffer links, moved attachments; lies back in the bow
    model: 'cleavage',
    P: { f: 1.7, zeta: 0.3, ligSep: 1, ligImf: 1.5, linkAx: 0.5, bow: -90 },
    ANCH: { up: [0.01, -0.01, 0.005], imf: [0, 0.005, -0.004], n1: [0, -0.005, 0.003] }
  }
};

const driver = `
;(() => {
  const cfg = __cfg;
  Object.assign(P, cfg.P);
  for (const k in cfg.ANCH) ANCH_ADJ[k] = cfg.ANCH[k].slice();
  updateShape();
  const scen = __scen, outEvery = __outEvery;
  const totalSteps = scen.reduce((s, x) => s + Math.round(x[1] / DT), 0);
  const nOut = Math.floor(totalSteps / outEvery);
  const inp = new Float64Array(totalSteps * 12);
  const out = new Float64Array(nOut * 27);
  const ripple = new Float64Array(nOut * 4); // early, late per side
  const marks = [];
  let k = 0, o = 0;
  for (const [name, sec, setup] of scen) {
    __setup(setup);
    const n = Math.round(sec / DT);
    marks.push({ name, startStep: k, steps: n });
    for (let s = 0; s < n; s++) {
      step(DT);
      inp.set(torso.p, k * 12); inp.set(torso.R, k * 12 + 3);
      k++;
      if (k % outEvery === 0) {
        let w = o * 27; out[w++] = t;
        for (const b of B) for (let i = 0; i < 3; i++) { out[w++] = b.n[i].u[0]; out[w++] = b.n[i].u[1]; out[w++] = b.n[i].u[2]; }
        for (const b of B) for (let l = 0; l < 4; l++) out[w++] = b.lig[l].T;
        ripple.set([B[0].early, B[0].late, B[1].early, B[1].late], o * 4);
        o++;
      }
    }
  }
  return { inp, out, ripple, marks, totalSteps, nOut, P: { ...P }, ANCH_ADJ: JSON.parse(JSON.stringify(ANCH_ADJ)), DT,
           model: MODEL.id, shape: MODEL.shape, vol: MODEL.vol };
})()`;

fs.mkdirSync(outDir, { recursive: true });
for (const [cname, cfg] of Object.entries(CONFIGS)) {
  const ctx = vm.createContext({ Math, JSON, Float64Array, Object, Array, Number, console });
  // setup snippets run in the same scope as the physics code (they assign its top-level `let`s)
  const code = models + `\nlet MODEL = MODELS.find(m => m.id === ${JSON.stringify(cfg.model)});\n` + physics +
    `\nfunction __setup(src) { if (src) eval(src); }\n` +
    driver.replace('__cfg', JSON.stringify(cfg)).replace('__scen', JSON.stringify(SCENARIOS)).replace('__outEvery', OUT_EVERY);
  const t0 = performance.now();
  const r = vm.runInContext(code, ctx, { filename: 'index.html#physics' });
  const ms = performance.now() - t0;
  fs.writeFileSync(path.join(outDir, `${cname}.input.bin`), Buffer.from(r.inp.buffer));
  fs.writeFileSync(path.join(outDir, `${cname}.output.bin`), Buffer.from(r.out.buffer));
  fs.writeFileSync(path.join(outDir, cname + ".ripple.bin"), Buffer.from(r.ripple.buffer));
  const meta = {
    config: cname, dt: r.DT, totalSteps: r.totalSteps, outEvery: OUT_EVERY, nOut: r.nOut,
    inputLayout: 'per step: p[3], R[9] row-major (sim frame: x = character left, y up, z forward; world y up)',
    outputLayout: 'per sample: t, u[side 0..1][node 0..2][3], T[side 0..1][lig 0..3]; side 0 is s = -1',
    model: r.model, shape: r.shape, vol: r.vol, P: r.P, ANCH_ADJ: r.ANCH_ADJ, scenarios: r.marks
  };
  fs.writeFileSync(path.join(outDir, `${cname}.json`), JSON.stringify(meta, null, 2));
  console.log(`${cname}: ${r.totalSteps} steps (${(r.totalSteps * r.DT).toFixed(1)} s simulated) in ${ms.toFixed(0)} ms → ${outDir}`);
}
