// Reference values for the shape side of index.html: warpJS (= the shader's restCoord) and volCorrection,
// evaluated by the page's own code (sliced out unchanged) on seeded random inputs.
//   <out>/warp_reference.json
// usage: node tools/record_warp.mjs [outDir]
import fs from 'node:fs';
import path from 'node:path';
import vm from 'node:vm';
import { fileURLToPath } from 'node:url';

const here = path.dirname(fileURLToPath(import.meta.url));
const outDir = path.resolve(process.argv[2] || path.join(here, 'out'));
const html = fs.readFileSync(path.join(here, '..', 'index.html'), 'utf8');
const slice = (a, b) => {
  const i0 = html.indexOf(a), i1 = html.indexOf(b, i0);
  if (i0 < 0 || i1 < 0) throw new Error('marker not found: ' + a + ' / ' + b);
  return html.slice(i0, i1);
};
const code = slice('const MODELS = [];', '// ---- END MODELS ----') + 'let MODEL = MODELS[0];\n' +
             slice('// ---------- math ----------', '// ---------- render ----------') +
             slice('// Volume correction.', 'function updateCamera') + `
;(() => {
  let seed = 12345;
  const rnd = () => (seed = (seed * 1664525 + 1013904223) >>> 0) / 4294967296;
  const u = (a) => (rnd() * 2 - 1) * a;
  const D3 = () => [[u(0.02), u(0.03), u(0.01)], [u(0.05), u(0.06), u(0.04)], [u(0.07), u(0.09), u(0.06)]];
  paused = true;                     // volCorrection recomputes both sides on every call
  const res = { models: MODELS.map(m => ({ id: m.id, shape: m.shape, vol: m.vol })), warp: [], volume: [] };
  for (const m of MODELS) {
    MODEL = m; updateShape(); VQ.key = '';
    const model = m.id;
    for (let i = 0; i < 60; i++) {
      const D = D3(), q = [u(0.12), u(0.15), rnd() * 0.16 - 0.03], o = [0, 0, 0, 0, 0, 0, 0];
      warpJS(q[0], q[1], q[2], D, o);
      res.warp.push({ model, D, q, out: o.slice() });
    }
    for (let i = 0; i < 12; i++) {
      const D = i === 0 ? [[0, 0, 0], [0, 0, 0], [0, 0, 0]] : D3();
      res.volume.push({ model, D, side0: volCorrection(0, D).slice(), side1: volCorrection(1, D).slice() });
    }
  }
  return res;
})()`;

const ctx = vm.createContext({ Math, JSON, Float64Array, Object, Array, Number, console });
const res = vm.runInContext(code, ctx, { filename: 'index.html#warp' });
fs.mkdirSync(outDir, { recursive: true });
fs.writeFileSync(path.join(outDir, 'warp_reference.json'), JSON.stringify(res));
console.log(`warp: ${res.warp.length} cases, volume: ${res.volume.length} cases → ${path.join(outDir, 'warp_reference.json')}`);
