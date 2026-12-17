// The body meshes of index.html deformed by TissueWarp.DeformVertex with the mesh's own masks (as Unity does), for
// comparison with index.html's vertex shader in the browser (tools/check_mesh_browser.js).
//   compare -- tools/out mesh   →   tools/out/mesh_check.json
// The mesh is decoded as index.html's decodeMesh() does (positions, masks, area-weighted normals and mask
// gradients), in double precision.
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using System.Text.Json;
using System.Text.RegularExpressions;
using JiggleTissue;

static class MeshCheck
{
    public sealed class Model
    {
        public string id; public JsonElement shape, vol;
        public V3[] pos, nrm, g0, g1; public double[] m0, m1;
    }

    public static List<Model> Load(string htmlPath)
    {
        string html = File.ReadAllText(htmlPath);
        var re = new Regex(@"MODELS\.push\(\{ id: ""([^""]*)"", label: ""[^""]*"", name: ""[^""]*"", meta: (\{[^}]*\}),\s*shape: (\{[^}]*\}),\s*vol: (\[[^\]]*\]),\s*b64: '([A-Za-z0-9+/=]*)' \}\);");
        var list = new List<Model>();
        foreach (Match m in re.Matches(html))
        {
            var meta = JsonDocument.Parse(m.Groups[2].Value).RootElement;
            int nV = meta.GetProperty("nV").GetInt32(), nT = meta.GetProperty("nT").GetInt32();
            double[] lo = meta.GetProperty("lo").EnumerateArray().Select(e => e.GetDouble()).ToArray();
            double[] sc = meta.GetProperty("sc").EnumerateArray().Select(e => e.GetDouble()).ToArray();
            byte[] bin = Convert.FromBase64String(m.Groups[5].Value);
            var md = new Model
            {
                id = m.Groups[1].Value, shape = JsonDocument.Parse(m.Groups[3].Value).RootElement, vol = JsonDocument.Parse(m.Groups[4].Value).RootElement,
                pos = new V3[nV], nrm = new V3[nV], g0 = new V3[nV], g1 = new V3[nV], m0 = new double[nV], m1 = new double[nV]
            };
            // index.html keeps positions in a Float32Array
            for (int v = 0; v < nV; v++)
                md.pos[v] = new V3((float)(lo[0] + BitConverter.ToUInt16(bin, 6 * v) * sc[0]), (float)(lo[1] + BitConverter.ToUInt16(bin, 6 * v + 2) * sc[1]), (float)(lo[2] + BitConverter.ToUInt16(bin, 6 * v + 4) * sc[2]));
            int maskAt = 6 * nV, idxAt = 11 * nV + (11 * nV) % 2;
            for (int v = 0; v < nV; v++) { md.m0[v] = bin[maskAt + 4 * v] / 255.0; md.m1[v] = bin[maskAt + 4 * v + 1] / 255.0; }
            var w = new double[nV];
            for (int t = 0; t < nT; t++)
            {
                int a = BitConverter.ToUInt16(bin, idxAt + 6 * t), b = BitConverter.ToUInt16(bin, idxAt + 6 * t + 2), c = BitConverter.ToUInt16(bin, idxAt + 6 * t + 4);
                V3 e1 = md.pos[b] - md.pos[a], e2 = md.pos[c] - md.pos[a], N = Cross(e1, e2);
                double A2 = V3.Dot(N, N);
                if (A2 < 1e-20) continue;
                double area = Math.Sqrt(A2) / 2;
                V3 k2 = Cross(e2, N), k1 = Cross(N, e1);
                V3 Grad(double[] f) => (k2 * (f[b] - f[a]) + k1 * (f[c] - f[a])) * (1 / A2);
                V3 ga = Grad(md.m0), gb = Grad(md.m1);
                foreach (int v in new[] { a, b, c }) { md.nrm[v] += N; md.g0[v] += ga * area; md.g1[v] += gb * area; w[v] += area; }
            }
            for (int v = 0; v < nV; v++)
            {
                double l = md.nrm[v].Length; md.nrm[v] = md.nrm[v] * (1 / (l > 0 ? l : 1));
                double ww = w[v] > 0 ? w[v] : 1; md.g0[v] = md.g0[v] * (1 / ww); md.g1[v] = md.g1[v] * (1 / ww);
            }
            list.Add(md);
        }
        return list;
    }

    static V3 Cross(V3 a, V3 b) => new V3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
    static double[] Arr(V3 v) => new[] { v.x, v.y, v.z };

    /// <summary>Deform every vertex of both models at the largest moments of the recorded motions and write them out.</summary>
    public static void Write(string dir)
    {
        string html = Path.Combine(dir, "..", "..", "index.html");
        var models = Load(html);
        var states = new List<object>();
        foreach (var cfg in new[] { "default", "variant" })
        {
            var meta = JsonDocument.Parse(File.ReadAllText(Path.Combine(dir, cfg + ".json"))).RootElement;
            var ripple = ReadF64(Path.Combine(dir, cfg + ".ripple.bin"));
            var outp = ReadF64(Path.Combine(dir, cfg + ".output.bin"));
            var md = models.First(m => m.id == meta.GetProperty("model").GetString());
            var sim = new TissueSim { Shape = WarpTests.ShapeOf(md.shape, md.vol) };
            var A = meta.GetProperty("ANCH_ADJ");
            V3 J(string k) { var e = A.GetProperty(k); return new V3(e[0].GetDouble(), e[1].GetDouble(), e[2].GetDouble()); }
            sim.Adj.n0 = J("n0"); sim.Adj.n1 = J("n1"); sim.Adj.n2 = J("n2");
            var w = new TissueWarp(); w.UpdateFrom(sim);
            // the moments: front node highest / lowest in the jump, most sideways in the sway, deepest in the bow
            var picks = new List<(string name, int smp)>();
            foreach (var (scen, f) in new (string, Func<V3, double>)[] { ("jump", u => u.y), ("jump", u => -u.y), ("sway", u => Math.Abs(u.x)), ("bow", u => u.z), ("shake", u => u.Length) })
            {
                var s = meta.GetProperty("scenarios").EnumerateArray().First(e => e.GetProperty("name").GetString() == scen);
                int a = s.GetProperty("startStep").GetInt32() / 2, b = (s.GetProperty("startStep").GetInt32() + s.GetProperty("steps").GetInt32()) / 2;
                int best = a; double bv = double.NegativeInfinity;
                for (int smp = a; smp < b; smp++) { int o = smp * 27 + 1 + (1 * 3 + 2) * 3; double v = f(new V3(outp[o], outp[o + 1], outp[o + 2])); if (v > bv) { bv = v; best = smp; } }
                picks.Add((scen, best));
            }
            // Also sample the strongest delayed pulse, which need not coincide with a node extremum.
            var jump = meta.GetProperty("scenarios").EnumerateArray().First(e => e.GetProperty("name").GetString() == "jump");
            int stride = meta.GetProperty("outEvery").GetInt32();
            int peak = Enumerable.Range(jump.GetProperty("startStep").GetInt32() / stride, jump.GetProperty("steps").GetInt32() / stride)
                .OrderByDescending(i => Math.Abs(ripple[4*i + 3])).First();
            picks.Add(("root", peak));
            foreach (var (name, smp) in picks)
            {
                var st = new TissueWarp.SideState[2];
                for (int si = 0; si < 2; si++)
                {
                    int s = si == 0 ? -1 : 1;
                    V3 U(int node) { int o = smp * 27 + 1 + (si * 3 + node) * 3; return new V3(outp[o], outp[o + 1], outp[o + 2]) + sim.NodeOff(s, node); }
                    st[si] = new TissueWarp.SideState { s = s, c = sim.RestLocal(s), a = U(0), b = U(1), f = U(2),
                        early = ripple[4*smp + 2*si], late = ripple[4*smp + 2*si + 1] };
                    w.VolumeCorrection(si, st[si].a, st[si].b, st[si].f, out st[si].k, out st[si].w);
                }
                int nV = md.pos.Length;
                int rootCount = 0;
                double rootMotion = 0;
                var baseline = (TissueWarp.SideState[])st.Clone();
                for (int si = 0; si < 2; si++) baseline[si].early = baseline[si].late = 0;
                var pos = new double[3 * nV]; var nrm = new double[3 * nV];
                for (int v = 0; v < nV; v++)
                {
                    V3 p = md.pos[v], n = md.nrm[v], t = new V3(1, 0, 0);
                    w.DeformVertex(ref p, ref n, ref t, st[0], st[1], md.m0[v], md.g0[v], md.m1[v], md.g1[v]);
                    V3 r = md.pos[v] - st[1].c;
                    if (name == "root" && Math.Abs(r.x) < 0.025 && Math.Abs(r.y - 0.130) < 0.010 && Math.Abs(r.z) < 0.020)
                    {
                        V3 q = md.pos[v], normal = md.nrm[v], tangent = new V3(1, 0, 0);
                        w.DeformVertex(ref q, ref normal, ref tangent, baseline[0], baseline[1], md.m0[v], md.g0[v], md.m1[v], md.g1[v]);
                        rootMotion += (p - q).Length;
                        rootCount++;
                    }
                    pos[3 * v] = p.x; pos[3 * v + 1] = p.y; pos[3 * v + 2] = p.z; nrm[3 * v] = n.x; nrm[3 * v + 1] = n.y; nrm[3 * v + 2] = n.z;
                }
                if (name == "root")
                {
                    Console.WriteLine($"[root] {md.id}: {rootCount} vertices, mean ripple {1000*rootMotion/rootCount:F2} mm");
                    if (rootCount == 0 || !(rootMotion/rootCount > 0.5*Math.Abs(st[1].late)))
                        throw new Exception("Upper attachment lost the delayed pulse");
                }
                states.Add(new
                {
                    model = md.id, cfg, name, t = smp / 1000.0,
                    uRipple = new[] { st[0].early, st[0].late, st[1].early, st[1].late },
                    uL = new[] { st[0].a, st[0].b, st[0].f }.SelectMany(Arr), uR = new[] { st[1].a, st[1].b, st[1].f }.SelectMany(Arr),
                    uVK0 = new[] { st[0].k.x, st[0].k.y, st[0].k.z, st[0].w }, uVK1 = new[] { st[1].k.x, st[1].k.y, st[1].k.z, st[1].w },
                    uC0 = Arr(st[0].c), uC1 = Arr(st[1].c), uE = Arr(w.E), uZF = w.Zf, uBS = TissueWarp.BaseSlide,
                    pos = pos.Select(x => Math.Round(x, 7)), nrm = nrm.Select(x => Math.Round(x, 6)),
                    // the inputs, in double: rest normals and mask gradients (index.html computes them in float)
                    inN = md.nrm.SelectMany(Arr).Select(x => Math.Round(x, 9)), inG0 = md.g0.SelectMany(Arr).Select(x => Math.Round(x, 7)), inG1 = md.g1.SelectMany(Arr).Select(x => Math.Round(x, 7))
                });
            }
        }
        string outPath = Path.Combine(dir, "mesh_check.json");
        File.WriteAllText(outPath, JsonSerializer.Serialize(states));
        Console.WriteLine($"[mesh] {states.Count} states of {string.Join(", ", models.Select(m => $"{m.id} ({m.pos.Length} vertices)"))} → {outPath}");
    }

    static double[] ReadF64(string path)
    {
        var bytes = File.ReadAllBytes(path);
        var a = new double[bytes.Length / 8];
        Buffer.BlockCopy(bytes, 0, a, 0, bytes.Length);
        return a;
    }
}
