// Batch-mode verification inside Unity (run by tools/unity_verify.ps1), with index.html's two body models:
//   1. the deformation shader and the compute shaders compile
//   2. GPU (HLSL, float) per-vertex deformation vs TissueWarp.DeformVertex (C#, double): random points with the
//      rest-shape masks, and every vertex of both meshes with their own masks over the large recorded motions
//   3. the material path (JiggleTissueDeformEx: object → simulation transforms, mask gradients as covectors,
//      JiggleTissueRenderer's matrices) with a turned, scaled torso frame and a scaled body, vs C#
//   4. GPU volume correction (JiggleTissueRenderer's compute path) vs TissueWarp.VolumeCorrection
//   5. back faces seen from three views over all recorded motions (folds of the deformed skin), for information
//   6. timings of the C# parts under the editor's Mono
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Text;
using System.Text.RegularExpressions;
using JiggleTissue;
using UnityEditor;
using UnityEditor.Compilation;
using UnityEngine;
using UnityEngine.Rendering;
using Debug = UnityEngine.Debug;

public static class JiggleTissueVerify
{
    static readonly StringBuilder log = new StringBuilder();
    static void Log(string s) { log.AppendLine(s); Debug.Log("[JT] " + s); }

    [Serializable] class Meta { public string model; public ShapeB shape; public int[] vol; public AB ANCH_ADJ; public int nOut; public Scen[] scenarios; }
    [Serializable] class ShapeB { public double[] E, rP, rN; public double wallZ, frontZ, vol; }
    [Serializable] class AB { public double[] n0, n1, n2; }
    [Serializable] class Scen { public string name; public int startStep, steps; }

    static string Arg(string name)
    {
        var a = Environment.GetCommandLineArgs();
        int i = Array.IndexOf(a, name);
        return i >= 0 && i + 1 < a.Length ? a[i + 1] : null;
    }

    public static void Run()
    {
        int code = 0;
        string outDir = Arg("-jtOut") ?? "jt_out";
        try
        {
            Directory.CreateDirectory(outDir);
            string refDir = Arg("-jtRef");
            var models = LoadModels(Arg("-jtHtml") ?? Path.Combine(refDir, "..", "..", "index.html"));
            Log($"Unity {Application.unityVersion}, graphics {SystemInfo.graphicsDeviceType} ({SystemInfo.graphicsDeviceName}), compute {SystemInfo.supportsComputeShaders}, code optimization {CompilationPipeline.codeOptimization}; models {string.Join(", ", models.Select(m => $"{m.id} ({m.pos.Length} vertices)"))}");
            var cfgs = new[] { "default", "variant" };
            var data = cfgs.ToDictionary(c => c, c => Load(refDir, c));
            if (!GpuDeform(data["variant"])) code = 1;
            foreach (var c in cfgs)
            {
                var md = models.First(m => m.id == data[c].meta.model);
                if (!GpuMesh(data[c], md)) code = 1;
                if (!MaterialPath(data[c], md)) code = 1;
                if (!GpuVolume(data[c])) code = 1;
            }
            foreach (var c in cfgs) VisibleFolds(data[c], models.First(m => m.id == data[c].meta.model));
            if (!ShaderMessages()) code = 1;
            Timing(models[0]);
        }
        catch (Exception e) { Log("EXCEPTION " + e); code = 1; }
        Log(code == 0 ? "RESULT PASS" : "RESULT FAIL");
        File.WriteAllText(Path.Combine(outDir, "verify.txt"), log.ToString());
        EditorApplication.Exit(code);
    }

    // ---------- recorded data ----------
    class Data { public Meta meta; public double[] outp; }

    static Data Load(string dir, string cfg)
    {
        var d = new Data { meta = JsonUtility.FromJson<Meta>(File.ReadAllText(Path.Combine(dir, cfg + ".json"))) };
        var bytes = File.ReadAllBytes(Path.Combine(dir, cfg + ".output.bin"));
        d.outp = new double[bytes.Length / 8];
        Buffer.BlockCopy(bytes, 0, d.outp, 0, bytes.Length);
        return d;
    }

    static V3 V(double[] a) => new V3(a[0], a[1], a[2]);

    static void Configure(TissueSim sim, Data d)
    {
        var s = d.meta.shape;
        sim.Shape = TissueShape.FromModel(s.E, s.rP, s.rN, s.wallZ, s.frontZ, s.vol, d.meta.vol);
        sim.Adj.n0 = V(d.meta.ANCH_ADJ.n0); sim.Adj.n1 = V(d.meta.ANCH_ADJ.n1); sim.Adj.n2 = V(d.meta.ANCH_ADJ.n2);
    }

    // put the recorded node displacements of output sample smp into the simulation
    static void SetPose(TissueSim sim, Data d, int smp)
    {
        for (int si = 0; si < 2; si++)
            for (int i = 0; i < 3; i++)
            {
                int o = smp * 27 + 1 + (si * 3 + i) * 3;
                sim.B[si].n[i].u = smp < 0 ? V3.Zero : new V3(d.outp[o], d.outp[o + 1], d.outp[o + 2]);
            }
    }

    static int SampleOf(Data d, string scen, Func<double, double, double, double> score, bool max = true)
    {
        var s = d.meta.scenarios.First(x => x.name == scen);
        int a = s.startStep / 2, b = (s.startStep + s.steps) / 2;
        int best = a; double bv = double.NegativeInfinity;
        for (int smp = a + 200; smp < b; smp++)
        {
            int o = smp * 27 + 1 + (1 * 3 + 2) * 3;   // side 1, front node
            double v = score(d.outp[o], d.outp[o + 1], d.outp[o + 2]) * (max ? 1 : -1);
            if (v > bv) { bv = v; best = smp; }
        }
        return best;
    }

    static TissueWarp.SideState[] States(TissueSim sim, TissueWarp w)
    {
        var st = new TissueWarp.SideState[2];
        for (int si = 0; si < 2; si++)
        {
            int s = si == 0 ? -1 : 1;
            st[si] = new TissueWarp.SideState { s = s, c = sim.RestLocal(s), a = sim.Displacement(si, 0), b = sim.Displacement(si, 1), f = sim.Displacement(si, 2),
                    early = sim.B[si].early, late = sim.B[si].late };
            w.VolumeCorrection(si, st[si].a, st[si].b, st[si].f, out st[si].k, out st[si].w);
        }
        return st;
    }

    static Vector4 V4(V3 v, double w = 0) => new Vector4((float)v.x, (float)v.y, (float)v.z, (float)w);
    static V3 D(Vector3 v) => new V3(v.x, v.y, v.z);
    static Vector3 F(V3 v) => new Vector3((float)v.x, (float)v.y, (float)v.z);

    // det of the blended position map's Jacobian (C#, central differences) over the product of its column lengths
    static double NormalizedDet(TissueWarp w, V3 x, TissueWarp.SideState[] st, double expand, double blend)
    {
        const double h = 1e-6;
        V3 P(V3 q) { V3 n = new V3(0, 0, 1), t = new V3(1, 0, 0); w.DeformVertex(ref q, ref n, ref t, 1, st[0], st[1], expand, blend); return q; }
        V3 c0 = (P(x + new V3(h, 0, 0)) - P(x - new V3(h, 0, 0))) * (0.5 / h);
        V3 c1 = (P(x + new V3(0, h, 0)) - P(x - new V3(0, h, 0))) * (0.5 / h);
        V3 c2 = (P(x + new V3(0, 0, h)) - P(x - new V3(0, 0, h))) * (0.5 / h);
        V3 x12 = new V3(c1.y * c2.z - c1.z * c2.y, c1.z * c2.x - c1.x * c2.z, c1.x * c2.y - c1.y * c2.x);
        return Math.Abs(V3.Dot(c0, x12)) / (c0.Length * c1.Length * c2.Length);
    }

    static double Pct(List<double> v, double p) { if (v.Count == 0) return 0; var a = v.OrderBy(x => x).ToArray(); return a[Math.Min(a.Length - 1, (int)(p * a.Length))]; }

    static double Ang(V3 a, V3 b)
    {
        double la = a.Length, lb = b.Length;
        return Math.Acos(Math.Min(1, Math.Max(-1, V3.Dot(a, b) / (la * lb)))) * 180 / Math.PI;
    }

    // ---------- index.html's body models (decodeMesh), simulation coordinates ----------
    sealed class Model
    {
        public string id;
        public V3[] pos, nrm, g0, g1; public double[] m0, m1; public int[] tri;
    }

    [Serializable] class MetaJ { public int nV, nT; public double[] lo, sc; }

    static List<Model> LoadModels(string htmlPath)
    {
        string html = File.ReadAllText(htmlPath);
        var re = new Regex(@"MODELS\.push\(\{ id: ""([^""]*)"", label: ""[^""]*"", name: ""[^""]*"", meta: (\{[^}]*\}),\s*shape: \{[^}]*\},\s*vol: \[[^\]]*\],\s*b64: '([A-Za-z0-9+/=]*)' \}\);");
        var list = new List<Model>();
        foreach (Match m in re.Matches(html))
        {
            var meta = JsonUtility.FromJson<MetaJ>(m.Groups[2].Value);
            byte[] bin = Convert.FromBase64String(m.Groups[3].Value);
            int nV = meta.nV, nT = meta.nT, maskAt = 6 * nV, idxAt = 11 * nV + (11 * nV) % 2;
            var md = new Model { id = m.Groups[1].Value, pos = new V3[nV], nrm = new V3[nV], g0 = new V3[nV], g1 = new V3[nV], m0 = new double[nV], m1 = new double[nV], tri = new int[3 * nT] };
            for (int v = 0; v < nV; v++)
            {
                md.pos[v] = new V3((float)(meta.lo[0] + BitConverter.ToUInt16(bin, 6 * v) * meta.sc[0]), (float)(meta.lo[1] + BitConverter.ToUInt16(bin, 6 * v + 2) * meta.sc[1]),
                                   (float)(meta.lo[2] + BitConverter.ToUInt16(bin, 6 * v + 4) * meta.sc[2]));
                md.m0[v] = bin[maskAt + 4 * v] / 255.0; md.m1[v] = bin[maskAt + 4 * v + 1] / 255.0;
            }
            for (int i = 0; i < 3 * nT; i++) md.tri[i] = BitConverter.ToUInt16(bin, idxAt + 2 * i);
            var wsum = new double[nV];
            for (int t = 0; t < nT; t++)
            {
                int a = md.tri[3 * t], b = md.tri[3 * t + 1], c = md.tri[3 * t + 2];
                V3 e1 = md.pos[b] - md.pos[a], e2 = md.pos[c] - md.pos[a], N = Cross(e1, e2);
                double A2 = V3.Dot(N, N);
                if (A2 < 1e-20) continue;
                double area = Math.Sqrt(A2) / 2;
                V3 k2 = Cross(e2, N), k1 = Cross(N, e1);
                V3 ga = (k2 * (md.m0[b] - md.m0[a]) + k1 * (md.m0[c] - md.m0[a])) * (1 / A2);
                V3 gb = (k2 * (md.m1[b] - md.m1[a]) + k1 * (md.m1[c] - md.m1[a])) * (1 / A2);
                foreach (int v in new[] { a, b, c }) { md.nrm[v] = md.nrm[v] + N; md.g0[v] = md.g0[v] + ga * area; md.g1[v] = md.g1[v] + gb * area; wsum[v] += area; }
            }
            for (int v = 0; v < nV; v++)
            {
                double l = md.nrm[v].Length; md.nrm[v] = md.nrm[v] * (1 / (l > 0 ? l : 1));
                double ww = wsum[v] > 0 ? wsum[v] : 1; md.g0[v] = md.g0[v] * (1 / ww); md.g1[v] = md.g1[v] * (1 / ww);
            }
            list.Add(md);
        }
        if (list.Count == 0) throw new Exception("no models in " + htmlPath);
        return list;
    }

    static V3 Cross(V3 a, V3 b) => new V3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
    static V3 Tangent(V3 n) { V3 t = Cross(n, Math.Abs(n.y) < 0.9 ? new V3(0, 1, 0) : new V3(1, 0, 0)); return t * (1 / t.Length); }

    /// <summary>A Unity mesh of a model: positions, normals, masks and gradients mapped by the linear map A (simulation →
    /// object) plus offset b; the winding follows det A (the importer's mirror swaps it).</summary>
    static Mesh ToMesh(Model md, Matrix4x4 A)
    {
        int n = md.pos.Length;
        Matrix4x4 invT = A.inverse.transpose;
        var v = new Vector3[n]; var nn = new Vector3[n]; var u2 = new List<Vector4>(n); var u3 = new List<Vector4>(n);
        for (int i = 0; i < n; i++)
        {
            v[i] = A.MultiplyPoint3x4(F(md.pos[i]));
            nn[i] = invT.MultiplyVector(F(md.nrm[i])).normalized;
            var a = invT.MultiplyVector(F(md.g0[i])); var b = invT.MultiplyVector(F(md.g1[i]));
            u2.Add(new Vector4(a.x, a.y, a.z, (float)md.m0[i])); u3.Add(new Vector4(b.x, b.y, b.z, (float)md.m1[i]));
        }
        var tri = (int[])md.tri.Clone();
        if (A.determinant < 0) for (int t = 0; t < tri.Length; t += 3) { int s = tri[t + 1]; tri[t + 1] = tri[t + 2]; tri[t + 2] = s; }
        var mesh = new Mesh { name = md.id, indexFormat = IndexFormat.UInt32 };
        mesh.vertices = v; mesh.normals = nn; mesh.SetUVs(2, u2); mesh.SetUVs(3, u3); mesh.triangles = tri;
        mesh.RecalculateBounds();
        return mesh;
    }

    // ---------- 2. GPU deformation vs C# ----------
    static bool GpuDeform(Data d)
    {
        var cs = AssetDatabase.LoadAssetAtPath<ComputeShader>("Assets/JiggleTissueTests/JiggleTissueTest.compute");
        int k = cs.FindKernel("Deform");
        var sim = new TissueSim(); Configure(sim, d);
        var w = new TissueWarp(); w.UpdateFrom(sim);
        const float expand = 0f, blend = 0.04f;
        var rnd = new System.Random(3);
        double maxP = 0, maxN = 0, maxT = 0, rmsP = 0; int moved = 0, flagMismatch = 0, nanCount = 0; string worstN = ""; var angN = new System.Collections.Generic.List<double>();
        double maxNIll = 0; int nIll = 0;
        foreach (int smp in new[] { SampleOf(d, "jump", (x, y, z) => y), SampleOf(d, "jump", (x, y, z) => y, false), SampleOf(d, "sway", (x, y, z) => Math.Abs(x)), SampleOf(d, "shake", (x, y, z) => z) })
        {
            SetPose(sim, d, smp);
            var st = States(sim, w);
            const int N = 6000;
            var inp = new Vector3[3 * N];
            for (int i = 0; i < N; i++)
            {
                var x = new Vector3((float)((rnd.NextDouble() * 2 - 1) * 0.25), (float)((rnd.NextDouble() * 2 - 1) * 0.2 - 0.02), (float)(w.E.z + (rnd.NextDouble() * 2 - 1) * 0.12));
                var n = new Vector3((float)rnd.NextDouble() - 0.5f, (float)rnd.NextDouble() - 0.5f, (float)rnd.NextDouble() - 0.5f).normalized;
                var t = Vector3.Cross(n, new Vector3(0.3f, 1, 0.2f)).normalized;
                inp[3 * i] = x; inp[3 * i + 1] = n; inp[3 * i + 2] = t;
            }
            var bin = new ComputeBuffer(3 * N, 12); bin.SetData(inp);
            var bout = new ComputeBuffer(3 * N, 16);
            cs.SetBuffer(k, "_In", bin); cs.SetBuffer(k, "_Out", bout); cs.SetInt("_Count", N);
            cs.SetVector("_E", V4(w.E, w.Zf)); cs.SetVector("_RP", V4(w.RP)); cs.SetVector("_RN", V4(w.RN));
            cs.SetVector("_Rot0", new Vector4((float)w.Rot.m0, (float)w.Rot.m1, (float)w.Rot.m2));
            cs.SetVector("_Rot1", new Vector4((float)w.Rot.m3, (float)w.Rot.m4, (float)w.Rot.m5));
            cs.SetVector("_Rot2", new Vector4((float)w.Rot.m6, (float)w.Rot.m7, (float)w.Rot.m8));
            for (int si = 0; si < 2; si++)
            {
                cs.SetVector("_C" + si, V4(st[si].c)); cs.SetVector("_A" + si, V4(st[si].a, st[si].early)); cs.SetVector("_B" + si, V4(st[si].b, st[si].late));
                cs.SetVector("_F" + si, V4(st[si].f)); cs.SetVector("_K" + si, V4(st[si].k, st[si].w));
            }
            cs.SetFloat("_Expand", expand); cs.SetFloat("_Blend", blend);
            cs.Dispatch(k, (N + 63) / 64, 1, 1);
            var res = new Vector4[3 * N]; bout.GetData(res);
            bin.Release(); bout.Release();
            for (int i = 0; i < N; i++)
            {
                V3 p = D(inp[3 * i]), n = D(inp[3 * i + 1]), t = D(inp[3 * i + 2]);
                V3 x0 = p;
                w.DeformVertex(ref p, ref n, ref t, 1, st[0], st[1], expand, blend);
                Vector4 gp = res[3 * i], gn = res[3 * i + 1], gt = res[3 * i + 2];
                if (float.IsNaN(gp.x) || float.IsNaN(gn.x) || float.IsNaN(gt.x)) { nanCount++; continue; }
                bool cpuMoved = (p - x0).Length > 0;
                if (cpuMoved != gp.w > 0.5f && (p - x0).Length > 1e-6) flagMismatch++;
                if (!cpuMoved) continue;
                moved++;
                double ep = (new V3(gp.x, gp.y, gp.z) - p).Length;
                maxP = Math.Max(maxP, ep); rmsP += ep * ep;
                double an = Ang(new V3(gn.x, gn.y, gn.z), n); angN.Add(an);
                // Where the blended map is nearly singular (the mask fade squeezes one direction), the normal is
                // not determined to float precision: the GPU's float forward differences (noise ~1e-4 in J) turn
                // it by up to ~1° there whatever the field. Those points get their own, looser limit.
                double nd = an > 0.2 ? NormalizedDet(w, x0, st, expand, blend) : 1;
                if (nd < 0.1) { nIll++; maxNIll = Math.Max(maxNIll, an); }
                else if (an > maxN)
                {
                    maxN = an;
                    var xl = x0 - st[x0.x < 0 ? 0 : 1].c;
                    worstN = $"sample {smp}, x ({x0.x:F4}, {x0.y:F4}, {x0.z:F4}), relative to the nearer side's wall reference ({xl.x:F4}, {xl.y:F4}, {xl.z:F4}), moved {(p - x0).Length * 1000:F1} mm";
                }
                maxT = Math.Max(maxT, Ang(new V3(gt.x, gt.y, gt.z), t));
            }
        }
        bool ok = maxP < 5e-5 && maxN < 0.5 && maxNIll < 2.0 && maxT < 1.0 && flagMismatch == 0 && nanCount == 0;
        Log($"[gpu deform] {moved} moved vertices: position max {maxP * 1000:F4} mm (rms {Math.Sqrt(rmsP / Math.Max(1, moved)) * 1000:F5} mm), normal max {maxN:F3}° (near-singular blend, det/(|c0||c1||c2|) < 0.1: {nIll} points, max {maxNIll:F3}°, limit 2°), tangent max {maxT:F3}°, mask mismatches {flagMismatch}, NaN {nanCount} → {(ok ? "PASS" : "FAIL")}\n    worst normal: {worstN}; normal error 99th / 99.9th percentile {Pct(angN, 0.99):F3}° / {Pct(angN, 0.999):F3}°, > 0.2°: {angN.Count(v => v > 0.2)}");
        return ok;
    }


    // ---------- 2b. GPU deformation of both meshes with their own masks over the large motions ----------
    static Vector4[] DispatchMasks(ComputeShader cs, TissueWarp w, TissueWarp.SideState[] st, ComputeBuffer bin, ComputeBuffer bm, ComputeBuffer bout, int N)
    {
        int k = cs.FindKernel("DeformMasks");
        cs.SetBuffer(k, "_In", bin); cs.SetBuffer(k, "_InM", bm); cs.SetBuffer(k, "_Out", bout); cs.SetInt("_Count", N);
        cs.SetVector("_E", V4(w.E, w.Zf)); cs.SetVector("_RP", V4(w.RP)); cs.SetVector("_RN", V4(w.RN));
        cs.SetVector("_Rot0", new Vector4((float)w.Rot.m0, (float)w.Rot.m1, (float)w.Rot.m2));
        cs.SetVector("_Rot1", new Vector4((float)w.Rot.m3, (float)w.Rot.m4, (float)w.Rot.m5));
        cs.SetVector("_Rot2", new Vector4((float)w.Rot.m6, (float)w.Rot.m7, (float)w.Rot.m8));
        for (int si = 0; si < 2; si++)
        {
            cs.SetVector("_C" + si, V4(st[si].c)); cs.SetVector("_A" + si, V4(st[si].a, st[si].early)); cs.SetVector("_B" + si, V4(st[si].b, st[si].late));
            cs.SetVector("_F" + si, V4(st[si].f)); cs.SetVector("_K" + si, V4(st[si].k, st[si].w));
        }
        cs.Dispatch(k, (N + 63) / 64, 1, 1);
        var res = new Vector4[3 * N]; bout.GetData(res);
        return res;
    }

    static bool GpuMesh(Data d, Model md)
    {
        var cs = AssetDatabase.LoadAssetAtPath<ComputeShader>("Assets/JiggleTissueTests/JiggleTissueTest.compute");
        var sim = new TissueSim(); Configure(sim, d); sim.Prepare();
        var w = new TissueWarp(); w.UpdateFrom(sim);
        int N = md.pos.Length;
        var inp = new Vector3[3 * N]; var im = new Vector4[2 * N];
        for (int i = 0; i < N; i++)
        {
            inp[3 * i] = F(md.pos[i]); inp[3 * i + 1] = F(md.nrm[i]); inp[3 * i + 2] = F(Tangent(md.nrm[i]));
            im[2 * i] = V4(md.g0[i], md.m0[i]); im[2 * i + 1] = V4(md.g1[i], md.m1[i]);
        }
        var bin = new ComputeBuffer(3 * N, 12); bin.SetData(inp);
        var bm = new ComputeBuffer(2 * N, 16); bm.SetData(im);
        var bout = new ComputeBuffer(3 * N, 16);
        int frames = 0, bad = 0, flagMismatch = 0, compared = 0; double maxP = 0, maxN = 0, maxT = 0; var angN = new List<double>(); string worstN = "";
        foreach (var sc in d.meta.scenarios)
        {
            if (sc.name != "jump" && sc.name != "sway" && sc.name != "bow" && sc.name != "shake") continue;
            for (int smp = sc.startStep / 2; smp < (sc.startStep + sc.steps) / 2; smp += 50)
            {
                SetPose(sim, d, smp);
                var st = States(sim, w);
                var res = DispatchMasks(cs, w, st, bin, bm, bout, N);
                frames++;
                for (int i = 0; i < N; i++)
                {
                    Vector4 gp = res[3 * i], gn = res[3 * i + 1], gt = res[3 * i + 2];
                    float nl = new Vector3(gn.x, gn.y, gn.z).magnitude;
                    if (float.IsNaN(gp.x + gp.y + gp.z + gn.x + gn.y + gn.z) || Math.Abs(nl - 1) > 1e-3) { bad++; continue; }
                    V3 p = md.pos[i], n = md.nrm[i], t = Tangent(n), x0 = p;
                    w.DeformVertex(ref p, ref n, ref t, st[0], st[1], md.m0[i], md.g0[i], md.m1[i], md.g1[i]);
                    bool cpuMoved = md.m0[i] > 0 || md.m1[i] > 0;
                    if (cpuMoved != gp.w > 0.5f) flagMismatch++;
                    if (!cpuMoved) continue;
                    compared++;
                    maxP = Math.Max(maxP, (new V3(gp.x, gp.y, gp.z) - p).Length);
                    double an = Ang(new V3(gn.x, gn.y, gn.z), n); angN.Add(an);
                    if (an > maxN) { maxN = an; worstN = $"{sc.name} t {smp / 1000.0:F2} s, vertex {i}, masks {md.m0[i]:F2} / {md.m1[i]:F2}, moved {(p - x0).Length * 1000:F1} mm"; }
                    maxT = Math.Max(maxT, Ang(new V3(gt.x, gt.y, gt.z), t));
                }
            }
        }
        bin.Release(); bm.Release(); bout.Release();
        // float forward differences in the Newton Jacobian: measured 99.9th percentile 0.13°, max 0.55° (D3D11)
        bool ok = bad == 0 && flagMismatch == 0 && maxP < 1e-5 && Pct(angN, 0.999) < 0.5 && maxN < 2 && maxT < 2;
        Log($"[gpu mesh {md.id}] {N} vertices × {frames} frames (jump, sway, bow, shake), {compared} moved: NaN / non-unit normal {bad}, mask mismatches {flagMismatch}; vs C# position max {maxP * 1000:F4} mm, normal 99th / 99.9th percentile {Pct(angN, 0.99):F3}° / {Pct(angN, 0.999):F3}°, max {maxN:F2}° ({angN.Count(a => a > 1)} > 1°), tangent max {maxT:F2}° → {(ok ? "PASS" : "FAIL")}\n    worst normal: {worstN}");
        return ok;
    }

    // ---------- 3. the material path: JiggleTissueRenderer + JiggleTissueDeformEx, turned and scaled frames ----------
    static bool MaterialPath(Data d, Model md)
    {
        var root = new GameObject("MaterialTest");
        root.transform.SetPositionAndRotation(new Vector3(0.3f, 1.2f, -0.4f), Quaternion.Euler(5, 30, -8));
        var frame = new GameObject("TorsoFrame"); frame.transform.SetParent(root.transform, false);
        frame.transform.localPosition = new Vector3(0.02f, 0.05f, 0.01f); frame.transform.localRotation = Quaternion.Euler(-12, 10, 4);
        var tissue = frame.AddComponent<JiggleTissueBehaviour>();
        var sim = tissue.Simulation; Configure(sim, d); sim.Prepare();
        var body = new GameObject("Body"); body.transform.SetParent(root.transform, false);
        body.transform.localPosition = new Vector3(-0.01f, 0.03f, 0.02f); body.transform.localRotation = Quaternion.Euler(3, -6, 2); body.transform.localScale = Vector3.one * 1.3f;
        var rend = root.AddComponent<JiggleTissueRenderer>();
        rend.tissue = tissue; rend.shapeScale = 0.85f; rend.volumeCompute = null; rend.cpuIterations = 5;   // CPU volume = the C# reference
        var mat = new Material(Shader.Find("Hidden/JiggleTissueVertexOut"));
        var mr = body.AddComponent<MeshRenderer>(); mr.sharedMaterial = mat;
        rend.renderers = new Renderer[] { mr };
        rend.Apply();
        // the rest mesh in the body's object space: simulation → world (the renderer's map) → object
        var fr = frame.transform;
        Matrix4x4 simToWorld = Matrix4x4.TRS(fr.position, fr.rotation, Vector3.one) * Matrix4x4.Scale(new Vector3(-rend.shapeScale, rend.shapeScale, rend.shapeScale));
        Matrix4x4 simToObj = body.transform.worldToLocalMatrix * simToWorld;
        var mesh = ToMesh(md, simToObj);
        int N = mesh.vertexCount;
        const int W = 256; int H = (N + W - 1) / W;
        var uv = new Vector2[N];
        for (int i = 0; i < N; i++) uv[i] = new Vector2(((i % W) + 0.5f) / W * 2 - 1, ((i / W) + 0.5f) / H * 2 - 1);
        mesh.uv = uv;
        mesh.SetIndices(Enumerable.Range(0, N).ToArray(), MeshTopology.Points, 0);
        body.AddComponent<MeshFilter>().sharedMesh = mesh;
        var rt = new RenderTexture(W, H, 0, RenderTextureFormat.ARGBFloat) { filterMode = FilterMode.Point };
        var read = new Texture2D(W, H, TextureFormat.RGBAFloat, false, true);
        var mpb = new MaterialPropertyBlock();
        var w = rend.Warp;
        double maxP = 0, maxN = 0; int frames = 0, missing = 0; var angN = new List<double>();
        foreach (var (scen, f) in new (string, Func<double, double, double, double>)[] { ("jump", (x, y, z) => y), ("jump", (x, y, z) => -y), ("sway", (x, y, z) => Math.Abs(x)), ("bow", (x, y, z) => z) })
        {
            int smp = SampleOf(d, scen, f);
            SetPose(sim, d, smp);
            rend.Apply();
            mr.GetPropertyBlock(mpb);
            var st = new TissueWarp.SideState[2];
            for (int si = 0; si < 2; si++)
            {
                int s = si == 0 ? -1 : 1;
                st[si] = new TissueWarp.SideState { s = s, c = sim.RestLocal(s), a = sim.Displacement(si, 0), b = sim.Displacement(si, 1), f = sim.Displacement(si, 2),
                    early = sim.B[si].early, late = sim.B[si].late };
                st[si].k = w.StretchAxis(si, st[si].a, st[si].f); st[si].w = rend.CpuVolumeScale(si);
            }
            Color[][] px = new Color[2][];
            for (int pass = 0; pass < 2; pass++)
            {
                mpb.SetFloat("_OutNormal", pass);
                var cb = new CommandBuffer();
                cb.SetRenderTarget(rt); cb.ClearRenderTarget(false, true, new Color(0, 0, 0, 0));
                cb.DrawMesh(mesh, body.transform.localToWorldMatrix, mat, 0, 0, mpb);
                Graphics.ExecuteCommandBuffer(cb); cb.Release();
                px[pass] = ReadFloat(rt, read);
            }
            frames++;
            var gotP = new Vector3[N]; var gotN = new Vector3[N]; var seen = new bool[N];
            for (int k = 0; k < px[0].Length; k++)
            {
                int i = Mathf.RoundToInt(px[0][k].a) - 1;
                if (i < 0 || i >= N) continue;
                gotP[i] = new Vector3(px[0][k].r, px[0][k].g, px[0][k].b); seen[i] = true;
            }
            for (int k = 0; k < px[1].Length; k++)
            {
                int i = Mathf.RoundToInt(px[1][k].a) - 1;
                if (i >= 0 && i < N) gotN[i] = new Vector3(px[1][k].r, px[1][k].g, px[1][k].b);
            }
            for (int i = 0; i < N; i++)
            {
                if (!seen[i]) { missing++; continue; }
                V3 p = md.pos[i], n = md.nrm[i], t = Tangent(n);
                w.DeformVertex(ref p, ref n, ref t, st[0], st[1], md.m0[i], md.g0[i], md.m1[i], md.g1[i]);
                Vector3 wp = simToWorld.MultiplyPoint3x4(F(p));
                Vector3 wn = simToWorld.inverse.transpose.MultiplyVector(F(n)).normalized;
                maxP = Math.Max(maxP, (gotP[i] - wp).magnitude);
                if (md.m0[i] > 0 || md.m1[i] > 0) { double an = Vector3.Angle(gotN[i], wn); angN.Add(an); maxN = Math.Max(maxN, an); }
            }
        }
        UnityEngine.Object.DestroyImmediate(root); rt.Release();
        bool ok = missing == 0 && maxP < 1e-5 && Pct(angN, 0.999) < 0.5 && maxN < 2;
        Log($"[material path {md.id}] torso frame turned and moved, shape scale 0.85, body scaled 1.3 and turned; {N} vertices × {frames} moments: GPU (JiggleTissueDeformEx) vs C# world position max {maxP * 1000:F4} mm, normal 99.9th percentile {Pct(angN, 0.999):F3}°, max {maxN:F2}°, vertices not written {missing} → {(ok ? "PASS" : "FAIL")}");
        return ok;
    }

    // ---------- 3. GPU volume (JiggleTissueRenderer) vs C# ----------
    static bool GpuVolume(Data d)
    {
        var go = new GameObject("VolumeTest");
        var tissue = go.AddComponent<JiggleTissueBehaviour>();
        var rend = go.AddComponent<JiggleTissueRenderer>();
        rend.tissue = tissue; rend.renderers = new Renderer[0];
        rend.volumeCompute = AssetDatabase.LoadAssetAtPath<ComputeShader>("Assets/JiggleTissue/Shaders/JiggleTissueVolume.compute");
        var sim = tissue.Simulation; Configure(sim, d);
        var w = new TissueWarp(); w.UpdateFrom(sim);
        var cpu = new TissueWarp { VolumeIterations = 3 }; cpu.UpdateFrom(sim);
        double maxE = 0, maxCpu = 0, wMin = 9, wMax = 0; int n = 0;
        var tex = new Texture2D(2, 1, TextureFormat.RFloat, false, true);
        for (int smp = 0; smp < d.meta.nOut; smp += 397)
        {
            SetPose(sim, d, smp);
            rend.Apply();
            var rt = (RenderTexture)rend.VolumeTexture;
            var prev = RenderTexture.active; RenderTexture.active = rt;
            tex.ReadPixels(new Rect(0, 0, 2, 1), 0, 0); tex.Apply();
            RenderTexture.active = prev;
            for (int si = 0; si < 2; si++)
            {
                w.VolumeCorrection(si, sim.Displacement(si, 0), sim.Displacement(si, 1), sim.Displacement(si, 2), out _, out double wr);
                cpu.VolumeCorrection(si, sim.Displacement(si, 0), sim.Displacement(si, 1), sim.Displacement(si, 2), out _, out double wc);
                double g = tex.GetPixel(si, 0).r;
                maxE = Math.Max(maxE, Math.Abs(g - wr)); maxCpu = Math.Max(maxCpu, Math.Abs(wc - wr));
                wMin = Math.Min(wMin, wr); wMax = Math.Max(wMax, wr); n++;
            }
        }
        UnityEngine.Object.DestroyImmediate(go);
        bool ok = maxE < 1e-4;
        Log($"[gpu volume {d.meta.model}] {n} side-frames, {w.QuadCount} points, w {wMin:F3}–{wMax:F3}: GPU (float) vs C# reference max |Δw| {maxE:E1}; CPU fallback (3 steps) max |Δw| {maxCpu:F4} → {(ok ? "PASS" : "FAIL")}");
        return ok;
    }

    static Color[] ReadFloat(RenderTexture rt, Texture2D tex)
    {
        var prev = RenderTexture.active; RenderTexture.active = rt;
        tex.ReadPixels(new Rect(0, 0, rt.width, rt.height), 0, 0); tex.Apply();
        RenderTexture.active = prev;
        return tex.GetPixels();
    }


    // ---------- 5. folds: back faces seen from three views, every 20 ms of all motions (for information) ----------
    static void VisibleFolds(Data d, Model md)
    {
        var root = new GameObject("FoldTest");
        var frame = new GameObject("TorsoFrame"); frame.transform.SetParent(root.transform, false);
        var tissue = frame.AddComponent<JiggleTissueBehaviour>();
        var sim = tissue.Simulation; Configure(sim, d); sim.Prepare();
        // the demo's mesh: the simulation model mirrored to Unity's x
        var mesh = ToMesh(md, Matrix4x4.Scale(new Vector3(-1, 1, 1)));
        var mat = new Material(Shader.Find("Hidden/JiggleTissueDistance"));
        var body = new GameObject("Body"); body.transform.SetParent(root.transform, false);
        body.AddComponent<MeshFilter>().sharedMesh = mesh;
        var mr = body.AddComponent<MeshRenderer>(); mr.sharedMaterial = mat;
        var rend = root.AddComponent<JiggleTissueRenderer>();
        rend.tissue = tissue; rend.renderers = new Renderer[] { mr };
        rend.volumeCompute = AssetDatabase.LoadAssetAtPath<ComputeShader>("Assets/JiggleTissue/Shaders/JiggleTissueVolume.compute");
        var camGo = new GameObject("Cam"); var cam = camGo.AddComponent<Camera>();
        cam.clearFlags = CameraClearFlags.SolidColor; cam.backgroundColor = new Color(0, 0, 0, 0);
        cam.fieldOfView = 30; cam.nearClipPlane = 0.05f; cam.allowMSAA = false;
        const int S = 256;
        var rt = new RenderTexture(S, S, 24, RenderTextureFormat.ARGBFloat); cam.targetTexture = rt;
        var read = new Texture2D(S, S, TextureFormat.RGBAFloat, false, true);
        var target = new Vector3(0, 0.0f, 0.06f);
        var views = new (string name, float yaw, float pitch)[] { ("diagonal", 0.6f, 0.1f), ("side", Mathf.PI / 2, 0.1f), ("below", 0.4f, -0.5f) };
        int frames = 0, framesWith = 0, worst = 0; string worstAt = "";
        var perScen = new Dictionary<string, int>();
        foreach (var sc in d.meta.scenarios)
        {
            for (int smp = sc.startStep / 2; smp < (sc.startStep + sc.steps) / 2; smp += 20)
            {
                SetPose(sim, d, smp);
                rend.Apply();
                frames++; int inFrame = 0;
                foreach (var v in views)
                {
                    var dir = new Vector3(-Mathf.Sin(v.yaw) * Mathf.Cos(v.pitch), Mathf.Sin(v.pitch), Mathf.Cos(v.yaw) * Mathf.Cos(v.pitch));
                    camGo.transform.position = target + dir * 1.1f; camGo.transform.LookAt(target);
                    cam.Render();
                    var px = ReadFloat(rt, read);
                    int back = px.Count(c => c.a > 0 && c.r > 0.85f && c.g < 0.2f);
                    inFrame += back;
                    if (back > worst) { worst = back; worstAt = $"{sc.name} t {smp / 1000.0:F2} s, {v.name}"; }
                }
                if (inFrame > 0) framesWith++;
                perScen[sc.name] = Math.Max(perScen.TryGetValue(sc.name, out var c0) ? c0 : 0, inFrame);
            }
        }
        UnityEngine.Object.DestroyImmediate(root); UnityEngine.Object.DestroyImmediate(camGo); rt.Release();
        Log($"[folds {md.id}] {frames} frames (all motions, every 20 ms) × 3 views (diagonal, side, from below) of 256²: back faces seen in {framesWith} frames, worst {worst} pixels" + (worst > 0 ? $" ({worstAt})" : "") +
            $"; per motion (most pixels in a frame): {string.Join(", ", perScen.Select(kv => $"{kv.Key} {kv.Value}"))}. The same as index.html (identical deformation), for information");
    }

    // ---------- 1. shader messages (after rendering, so the used variants are compiled) ----------
    static bool ShaderMessages()
    {
        bool ok = true;
        var sh = Shader.Find("JiggleTissue/Standard");
        if (!sh) { Log("[shader] JiggleTissue/Standard not found → FAIL"); return false; }
        var msgs = ShaderUtil.GetShaderMessages(sh);
        int err = msgs.Count(m => m.severity == UnityEditor.Rendering.ShaderCompilerMessageSeverity.Error);
        foreach (var m in msgs) Log($"    shader {m.severity}: {m.message} ({m.file}:{m.line})");
        ok &= err == 0 && !ShaderUtil.ShaderHasError(sh);
        foreach (var name in new[] { "Hidden/JiggleTissueDistance", "Hidden/JiggleTissueVertexOut" })
        {
            var ts = Shader.Find(name);
            if (!ts || ShaderUtil.ShaderHasError(ts)) { Log($"[shader] {name} missing or has errors"); ok = false; }
        }
        foreach (var path in new[] { "Assets/JiggleTissue/Shaders/JiggleTissueVolume.compute", "Assets/JiggleTissueTests/JiggleTissueTest.compute" })
        {
            var cs = AssetDatabase.LoadAssetAtPath<ComputeShader>(path);
            var cm = ShaderUtil.GetComputeShaderMessages(cs);
            foreach (var m in cm) Log($"    compute {m.severity}: {m.message} ({m.file}:{m.line})");
            ok &= !cm.Any(m => m.severity == UnityEditor.Rendering.ShaderCompilerMessageSeverity.Error);
        }
        Log($"[shader] JiggleTissue/Standard: {msgs.Length} messages, {err} errors; compute shaders checked → {(ok ? "PASS" : "FAIL")}");
        return ok;
    }


    // ---------- 6. timings under the editor's Mono ----------
    static void Timing(Model md)
    {
        var sim = new TissueSim();
        var R = M3.Rot(0.1, 0.05, 0.02);
        for (int i = 0; i < 20000; i++) sim.Step(new V3(0, 0.01 * Math.Sin(i * 0.01), 0), R, TissueSim.DefaultDt);
        var sw = Stopwatch.StartNew(); const int n = 100000;
        for (int i = 0; i < n; i++) sim.Step(new V3(0, 0.01 * Math.Sin(i * 0.01), 0), R, TissueSim.DefaultDt);
        double us = sw.Elapsed.TotalMilliseconds * 1000 / n;
        var w5 = new TissueWarp(); w5.UpdateFrom(sim);
        var w3 = new TissueWarp { VolumeIterations = 3 }; w3.UpdateFrom(sim);
        V3 a = new V3(0.01, 0.02, 0), b = new V3(0.02, -0.03, 0.01), f = new V3(0.03, -0.05, 0.01);
        w5.VolumeCorrection(1, a, b, f, out _, out _); w3.VolumeCorrection(1, a, b, f, out _, out _);
        sw.Restart(); for (int i = 0; i < 20; i++) w5.VolumeCorrection(1, a, b, f, out _, out _);
        double t5 = sw.Elapsed.TotalMilliseconds / 20;
        sw.Restart(); for (int i = 0; i < 50; i++) w3.VolumeCorrection(1, a, b, f, out _, out _);
        double t3 = sw.Elapsed.TotalMilliseconds / 50;
        Log($"[timing, editor Mono] physics {us:F2} µs per substep → {us * 2000 / 60:F0} µs per 60 fps frame at 2000 Hz, {us * 1000 / 60:F0} µs at 1000 Hz; " +
            $"CPU volume correction per side ({w5.QuadCount} points of the default shape's ellipsoid): 5 steps {t5:F3} ms, 3 steps {t3:F3} ms");
    }
}
