// Compares the C# port (TissueSim.cs) against the reference recorded from index.html by record_reference.mjs.
//
//  1. exact    the recorded torso pose of every 1/2000 s step, same step: checks the port itself.
//  2. frames   what Unity sees: the torso pose only at 60 fps, interpolated (lerp / slerp) per substep, at
//              several substep rates: shows the error of pose sampling and of larger steps.
//
// usage: dotnet run -c Release --project tools/compare [refDir]
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Text.Json;
using JiggleTissue;

static class Program
{
    const int IN_STRIDE = 12, OUT_STRIDE = 27;

    sealed class Ref
    {
        public string name; public double dt; public int steps, outEvery, nOut;
        public double[] inp, outp, ripple;
        public List<(string name, int start, int steps)> scen = new();
        public JsonElement meta;
    }

    static int Main(string[] args)
    {
        string dir = args.Length > 0 ? args[0] : Path.Combine(AppContext.BaseDirectory, "..", "..", "..", "..", "out");
        dir = Path.GetFullPath(dir);
        bool ok = true;
        // compare <dir> [mesh | deepbow | warp]: no mode runs everything (physics, warp, deform, masks, deep bow, bench)
        if (args.Length > 1 && args[1] == "mesh") { MeshCheck.Write(dir); return 0; }
        if (args.Length > 1 && args[1] == "deepbow") return WarpTests.DeepBow() ? 0 : 1;
        if (args.Length > 1 && args[1] == "warp") { bool w = WarpTests.Run(dir) & WarpTests.DeformTest(dir) & WarpTests.MaskTest(dir) & WarpTests.DeepBow(); WarpTests.Mesh(dir); return w ? 0 : 1; }
        foreach (var cfg in new[] { "default", "variant" })
        {
            var r = Load(dir, cfg);
            Console.WriteLine($"=== {cfg}  ({r.steps * r.dt:F0} s, {r.scen.Count} scenarios) ===");
            ok &= Exact(r);
            Frames(r, 60, new[] { 2000.0, 1000, 500, 240 });
            Console.WriteLine();
        }
        ok &= MirrorCheck();
        ok &= WarpTests.Run(dir);
        ok &= WarpTests.DeformTest(dir);
        ok &= WarpTests.MaskTest(dir);
        ok &= WarpTests.DeepBow();
        Bench();
        return ok ? 0 : 1;
    }

    static Ref Load(string dir, string cfg)
    {
        var meta = JsonDocument.Parse(File.ReadAllText(Path.Combine(dir, cfg + ".json"))).RootElement;
        var r = new Ref
        {
            name = cfg, meta = meta, dt = meta.GetProperty("dt").GetDouble(), steps = meta.GetProperty("totalSteps").GetInt32(),
            outEvery = meta.GetProperty("outEvery").GetInt32(), nOut = meta.GetProperty("nOut").GetInt32(),
            ripple = ReadF64(Path.Combine(dir, cfg + ".ripple.bin")),
            inp = ReadF64(Path.Combine(dir, cfg + ".input.bin")), outp = ReadF64(Path.Combine(dir, cfg + ".output.bin"))
        };
        foreach (var s in meta.GetProperty("scenarios").EnumerateArray())
            r.scen.Add((s.GetProperty("name").GetString(), s.GetProperty("startStep").GetInt32(), s.GetProperty("steps").GetInt32()));
        return r;
    }

    static double[] ReadF64(string path)
    {
        var bytes = File.ReadAllBytes(path);
        var a = new double[bytes.Length / 8];
        Buffer.BlockCopy(bytes, 0, a, 0, bytes.Length);
        return a;
    }

    static TissueSim MakeSim(Ref r)
    {
        var sim = new TissueSim { Shape = WarpTests.ShapeOf(r.meta) };
        var P = r.meta.GetProperty("P");
        sim.P.f = P.GetProperty("f").GetDouble(); sim.P.zeta = P.GetProperty("zeta").GetDouble();
        sim.P.linkAx = P.GetProperty("linkAx").GetDouble();
        sim.P.ligUp = P.GetProperty("ligUp").GetDouble(); sim.P.ligSep = P.GetProperty("ligSep").GetDouble(); sim.P.ligImf = P.GetProperty("ligImf").GetDouble();
        var A = r.meta.GetProperty("ANCH_ADJ");
        V3 V(string k) { var e = A.GetProperty(k); return new V3(e[0].GetDouble(), e[1].GetDouble(), e[2].GetDouble()); }
        sim.Adj.up = V("up"); sim.Adj.sep = V("sep"); sim.Adj.imf = V("imf"); sim.Adj.n0 = V("n0"); sim.Adj.n1 = V("n1"); sim.Adj.n2 = V("n2");
        return sim;
    }

    static (V3 p, M3 R) Pose(Ref r, int k)
    {
        int o = k * IN_STRIDE; var a = r.inp;
        return (new V3(a[o], a[o + 1], a[o + 2]), new M3(a[o + 3], a[o + 4], a[o + 5], a[o + 6], a[o + 7], a[o + 8], a[o + 9], a[o + 10], a[o + 11]));
    }

    static V3 RefU(Ref r, int sample, int side, int node)
    {
        int o = sample * OUT_STRIDE + 1 + (side * 3 + node) * 3;
        return new V3(r.outp[o], r.outp[o + 1], r.outp[o + 2]);
    }

    // ---------- 1. exact replay ----------
    static bool Exact(Ref r)
    {
        var sim = MakeSim(r);
        var maxU = new Dictionary<string, double>(); var maxT = new Dictionary<string, double>();
        int si = 0; double worstU = 0, worstT = 0;
        var sw = Stopwatch.StartNew();
        for (int k = 0; k < r.steps; k++)
        {
            while (si + 1 < r.scen.Count && k >= r.scen[si + 1].start) si++;
            var (p, R) = Pose(r, k);
            sim.Step(p, R, r.dt);
            if ((k + 1) % r.outEvery != 0) continue;
            int smp = (k + 1) / r.outEvery - 1;
            string sc = r.scen[si].name;
            double eu = 0, et = 0;
            for (int s = 0; s < 2; s++)
            {
                int j = 4 * smp + 2 * s;
                if (!(Math.Abs(sim.B[s].early - r.ripple[j]) < 1e-8 && Math.Abs(sim.B[s].late - r.ripple[j+1]) < 1e-8))
                    throw new Exception($"Ripple mismatch at {sc} sample {smp} side {s}");
                for (int i = 0; i < 3; i++) eu = Math.Max(eu, (sim.B[s].n[i].u - RefU(r, smp, s, i)).Length);
                for (int l = 0; l < 4; l++)
                {
                    double tr = r.outp[smp * OUT_STRIDE + 19 + s * 4 + l], tc = sim.B[s].lig[l].T;
                    et = Math.Max(et, Math.Abs(tc - tr) / Math.Max(1e-3, Math.Abs(tr)));
                }
            }
            maxU[sc] = Math.Max(maxU.GetValueOrDefault(sc), eu); maxT[sc] = Math.Max(maxT.GetValueOrDefault(sc), et);
            worstU = Math.Max(worstU, eu); worstT = Math.Max(worstT, et);
        }
        sw.Stop();
        bool pass = worstU < 1e-7 && worstT < 1e-6;
        Console.WriteLine($"[exact 2000 Hz]  max |Δu| {worstU:E2} m, max rel ΔT {worstT:E2}  → {(pass ? "PASS" : "FAIL")}   ({r.steps / sw.Elapsed.TotalSeconds / 1000:F0}k steps/s)");
        if (!pass) foreach (var sc in r.scen) Console.WriteLine($"    {sc.name,-7} |Δu| {maxU.GetValueOrDefault(sc.name):E2}  ΔT {maxT.GetValueOrDefault(sc.name):E2}");
        return pass;
    }

    // ---------- 2. 60 fps poses, interpolated per substep (FrameStepper, as in Unity) ----------
    // torso pose at time t from the 2000 Hz record (step k ends at (k+1)·dt)
    static (V3 p, Qd q) PoseAt(Ref r, double t)
    {
        double f = Math.Clamp(t / r.dt - 1, 0, r.steps - 1);
        int k = Math.Min((int)f, r.steps - 2); double u = f - k;
        var (p0, R0) = Pose(r, k); var (p1, R1) = Pose(r, k + 1);
        return (p0 + (p1 - p0) * u, Qd.Slerp(Qd.FromM3(R0), Qd.FromM3(R1), u));
    }

    static V3 RefUAt(Ref r, double t, int side, int node)
    {
        double hs = r.dt * r.outEvery;
        double f = Math.Clamp(t / hs - 1, 0, r.nOut - 1);
        int k = Math.Min((int)f, r.nOut - 2); double u = f - k;
        var a = RefU(r, k, side, node); var b = RefU(r, k + 1, side, node);
        return a + (b - a) * u;
    }

    static void Frames(Ref r, double fps, double[] rates)
    {
        double T = r.steps * r.dt, fdt = 1 / fps;
        Console.WriteLine($"[{fps:F0} fps poses + lerp/slerp]  front-node error vs reference (mm): max / rms   (ref p-p range in brackets)");
        Console.WriteLine("    scenario     " + string.Join("", rates.Select(h => $"{h,8:F0} Hz       ")));
        var results = new List<Dictionary<string, (double max, double ss, int n)>>();
        var range = new Dictionary<string, (double lo, double hi)>();
        foreach (var hz in rates)
        {
            var sim = MakeSim(r);
            var stepper = new FrameStepper(sim) { SubstepRate = hz };
            var res = new Dictionary<string, (double max, double ss, int n)>();
            bool blown = false;
            var p0 = PoseAt(r, 0);
            stepper.Advance(p0.p, p0.q, 0);           // first frame: start at rest
            double simT = 0;
            for (int fr = 1; fr * fdt <= T - fdt && !blown; fr++)
            {
                var cur = PoseAt(r, fr * fdt);
                stepper.Advance(cur.p, cur.q, fdt);
                simT = fr * fdt - stepper.Lag;
                int k = (int)(simT / r.dt) - 1, si = 0;
                while (si + 1 < r.scen.Count && k >= r.scen[si + 1].start) si++;
                string sc = r.scen[si].name;
                for (int s = 0; s < 2; s++)
                {
                    var uc = sim.B[s].n[2].u; var ur = RefUAt(r, simT, s, 2);
                    double e = (uc - ur).Length;
                    if (double.IsNaN(e) || e > 1) { blown = true; break; }
                    var c = res.GetValueOrDefault(sc); res[sc] = (Math.Max(c.max, e), c.ss + e * e, c.n + 1);
                    if (hz == rates[0])
                    {
                        var g = range.TryGetValue(sc, out var gg) ? gg : (lo: double.MaxValue, hi: double.MinValue);
                        range[sc] = (Math.Min(g.lo, ur.y), Math.Max(g.hi, ur.y));
                    }
                }
            }
            if (blown) res["__blown"] = (0, 0, 0);
            results.Add(res);
        }
        foreach (var sc in r.scen)
        {
            var line = $"    {sc.name,-7}[{(range[sc.name].hi - range[sc.name].lo) * 1000,5:F1}]";
            foreach (var res in results)
            {
                if (res.ContainsKey("__blown") && !res.ContainsKey(sc.name)) { line += "   unstable        "; continue; }
                var c = res.GetValueOrDefault(sc.name);
                line += c.n == 0 ? "        -          " : $"  {c.max * 1000,6:F2} / {Math.Sqrt(c.ss / c.n) * 1000,5:F2}  ";
            }
            Console.WriteLine(line);
        }
    }

    // Unity ↔ simulation mirror: quaternion (w, x, −y, −z) must equal S·R·S
    static bool MirrorCheck()
    {
        var rnd = new Random(1); double worst = 0;
        for (int i = 0; i < 1000; i++)
        {
            var q = new Qd(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5);
            double n = Math.Sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z); q = new Qd(q.w / n, q.x / n, q.y / n, q.z / n);
            M3 a = q.ToM3(), b = new Qd(q.w, q.x, -q.y, -q.z).ToM3();
            double[] sa = { a.m0, -a.m1, -a.m2, -a.m3, a.m4, a.m5, -a.m6, a.m7, a.m8 }, sb = { b.m0, b.m1, b.m2, b.m3, b.m4, b.m5, b.m6, b.m7, b.m8 };
            for (int j = 0; j < 9; j++) worst = Math.Max(worst, Math.Abs(sa[j] - sb[j]));
        }
        bool ok = worst < 1e-12;
        Console.WriteLine($"[mirror] quaternion (w,x,-y,-z) vs S·R·S: max diff {worst:E1} → {(ok ? "PASS" : "FAIL")}");
        return ok;
    }
    static void Bench()
    {
        var sim = new TissueSim();
        var R = M3.Rot(0.1, 0.05, 0.02);
        for (int i = 0; i < 20000; i++) sim.Step(new V3(0, 0.01 * Math.Sin(i * 0.01), 0), R, TissueSim.DefaultDt);
        var sw = Stopwatch.StartNew(); int n = 200000;
        for (int i = 0; i < n; i++) sim.Step(new V3(0, 0.01 * Math.Sin(i * 0.01), 0), R, TissueSim.DefaultDt);
        sw.Stop();
        double us = sw.Elapsed.TotalMilliseconds * 1000 / n;
        Console.WriteLine($"[bench .NET 7] {us:F2} µs per step (both sides) → {us * 2000 / 60:F0} µs per 60 fps frame at 2000 Hz");
    }
}
