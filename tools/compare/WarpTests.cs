// Checks of TissueWarp (the shape side) against index.html and against itself.
using System;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Text.Json;
using JiggleTissue;

static partial class WarpTests
{
    static V3 V(JsonElement a) => new V3(a[0].GetDouble(), a[1].GetDouble(), a[2].GetDouble());

    /// <summary>A model's rest shape as recorded from index.html (shape {E, rP, rN, wallZ, frontZ, vol}, vol = quadrature).</summary>
    public static TissueShape ShapeOf(JsonElement shape, JsonElement vol)
    {
        double[] A(string k) => shape.GetProperty(k).EnumerateArray().Select(e => e.GetDouble()).ToArray();
        return TissueShape.FromModel(A("E"), A("rP"), A("rN"), shape.GetProperty("wallZ").GetDouble(), shape.GetProperty("frontZ").GetDouble(),
            shape.GetProperty("vol").GetDouble(), vol.EnumerateArray().Select(e => e.GetInt32()).ToArray());
    }
    /// <summary>The shape of a recording (record_reference.mjs meta).</summary>
    public static TissueShape ShapeOf(JsonElement meta) => ShapeOf(meta.GetProperty("shape"), meta.GetProperty("vol"));

    static TissueWarp WarpFor(JsonElement root, string model, out TissueSim sim)
    {
        var m = root.GetProperty("models").EnumerateArray().First(e => e.GetProperty("id").GetString() == model);
        sim = new TissueSim { Shape = ShapeOf(m.GetProperty("shape"), m.GetProperty("vol")) };
        var w = new TissueWarp(); w.UpdateFrom(sim);
        return w;
    }

    public static bool Run(string dir)
    {
        bool ok = true;
        var root = JsonDocument.Parse(File.ReadAllText(Path.Combine(dir, "warp_reference.json"))).RootElement;

        // (a) warpJS / restCoord
        double eR = 0, eS = 0;
        foreach (var c in root.GetProperty("warp").EnumerateArray())
        {
            var w = WarpFor(root, c.GetProperty("model").GetString(), out _);
            var D = c.GetProperty("D"); var o = c.GetProperty("out");
            V3 R = TissueWarp.RestCoord(V(c.GetProperty("q")), V(D[0]), V(D[1]), V(D[2]), w.Zf, out double s);
            eR = Math.Max(eR, (R - new V3(o[0].GetDouble(), o[1].GetDouble(), o[2].GetDouble())).Length);
            eS = Math.Max(eS, Math.Abs(s - o[3].GetDouble()));
        }
        bool pa = eR < 1e-12 && eS < 1e-12; ok &= pa;
        Console.WriteLine($"[warp] restCoord vs index.html: max |ΔR| {eR:E1} m, |Δs| {eS:E1} → {(pa ? "PASS" : "FAIL")}");

        // (b) volume correction
        double eK = 0, eW = 0;
        foreach (var c in root.GetProperty("volume").EnumerateArray())
        {
            var w = WarpFor(root, c.GetProperty("model").GetString(), out _);
            var D = c.GetProperty("D");
            for (int side = 0; side < 2; side++)
            {
                var g = c.GetProperty(side == 0 ? "side0" : "side1");
                w.VolumeCorrection(side, V(D[0]), V(D[1]), V(D[2]), out V3 k, out double ww);
                eK = Math.Max(eK, (k - new V3(g[0].GetDouble(), g[1].GetDouble(), g[2].GetDouble())).Length);
                eW = Math.Max(eW, Math.Abs(ww - g[3].GetDouble()));
            }
        }
        bool pb = eK < 1e-12 && eW < 1e-10; ok &= pb;
        Console.WriteLine($"[warp] volume correction vs index.html: max |Δk| {eK:E1}, |Δw| {eW:E1} → {(pb ? "PASS" : "FAIL")}");
        return ok;
    }

    // rest-surface points of side s (torso coords), on the rest ellipsoid
    static V3[] Surface(TissueWarp w, int s, int nTheta = 14, int nPhi = 24)
    {
        var pts = new System.Collections.Generic.List<V3>();
        for (int i = 1; i < nTheta; i++)
            for (int j = 0; j < nPhi; j++)
            {
                double th = Math.PI * i / nTheta, ph = 2 * Math.PI * j / nPhi;
                V3 u = new V3(Math.Sin(th) * Math.Cos(ph), Math.Cos(th), Math.Sin(th) * Math.Sin(ph));
                V3 rad = new V3(u.x > 0 ? w.RP.x : w.RN.x, u.y > 0 ? w.RP.y : w.RN.y, u.z > 0 ? w.RP.z : w.RN.z);
                V3 em = w.Rot.Mul(new V3(u.x * rad.x, u.y * rad.y, u.z * rad.z)) + w.E;
                if (em.z < w.Zf - 0.01 - w.Proj - 0.02) continue;   // deep inside the torso: never visible
                pts.Add(new V3(s * em.x, em.y, em.z));
            }
        return pts.ToArray();
    }

    /// <summary>Forward map: rest identity, round trip G(F(x)) = x over recorded motion, normal accuracy, cost.</summary>
    public static void Mesh(string dir)
    {
        foreach (var cfg in new[] { "default", "variant" })
        {
            var meta = JsonDocument.Parse(File.ReadAllText(Path.Combine(dir, cfg + ".json"))).RootElement;
            var outp = ReadF64(Path.Combine(dir, cfg + ".output.bin"));
            int nOut = meta.GetProperty("nOut").GetInt32();
            var sim = new TissueSim { Shape = ShapeOf(meta) };
            var A = meta.GetProperty("ANCH_ADJ");
            sim.Adj.n0 = V(A.GetProperty("n0")); sim.Adj.n1 = V(A.GetProperty("n1")); sim.Adj.n2 = V(A.GetProperty("n2"));
            var w = new TissueWarp(); w.UpdateFrom(sim);

            // rest identity
            double eRest = 0;
            for (int si = 0; si < 2; si++)
            {
                int s = si == 0 ? -1 : 1;
                var st = new TissueWarp.SideState { s = s, c = sim.RestLocal(s), k = new V3(0, 0, 1), w = 1 };
                foreach (var x in Surface(w, s)) eRest = Math.Max(eRest, (w.Forward(x, st) - x).Length);
            }

            int[] iters = { 3, 5, 8, 12 };
            var maxRes = new double[iters.Length]; var sumRes = new double[iters.Length]; int cnt = 0;
            double maxDisp = 0, maxAng = 0, maxAngC = 0;
            var nMax = new double[NV.Length]; var nSs = new double[NV.Length]; var nAng = new double[NV.Length]; var nBad = new int[NV.Length];
            for (int smp = 0; smp < nOut; smp += 40)
            {
                for (int si = 0; si < 2; si++)
                {
                    int s = si == 0 ? -1 : 1;
                    var st = new TissueWarp.SideState { s = s, c = sim.RestLocal(s) };
                    V3 U(int node) { int o = smp * 27 + 1 + (si * 3 + node) * 3; return new V3(outp[o], outp[o + 1], outp[o + 2]) + sim.NodeOff(s, node); }
                    st.a = U(0); st.b = U(1); st.f = U(2);
                    w.VolumeCorrection(si, st.a, st.b, st.f, out st.k, out st.w);
                    foreach (var x in Surface(w, s, 8, 12))
                    {
                        for (int it = 0; it < iters.Length; it++)
                        {
                            V3 y = w.Forward(x, st, iters[it]);
                            double r = (w.Inverse(y, st) - x).Length;
                            maxRes[it] = Math.Max(maxRes[it], r); sumRes[it] += r * r;
                            if (it == iters.Length - 1)
                            {
                                maxDisp = Math.Max(maxDisp, (y - x).Length);
                                // normal: forward differences (as the shader) vs central differences with a tiny step
                                V3 n = OutwardNormal(w, x, s);
                                w.InverseJacobian(y, st, 2e-4, out _, out V3 jx, out V3 jy, out V3 jz);
                                V3 nf = TissueWarp.TransformNormal(n, jx, jy, jz);
                                V3 nc = TissueWarp.TransformNormal(n, Central(w, y, st, 0), Central(w, y, st, 1), Central(w, y, st, 2));
                                maxAng = Math.Max(maxAng, Math.Acos(Math.Min(1, V3.Dot(nf, nc))) * 180 / Math.PI);
                                // and against the surface itself: normal of the deformed rest surface by mapping tangents forward
                                V3 nm = MappedNormal(w, x, s, st);
                                maxAngC = Math.Max(maxAngC, Math.Acos(Math.Min(1, V3.Dot(nc, nm))) * 180 / Math.PI);
                            }
                        }
                        for (int v = 0; v < NV.Length; v++)
                        {
                            V3 y = w.ForwardNewton(x, st, NV[v].it, NV[v].h, out V3 jx, out V3 jy, out V3 jz);
                            double r = (w.Inverse(y, st) - x).Length;
                            nMax[v] = Math.Max(nMax[v], r); nSs[v] += r * r;
                            V3 n = OutwardNormal(w, x, s);
                            V3 nf = TissueWarp.TransformNormal(n, jx, jy, jz);
                            V3 nc = TissueWarp.TransformNormal(n, Central(w, y, st, 0), Central(w, y, st, 1), Central(w, y, st, 2));
                            double ang = Math.Acos(Math.Min(1, V3.Dot(nf, nc))) * 180 / Math.PI;
                            nAng[v] = Math.Max(nAng[v], ang); if (ang > 1) nBad[v]++;
                        }
                        cnt++;
                    }
                }
            }
            Console.WriteLine($"[mesh {cfg}] rest pose moves vertices by at most {eRest * 1000:E1} mm; largest vertex displacement {maxDisp * 1000:F0} mm");
            Console.WriteLine("    round trip |G(F(x)) − x| (mm) by fixed-point iterations: " +
                string.Join(",  ", iters.Select((n, i) => $"{n}: max {maxRes[i] * 1000:F3} / rms {Math.Sqrt(sumRes[i] / cnt) * 1000:F4}")));
            Console.WriteLine($"    normals: forward-difference Jacobian vs central {maxAng:F2}°, Jacobian vs mapped surface {maxAngC:F2}°");
            for (int v = 0; v < NV.Length; v++)
                Console.WriteLine($"    newton {NV[v].it} it, h {NV[v].h:E0}: round trip max {nMax[v] * 1000:F4} mm / rms {Math.Sqrt(nSs[v] / cnt) * 1000:F5} mm, normal max {nAng[v]:F2}° (>1°: {100.0 * nBad[v] / cnt:F2} %)");
        }

        // cost on the CPU (the GPU does the same per vertex)
        {
            var sim = new TissueSim(); var w = new TissueWarp(); w.UpdateFrom(sim);
            var st = new TissueWarp.SideState { s = 1, c = sim.RestLocal(1), a = new V3(0.01, 0.02, 0), b = new V3(0.02, -0.03, 0.01), f = new V3(0.03, -0.05, 0.01) };
            var sw = Stopwatch.StartNew();
            for (int i = 0; i < 20; i++) w.VolumeCorrection(1, st.a, st.b, st.f, out st.k, out st.w);
            Console.WriteLine($"[cost .NET 7] volume correction {sw.Elapsed.TotalMilliseconds / 20:F3} ms per side");
        }
    }

    /// <summary>
    /// DeformVertex with masks from the mesh (index.html's per-vertex masks and surface gradients): (1) fed with the
    /// masks and gradients of the rest-shape mask it gives the same vertex as the rest-shape path; (2) only the part
    /// of a gradient along the surface matters for the normal (index.html stores surface gradients): adding a
    /// component along the normal changes neither the position nor the normal.
    /// </summary>
    public static bool MaskTest(string dir)
    {
        var meta = JsonDocument.Parse(File.ReadAllText(Path.Combine(dir, "variant.json"))).RootElement;
        var ripple = ReadF64(Path.Combine(dir, "variant.ripple.bin"));
        var outp = ReadF64(Path.Combine(dir, "variant.output.bin"));
        var sim = new TissueSim { Shape = ShapeOf(meta) };
        var A = meta.GetProperty("ANCH_ADJ");
        sim.Adj.n0 = V(A.GetProperty("n0")); sim.Adj.n1 = V(A.GetProperty("n1")); sim.Adj.n2 = V(A.GetProperty("n2"));
        var w = new TissueWarp(); w.UpdateFrom(sim);
        const double expand = 0.0, blend = 0.04;
        var rnd = new Random(11);
        double eSame = 0, eNrmP = 0, eNrmN = 0; int n = 0;
        foreach (int smp in new[] { 3000, 9000, 14000, 21000, 30000, 38000 })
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
            for (int i = 0; i < 400; i++)
            {
                V3 x = new V3((rnd.NextDouble() * 2 - 1) * 0.25, (rnd.NextDouble() * 2 - 1) * 0.2 - 0.02, w.E.z + (rnd.NextDouble() * 2 - 1) * 0.12);
                V3 nrm = Unit(new V3(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5));
                V3 tan = Unit(Cross(nrm, new V3(0.3, 1, 0.2)));
                w.SideTerm(x, st[0], 1, expand, blend, out double m0, out V3 g0, out _, out _, out _, out _);
                w.SideTerm(x, st[1], 1, expand, blend, out double m1, out V3 g1, out _, out _, out _, out _);
                if (m0 <= 0 && m1 <= 0) continue;
                V3 p = x, nn = nrm, tt = tan;
                w.DeformVertex(ref p, ref nn, ref tt, 1, st[0], st[1], expand, blend);
                V3 q = x, nq = nrm, tq = tan;
                w.DeformVertex(ref q, ref nq, ref tq, st[0], st[1], m0, g0, m1, g1);
                eSame = Math.Max(eSame, Math.Max((p - q).Length, Math.Max((nn - nq).Length, (tt - tq).Length)));
                // surface gradients only: strip the normal part, or add some
                V3 Tan(V3 g) => g - nrm * V3.Dot(g, nrm);
                V3 r = x, nr = nrm, tr = tan;
                w.DeformVertex(ref r, ref nr, ref tr, st[0], st[1], m0, Tan(g0), m1, Tan(g1));
                V3 r2 = x, nr2 = nrm, tr2 = tan;
                w.DeformVertex(ref r2, ref nr2, ref tr2, st[0], st[1], m0, Tan(g0) + nrm * 40, m1, Tan(g1) - nrm * 25);
                eNrmP = Math.Max(eNrmP, Math.Max((r - p).Length, (r2 - p).Length));
                eNrmN = Math.Max(eNrmN, Math.Max(Ang(nr, nn), Ang(nr2, nn)));
                n++;
            }
        }
        bool ok = eSame < 1e-15 && eNrmP < 1e-15 && eNrmN < 1e-4;
        Console.WriteLine($"[mask] {n} vertices: mesh masks = rest-shape masks (max diff {eSame:E1}); normal part of the gradient: position {eNrmP:E1} m, normal {eNrmN:E1}° → {(ok ? "PASS" : "FAIL")}");
        return ok;
    }

    /// <summary>DeformVertex: normals / tangents against numerical differentiation of the blended map itself.</summary>
    public static bool DeformTest(string dir)
    {
        var meta = JsonDocument.Parse(File.ReadAllText(Path.Combine(dir, "variant.json"))).RootElement;
        var ripple = ReadF64(Path.Combine(dir, "variant.ripple.bin"));
        var outp = ReadF64(Path.Combine(dir, "variant.output.bin"));
        var sim = new TissueSim { Shape = ShapeOf(meta) };
        var A = meta.GetProperty("ANCH_ADJ");
        sim.Adj.n0 = V(A.GetProperty("n0")); sim.Adj.n1 = V(A.GetProperty("n1")); sim.Adj.n2 = V(A.GetProperty("n2"));
        var w = new TissueWarp(); w.UpdateFrom(sim);
        const double expand = 0.0, blend = 0.04;
        var rnd = new Random(7);
        double worstN = 0, worstT = 0, worstStill = 0; int n = 0;
        foreach (int smp in new[] { 3000, 9000, 14000, 21000, 30000, 38000 })   // walk, run, jump, sway, bow, shake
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
            for (int i = 0; i < 400; i++)
            {
                // points around the bust, inside and around the rest shape (including the blend band)
                V3 x = new V3((rnd.NextDouble() * 2 - 1) * 0.25, (rnd.NextDouble() * 2 - 1) * 0.2 - 0.02, w.E.z + (rnd.NextDouble() * 2 - 1) * 0.12);
                V3 nrm = Unit(new V3(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5));
                V3 tan = Unit(Cross(nrm, new V3(0.3, 1, 0.2)));
                V3 p = x, nn = nrm, tt = tan;
                w.DeformVertex(ref p, ref nn, ref tt, 1, st[0], st[1], expand, blend);
                // numerical Jacobian of the position map
                const double h = 1e-6;
                V3 P(V3 q) { V3 a = q, b2 = nrm, c = tan; w.DeformVertex(ref a, ref b2, ref c, 1, st[0], st[1], expand, blend); return a; }
                V3 c0 = (P(x + new V3(h, 0, 0)) - P(x - new V3(h, 0, 0))) * (0.5 / h);
                V3 c1 = (P(x + new V3(0, h, 0)) - P(x - new V3(0, h, 0))) * (0.5 / h);
                V3 c2 = (P(x + new V3(0, 0, h)) - P(x - new V3(0, 0, h))) * (0.5 / h);
                V3 nr = Unit(Cross(c1, c2) * nrm.x + Cross(c2, c0) * nrm.y + Cross(c0, c1) * nrm.z);   // (J t1) × (J t2)
                V3 tr = Unit(c0 * tan.x + c1 * tan.y + c2 * tan.z);
                double moved = (p - x).Length;
                if (moved < 1e-9) { worstStill = Math.Max(worstStill, Math.Acos(Math.Min(1, V3.Dot(nn, nrm)))); continue; }
                worstN = Math.Max(worstN, Ang(nn, nr)); worstT = Math.Max(worstT, Ang(tt, tr)); n++;
            }
        }
        bool ok = worstN < 1.0 && worstT < 1.0 && worstStill < 1e-4;
        Console.WriteLine($"[deform] {n} moved vertices: normal vs numerical Jacobian max {worstN:F3}°, tangent {worstT:F3}°; unmoved vertices keep their normal (max {worstStill:E1} rad) → {(ok ? "PASS" : "FAIL")}");
        return ok;
    }

    static V3 Unit(V3 v) => v * (1 / v.Length);
    static double Ang(V3 a, V3 b) => Math.Acos(Math.Min(1, Math.Max(-1, V3.Dot(a, b)))) * 180 / Math.PI;

    static readonly (int it, double h)[] NV = { (1, 2e-4), (2, 2e-4), (2, 5e-5), (2, 2e-5), (3, 2e-5) };

    static V3 Central(TissueWarp w, V3 p, in TissueWarp.SideState st, int axis)
    {
        const double h = 1e-6;
        V3 e = axis == 0 ? new V3(h, 0, 0) : axis == 1 ? new V3(0, h, 0) : new V3(0, 0, h);
        return (w.Inverse(p + e, st) - w.Inverse(p - e, st)) * (0.5 / h);
    }

    // outward normal of the rest surface at x: gradient of the rest distance
    static V3 OutwardNormal(TissueWarp w, V3 x, int s)
    {
        const double h = 1e-5;
        V3 g = new V3(w.RestDistance(x + new V3(h, 0, 0), s) - w.RestDistance(x - new V3(h, 0, 0), s),
                      w.RestDistance(x + new V3(0, h, 0), s) - w.RestDistance(x - new V3(0, h, 0), s),
                      w.RestDistance(x + new V3(0, 0, h), s) - w.RestDistance(x - new V3(0, 0, h), s));
        return g * (1 / g.Length);
    }

    static V3 MappedNormal(TissueWarp w, V3 x, int s, in TissueWarp.SideState st)
    {
        V3 n = OutwardNormal(w, x, s);
        V3 t1 = Math.Abs(n.x) < 0.9 ? Cross(n, new V3(1, 0, 0)) : Cross(n, new V3(0, 1, 0));
        t1 = t1 * (1 / t1.Length); V3 t2 = Cross(n, t1);
        const double h = 1e-5;
        V3 d1 = w.Forward(x + t1 * h, st, 30) - w.Forward(x - t1 * h, st, 30);
        V3 d2 = w.Forward(x + t2 * h, st, 30) - w.Forward(x - t2 * h, st, 30);
        V3 m = Cross(d1, d2);
        return m * (1 / m.Length);
    }

    static V3 Cross(V3 a, V3 b) => new V3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);

    static double[] ReadF64(string path)
    {
        var bytes = File.ReadAllBytes(path);
        var a = new double[bytes.Length / 8];
        Buffer.BlockCopy(bytes, 0, a, 0, bytes.Length);
        return a;
    }
}
