// Deep bow: the front of the breast hangs out further than the tissue is deep. Without the near-wall limit on
// outward motion (TissueWarp.Kappa) the warp folds next to the chest wall (det ∂H/∂q < 0, ∂d_z/∂z > 1), Newton's
// method on the forward map diverges there and vertices shoot off while the body rises from the bow.
using System;
using JiggleTissue;

static partial class WarpTests
{
    // the field before the near-wall limit (TissueWarp.DField without the Kappa step)
    static V3 DFieldUncapped(V3 q, V3 a, V3 b, V3 c, double zf)
    {
        static double Sp(double x, double w) => Math.Max(x, 0) + w * Math.Log(1 + Math.Exp(-Math.Abs(x) / w));
        double r = (Sp(q.z - TissueWarp.ZW, TissueWarp.WR) - Sp(q.z - zf, TissueWarp.WR)) / (zf - TissueWarp.ZW);
        double h = 2 * r * (1 - r);
        V3 d = r * c + h * (b - 0.6 * c) + (1 - r) * TissueWarp.BaseSlide * new V3(a.x, a.y, 0);
        d = d * ((0.85 + 0.25 / (1 + Math.Exp(q.y / 0.025))) * (1 - 0.3 / (1 + Math.Exp(-(q.y - 0.1) / 0.03))));
        double m = d.Length / 0.09;
        return d * (1 / Math.Sqrt(Math.Sqrt(1 + m * m * m * m)));
    }

    // warp H(q) = (q − d(q)) · s(q) / S0 for a field
    static V3 WarpOf(Func<V3, V3> field, V3 q) => (q - field(q)) * (ScaleOf(field, q) / TissueWarp.S0);
    static double ScaleOf(Func<V3, V3> field, V3 q)
    {
        double div = (field(q + new V3(0, 0, TissueWarp.DivStep)).z - field(q).z) / TissueWarp.DivStep;
        div = 0.75 * div - 0.25 * Math.Sqrt(div * div + 1e-4);
        return Math.Cbrt(Math.Min(1.7, Math.Max(0.6, 1 + div)));
    }

    // TissueWarp.ForwardNewton on a given warp (no volume correction): one fixed-point step, then Newton steps
    static V3 NewtonOf(Func<V3, V3> field, V3 r, int iterations, double h)
    {
        V3 q = r * (TissueWarp.S0 / ScaleOf(field, r)) + field(r);
        for (int i = 0; i < iterations; i++)
        {
            V3 H = WarpOf(field, q);
            V3 c0 = (WarpOf(field, q + new V3(h, 0, 0)) - H) * (1 / h);
            V3 c1 = (WarpOf(field, q + new V3(0, h, 0)) - H) * (1 / h);
            V3 c2 = (WarpOf(field, q + new V3(0, 0, h)) - H) * (1 / h);
            V3 x01 = Cross(c1, c2), x12 = Cross(c2, c0), x20 = Cross(c0, c1), b = H - r;
            q = q - new V3(V3.Dot(b, x01), V3.Dot(b, x12), V3.Dot(b, x20)) * (1 / V3.Dot(c0, x01));
        }
        return q;
    }

    static double DetOf(Func<V3, V3> field, V3 q)
    {
        const double h = 1e-5;
        V3 J(V3 e) => (WarpOf(field, q + e * h) - WarpOf(field, q - e * h)) * (0.5 / h);
        V3 j0 = J(new V3(1, 0, 0)), j1 = J(new V3(0, 1, 0)), j2 = J(new V3(0, 0, 1));
        return V3.Dot(j0, Cross(j1, j2));
    }

    public static bool DeepBow()
    {
        // node displacements of one side in a 60° bow (torso frame, relative to the chest-wall reference c = 0):
        // base / middle / front pulled out by 0.133 / 0.149 / 0.157 m and toward the head; tissue depth 0.15 m
        const double zf = 0.15;
        V3 a = new V3(0, 0.08, 0.133), b = new V3(0, 0.10, 0.149), f = new V3(0, 0.11, 0.157);
        Func<V3, V3> oldF = q => DFieldUncapped(q, a, b, f, zf);
        Func<V3, V3> newF = q => TissueWarp.DField(q, a, b, f, zf);

        // det ∂H/∂q over the tissue (the field does not depend on x)
        double minOld = double.MaxValue, minNew = double.MaxValue; V3 atOld = V3.Zero, atNew = V3.Zero;
        for (double y = -0.16; y <= 0.20 + 1e-9; y += 0.005)
            for (double z = -0.02; z <= zf + 0.02 + 1e-9; z += 0.002)
            {
                V3 q = new V3(0, y, z);
                double dOld = DetOf(oldF, q), dNew = DetOf(newF, q);
                if (dOld < minOld) { minOld = dOld; atOld = q; }
                if (dNew < minNew) { minNew = dNew; atNew = q; }
            }

        // forward map from rest points in the tissue: Newton residual |H(F(r)) − r|
        var w = new TissueWarp { Zf = zf };
        var st = new TissueWarp.SideState { s = 1, c = V3.Zero, a = a, b = b, f = f, k = new V3(0, 0, 1), w = 1 };
        double resOld = 0, resNew = 0, eImpl = 0; int bad = 0, n = 0; V3 atRes = V3.Zero;
        for (double y = -0.16; y <= 0.16 + 1e-9; y += 0.005)
            for (double z = -0.02; z <= zf + 1e-9; z += 0.0025)
            {
                V3 r = new V3(0.02, y, z);
                V3 qo = NewtonOf(oldF, r, TissueWarp.NewtonIterations, TissueWarp.NewtonStep);
                double ro = (WarpOf(oldF, qo) - r).Length;
                if (!(ro < 1e-3)) bad++;
                resOld = double.IsFinite(ro) ? Math.Max(resOld, ro) : double.PositiveInfinity;
                V3 qn = w.ForwardNewton(r, st, TissueWarp.NewtonIterations, TissueWarp.NewtonStep, out _, out _, out _);
                double rn = (w.Inverse(qn, st) - r).Length;
                if (rn > resNew) { resNew = rn; atRes = r; }
                eImpl = Math.Max(eImpl, (NewtonOf(newF, r, TissueWarp.NewtonIterations, TissueWarp.NewtonStep) - qn).Length);
                n++;
            }

        bool ok = minOld < 0 && bad > 0 && minNew > 0.3 && resNew < 1e-5 && eImpl < 1e-9;
        Console.WriteLine($"[deep bow] det ∂H/∂q: uncapped min {minOld:F3} at y {atOld.y:F3} z {atOld.z:F3}, capped min {minNew:F3} at y {atNew.y:F3} z {atNew.z:F3}");
        Console.WriteLine($"    Newton residual over {n} rest points: uncapped max {resOld * 1e3:G3} mm ({bad} > 1 mm), capped max {resNew * 1e3:E1} mm at y {atRes.y:F3} z {atRes.z:F3} (ForwardNewton vs reference Newton {eImpl:E1} m) → {(ok ? "PASS" : "FAIL")}");
        return ok;
    }
}
