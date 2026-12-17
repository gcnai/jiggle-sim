// Shape side of jiggle-sim: the displacement field the renderer applies to the rest shape, its volume correction,
// and the forward map a mesh needs. No UnityEngine dependency; double precision; simulation coordinates
// (torso frame, x = the character's LEFT, y up, z forward, metres).
//
// The field is defined by its INVERSE map G: deformed point p → rest point (index.html warpJS, plus the volume
// correction). A mesh needs the forward map F = G⁻¹: rest vertex → deformed vertex, found by Newton's method on G
// (ForwardNewton, 3 steps, as index.html's vertex shader) or by fixed-point iteration (Forward); normals use the
// Jacobian of the blended map.
//
// Which vertices follow the breast (the mask) comes either from the mesh (index.html's per-vertex masks and their
// surface gradients, DeformVertex with masks) or from the rest shape's extents (Mask / RestDistance).
//
// The HLSL in Shaders/JiggleTissueCore.hlsl is a line-by-line copy of ForwardNewton / SideTerm / DeformVertex.
using System;

namespace JiggleTissue
{
    public sealed class TissueWarp
    {
        public const double BaseSlide = 0.5;       // BASE_SLIDE / uBS
        public const double ZW = -0.01, WR = 0.012; // ramp start (behind the chest wall) and its rounding
        /// <summary>Near the chest wall the tissue moves outward by at most Kappa × its distance from the wall (soft limit).</summary>
        public const double Kappa = 0.8;
        public const double DivStep = 0.006;        // finite-difference step of the depth stretch (part of the model)
        /// <summary>Depth scale s at rest (the stretch term is not exactly 0 at zero stretch): cbrt(1 − 0.25·sqrt(1e-4)).</summary>
        public static readonly double S0 = Math.Cbrt(1 - 0.25 * Math.Sqrt(1e-4));

        // shape, copied from the simulation (UpdateFrom)
        public V3 E, RP, RN;
        /// <summary>Frame of the mask ellipsoid → torso (+x side): the identity (the extents are measured along the torso axes).</summary>
        public M3 Rot = M3.Identity;
        public double Proj, Zf;
        double wallZ;
        double[] shapeQuad;
        int shapeKey = -1;

        public void UpdateFrom(TissueSim sim)
        {
            sim.Prepare();
            E = sim.ShapeE; RP = sim.ShapeRP; RN = sim.ShapeRN; Proj = sim.Proj; Zf = Proj + 0.01; wallZ = sim.WallZ;
            if (shapeKey != sim.ShapeVersion) { shapeKey = sim.ShapeVersion; shapeQuad = sim.ShapeQuad; quad = null; }
        }

        // ---------- displacement field (shader dField / warpJS dAt) ----------
        static double Softplus(double x, double w) => Math.Max(x, 0) + w * Math.Log(1 + Math.Exp(-Math.Abs(x) / w));

        /// <summary>Displacement at q (relative to the side's chest-wall reference c) for node displacements a (base), b (middle), c (front).</summary>
        public static V3 DField(V3 q, V3 a, V3 b, V3 c, double zf) => Combine(q.z, Fy(q.y), a, b, c, zf);

        static double Fy(double y) => (0.85 + 0.25 / (1 + Math.Exp(y / 0.025))) * (1 - 0.3 / (1 + Math.Exp(-(y - 0.1) / 0.03)));

        /// <summary>
        /// The field at depth z (deformed space, relative to c) and height factor fy (shader combine / JT_Combine).
        /// After the 0.09 m saturation, outward motion near the chest wall is limited softly to Kappa × the distance
        /// from the wall: without it a breast pulled far out (a deep bow, the front moving out by more than the
        /// tissue's depth) gets ∂d_z/∂z > 1 near the wall, the warp folds and the forward map has no solution there.
        /// </summary>
        static V3 Combine(double z, double fy, V3 a, V3 b, V3 c, double zf) => Combine(new Depth(z, zf), fy, a, b, c);

        /// <summary>The parts of the field that depend on the depth z only: distance-like term from the wall and the ramp.</summary>
        readonly struct Depth
        {
            public readonly double wall, r;   // Softplus(z − ZW, WR), ramp
            public Depth(double z, double zf) { wall = Softplus(z - ZW, WR); r = (wall - Softplus(z - zf, WR)) / (zf - ZW); }
        }

        static V3 Combine(in Depth z, double fy, V3 a, V3 b, V3 c)
        {
            double r = z.r, h = 2 * r * (1 - r);
            V3 d = (r * c + h * (b - 0.6 * c) + (1 - r) * BaseSlide * new V3(a.x, a.y, 0)) * fy;
            double m = d.Length / 0.09;
            d = d * (1 / Math.Sqrt(Math.Sqrt(1 + m * m * m * m)));
            if (d.z > 0) { double u = d.z / (Kappa * z.wall); d.z /= Math.Sqrt(Math.Sqrt(1 + u * u * u * u)); }
            return d;
        }

        /// <summary>Depth scale s at q given d = DField(q) (shader restCoord; NOT divided by S0).</summary>
        public static double DepthScale(V3 q, V3 d, V3 a, V3 b, V3 c, double zf)
        {
            double div = (DField(q + new V3(0, 0, DivStep), a, b, c, zf).z - d.z) / DivStep;
            div = 0.75 * div - 0.25 * Math.Sqrt(div * div + 1e-4);
            return Math.Cbrt(Math.Min(1.7, Math.Max(0.6, 1 + div)));
        }

        /// <summary>Shader restCoord(): deformed q → rest r (both relative to c), with s.</summary>
        public static V3 RestCoord(V3 q, V3 a, V3 b, V3 c, double zf, out double s)
        {
            V3 d = DField(q, a, b, c, zf);
            s = DepthScale(q, d, a, b, c, zf);
            return (q - d) * s;
        }

        // ---------- mesh maps (per side; x in torso coordinates) ----------
        public struct SideState
        {
            public int s;          // −1 / +1
            public V3 c;           // chest-wall reference RestLocal(s)
            public double early, late;
            public V3 a, b, f;     // node displacements (TissueSim.Displacement)
            public V3 k; public double w;   // volume correction: stretch axis (mirrored rest space) and cross-section scale
        }

        /// <summary>Inverse map G (deformed torso point → rest torso point), with the rest pose made exact (s / S0).</summary>
        public V3 Inverse(V3 p, in SideState st)
        {
            V3 q = p - st.c;
            V3 d = DField(q, st.a, st.b, st.f, Zf);
            double sc = DepthScale(q, d, st.a, st.b, st.f, Zf) / S0;
            V3 e = (q - d) * sc + st.c;
            e.x *= st.s;                                   // mirror onto the +x shape
            V3 v = e - E;
            double al = V3.Dot(v, st.k);
            v = al * st.k + (v - al * st.k) * st.w;
            e = E + v;
            e.x *= st.s;
            return e;
        }

        /// <summary>Forward map F = G⁻¹ (rest torso point → deformed torso point) by fixed-point iteration.</summary>
        public V3 Forward(V3 x, in SideState st, int iterations = 5)
        {
            V3 e = x; e.x *= st.s;
            V3 v = e - E;
            double al = V3.Dot(v, st.k);
            v = al * st.k + (v - al * st.k) * (1 / st.w);
            e = E + v; e.x *= st.s;
            V3 r = e - st.c;
            V3 q = r;
            for (int i = 0; i < iterations; i++)
            {
                V3 d = DField(q, st.a, st.b, st.f, Zf);
                double sc = DepthScale(q, d, st.a, st.b, st.f, Zf) / S0;
                q = r * (1 / sc) + d;
            }
            return q + st.c;
        }

        // warp part of G in the side's local coordinates: H(q) = (q − d(q)) · s(q) / S0 (q, H relative to c)
        V3 WarpRel(V3 q, in SideState st)
        {
            V3 d = DField(q, st.a, st.b, st.f, Zf);
            return (q - d) * (DepthScale(q, d, st.a, st.b, st.f, Zf) / S0);
        }

        /// <summary>
        /// Forward map by Newton's method on the warp: one fixed-point step as the start, then newtonIterations
        /// steps with a forward-difference Jacobian (step h). Also returns the Jacobian of G at the result
        /// (columns), for normals, so no extra evaluations are needed for shading.
        /// </summary>
        public V3 ForwardNewton(V3 x, in SideState st, int newtonIterations, double h, out V3 jx, out V3 jy, out V3 jz)
        {
            // rest point → r (undo the volume correction, mirrored rest space)
            V3 e = x; e.x *= st.s;
            V3 v = e - E;
            double al = V3.Dot(v, st.k);
            v = al * st.k + (v - al * st.k) * (1 / st.w);
            e = E + v; e.x *= st.s;
            V3 r = e - st.c;
            // start: one fixed-point step
            V3 d0 = DField(r, st.a, st.b, st.f, Zf);
            V3 q = r * (S0 / DepthScale(r, d0, st.a, st.b, st.f, Zf)) + d0;
            V3 c0 = new V3(1, 0, 0), c1 = new V3(0, 1, 0), c2 = new V3(0, 0, 1);
            for (int i = 0; i < newtonIterations; i++)
            {
                V3 H = WarpRel(q, st);
                c0 = (WarpRel(q + new V3(h, 0, 0), st) - H) * (1 / h);
                c1 = (WarpRel(q + new V3(0, h, 0), st) - H) * (1 / h);
                c2 = (WarpRel(q + new V3(0, 0, h), st) - H) * (1 / h);
                q = q - Solve3(c0, c1, c2, H - r);
            }
            // J_G = Ms · V · Ms · J_H, V = w·I + (1 − w)·k kᵀ (volume correction), Ms = diag(s, 1, 1)
            jx = VolJ(c0, st); jy = VolJ(c1, st); jz = VolJ(c2, st);
            return q + st.c;
        }

        static V3 VolJ(V3 col, in SideState st)
        {
            V3 m = col; m.x *= st.s;
            V3 o = m * st.w + st.k * ((1 - st.w) * V3.Dot(st.k, m));
            o.x *= st.s;
            return o;
        }

        // solve [c0 c1 c2] · x = b (Cramer)
        static V3 Solve3(V3 c0, V3 c1, V3 c2, V3 b)
        {
            V3 x01 = Cross(c1, c2), x12 = Cross(c2, c0), x20 = Cross(c0, c1);
            double det = V3.Dot(c0, x01);
            return new V3(V3.Dot(b, x01), V3.Dot(b, x12), V3.Dot(b, x20)) * (1 / det);
        }
        static V3 Cross(V3 a, V3 b) => new V3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);

        public const int NewtonIterations = 3;
        public const double NewtonStep = 5e-5;
        public const double MaskGradStep = 1e-4;

        /// <summary>
        /// One side's part of DeformVertex: mask m (times vertexMask) and its gradient, the forward-map displacement dx
        /// and J_F − I (columns). False (and m = 0) where the vertex is outside the side's mask.
        /// </summary>
        public bool SideTerm(V3 x, in SideState st, double vertexMask, double expand, double blend,
                             out double m, out V3 gm, out V3 dx, out V3 f0, out V3 f1, out V3 f2)
        {
            m = 0; gm = dx = f0 = f1 = f2 = V3.Zero;
            double sd = RestDistance(x, st.s);
            double u = (sd - expand) / blend;
            if (u >= 1 || vertexMask <= 0) return false;
            double uc = Math.Min(1, Math.Max(0, u));
            m = (1 - uc * uc * (3 - 2 * uc)) * vertexMask;
            // ∇m = −6 u(1−u)/blend · ∇sd (zero where u is clamped)
            double gk = u > 0 && u < 1 ? -6 * u * (1 - u) / blend * vertexMask : 0;
            if (gk != 0)
            {
                double hgr = MaskGradStep;
                gm = new V3(RestDistance(x + new V3(hgr, 0, 0), st.s) - sd, RestDistance(x + new V3(0, hgr, 0), st.s) - sd, RestDistance(x + new V3(0, 0, hgr), st.s) - sd) * (gk / hgr);
            }
            SideDeform(x, st, out dx, out f0, out f1, out f2);
            return true;
        }

        /// <summary>The forward-map displacement dx of side st at x and J_F − I (columns).</summary>
        public void SideDeform(V3 x, in SideState st, out V3 dx, out V3 f0, out V3 f1, out V3 f2)
        {
            V3 y = ForwardNewton(x, st, NewtonIterations, NewtonStep, out V3 g0, out V3 g1, out V3 g2);
            dx = y - x;
            // J_F = J_G⁻¹: rows of the inverse are the cross products of the columns / det
            V3 r0 = Cross(g1, g2), r1 = Cross(g2, g0), r2 = Cross(g0, g1);
            double idet = 1 / V3.Dot(g0, r0);
            r0 = r0 * idet; r1 = r1 * idet; r2 = r2 * idet;
            // columns of J_F − I: (J_F)_{ij} = r_i[j]
            f0 = new V3(r0.x - 1, r1.x, r2.x); f1 = new V3(r0.y, r1.y - 1, r2.y); f2 = new V3(r0.z, r1.z, r2.z - 1);

            V3 r = x - st.c;
            // Rise from the front, then fade above the attachment. The side mask also
            // tapers toward the clavicle. Project along the upper slope (up and back)
            // so the delayed pulse reaches the wall even where height barely changes.
            double h = Math.Min(0.0, Math.Max(-1.0, (r.y - 0.060) / 0.070)) + Math.Min(1.0, Math.Max(0.0, (r.y - 0.135) / 0.070));
            double l = r.x / 0.115;
            double u = Math.Max(0.0, 1.0 - h*h);
            double v = Math.Max(0.0, 1.0 - l*l);
            double t = Math.Min(1.0, Math.Max(0.0, (0.65*r.y - 0.76*r.z + 0.055) / 0.140));
            V3 front = new V3(0.0, 0.0, st.early);
            V3 change = new V3(0.0, 0.72, 0.69)*st.late - front;
            V3 wave = front + change*(t*t*(3.0 - 2.0*t));
            V3 slope = change*(u*u*v*v*6.0*t*(1.0 - t) / 0.140);
            V3 rx = wave*(-4.0*l*v*u*u / 0.115);
            V3 ry = wave*(-4.0*h*u*v*v / 0.070) + slope*0.65;
            V3 rz = slope*(-0.76);
            dx += wave*(u*u*v*v);
            f0 += rx;
            f1 += ry;
            f2 += rz;
        }

        /// <summary>
        /// Deform one mesh vertex (torso coordinates), with the exact Jacobian of the blended map for the normal and
        /// the tangent. The sides are combined as a union, not a sum: weights w0 = m0 (1 − m1/2), w1 = m1 (1 − m0/2)
        /// (each side alone keeps its mask; where both masks are 1, between the breasts, the two displacements are
        /// averaged; the total weight 1 − (1 − m0)(1 − m1) never exceeds 1).
        /// The vertex shader (JiggleTissueCore.hlsl, JT_DeformSim) is a line-by-line copy of this.
        /// </summary>
        public void DeformVertex(ref V3 p, ref V3 n, ref V3 t, double vertexMask, SideState s0, SideState s1, double expand, double blend)
        {
            V3 x = p;
            bool a0 = SideTerm(x, s0, vertexMask, expand, blend, out double m0, out V3 gm0, out V3 dx0, out V3 f00, out V3 f01, out V3 f02);
            bool a1 = SideTerm(x, s1, vertexMask, expand, blend, out double m1, out V3 gm1, out V3 dx1, out V3 f10, out V3 f11, out V3 f12);
            if (!a0 && !a1) return;
            Blend(ref p, ref n, ref t, m0, gm0, dx0, f00, f01, f02, m1, gm1, dx1, f10, f11, f12);
        }

        /// <summary>
        /// Deform one mesh vertex (torso coordinates) with masks from the mesh, as index.html's vertex shader: m0 / m1 the
        /// masks of side 0 / 1 and gm0 / gm1 their gradients along the surface (torso coordinates). Only the tangential
        /// part of a gradient matters for the normal and the tangent.
        /// </summary>
        public void DeformVertex(ref V3 p, ref V3 n, ref V3 t, SideState s0, SideState s1, double m0, V3 gm0, double m1, V3 gm1)
        {
            if (m0 <= 0 && m1 <= 0) return;
            V3 x = p, dx0 = V3.Zero, dx1 = V3.Zero, f00 = V3.Zero, f01 = V3.Zero, f02 = V3.Zero, f10 = V3.Zero, f11 = V3.Zero, f12 = V3.Zero;
            // a side whose mask is 0 here is not evaluated (dx = 0), but its mask gradient is kept: it still enters the
            // other side's weight gradient, ∇w₁ = ∇m₁(1 − m₀/2) − ∇m₀·m₁/2 (as index.html)
            m0 = Math.Max(m0, 0); m1 = Math.Max(m1, 0);
            if (m0 > 0) SideDeform(x, s0, out dx0, out f00, out f01, out f02);
            if (m1 > 0) SideDeform(x, s1, out dx1, out f10, out f11, out f12);
            Blend(ref p, ref n, ref t, m0, gm0, dx0, f00, f01, f02, m1, gm1, dx1, f10, f11, f12);
        }

        static void Blend(ref V3 p, ref V3 n, ref V3 t, double m0, V3 gm0, V3 dx0, V3 f00, V3 f01, V3 f02,
                          double m1, V3 gm1, V3 dx1, V3 f10, V3 f11, V3 f12)
        {
            V3 x = p;
            double w0 = m0 * (1 - 0.5 * m1), w1 = m1 * (1 - 0.5 * m0);
            V3 gw0 = gm0 * (1 - 0.5 * m1) - gm1 * (0.5 * m0), gw1 = gm1 * (1 - 0.5 * m0) - gm0 * (0.5 * m1);
            // J = I + Σ wᵢ (J_Fᵢ − I) + Σ dxᵢ ⊗ ∇wᵢ   (columns)
            V3 j0 = new V3(1, 0, 0) + f00 * w0 + f10 * w1 + dx0 * gw0.x + dx1 * gw1.x;
            V3 j1 = new V3(0, 1, 0) + f01 * w0 + f11 * w1 + dx0 * gw0.y + dx1 * gw1.y;
            V3 j2 = new V3(0, 0, 1) + f02 * w0 + f12 * w1 + dx0 * gw0.z + dx1 * gw1.z;
            p = x + dx0 * w0 + dx1 * w1;
            // normal: cofactor(J) n = (J t1) × (J t2) for n = t1 × t2, i.e. the normal of the mapped tangent plane with
            // the orientation of the mapped triangles. (Not sign(det)·J⁻ᵀ n: where the map turns the volume inside
            // out across the surface but not along it, det < 0 while the surface keeps its orientation.)
            V3 c0 = Cross(j1, j2), c1 = Cross(j2, j0), c2 = Cross(j0, j1);
            V3 nn = c0 * n.x + c1 * n.y + c2 * n.z;
            n = nn * (1 / nn.Length);
            V3 tt = j0 * t.x + j1 * t.y + j2 * t.z;
            t = tt * (1 / tt.Length);
        }

        /// <summary>Stretch axis of the volume correction (mirrored rest space), from base to front.</summary>
        public V3 StretchAxis(int side, V3 a, V3 f)
        {
            double sx = side == 0 ? -1 : 1;
            V3 t = new V3(sx * (f.x - a.x), f.y - a.y, Proj + f.z - a.z);
            return t * (1 / t.Length);
        }

        /// <summary>Jacobian of G at p by forward differences (columns ∂G/∂x, ∂G/∂y, ∂G/∂z).</summary>
        public void InverseJacobian(V3 p, in SideState st, double h, out V3 g0, out V3 jx, out V3 jy, out V3 jz)
        {
            g0 = Inverse(p, st);
            jx = (Inverse(p + new V3(h, 0, 0), st) - g0) * (1 / h);
            jy = (Inverse(p + new V3(0, h, 0), st) - g0) * (1 / h);
            jz = (Inverse(p + new V3(0, 0, h), st) - g0) * (1 / h);
        }

        /// <summary>Deformed normal: n' ∝ J_Gᵀ n.</summary>
        public static V3 TransformNormal(V3 n, V3 jx, V3 jy, V3 jz)
        {
            V3 r = new V3(V3.Dot(jx, n), V3.Dot(jy, n), V3.Dot(jz, n));
            return r * (1 / r.Length);
        }

        /// <summary>Signed distance (approximate, as the shader's sdEll) of a torso point to the rest ellipsoid of side s.</summary>
        public double RestDistance(V3 x, int s)
        {
            V3 e = x; e.x *= s;
            V3 l = Rot.MulT(e - E);
            V3 rad = new V3(Mix(RN.x, RP.x, Sig(l.x)), Mix(RN.y, RP.y, Sig(l.y)), Mix(RN.z, RP.z, Sig(l.z)));
            return SdEll(l, rad);
        }
        static double Sig(double v) => 1 / (1 + Math.Exp(-v / 0.015));
        static double Mix(double a, double b, double t) => a + (b - a) * t;
        public static double SdEll(V3 p, V3 r)
        {
            V3 a = new V3(p.x / r.x, p.y / r.y, p.z / r.z), b = new V3(p.x / (r.x * r.x), p.y / (r.y * r.y), p.z / (r.z * r.z));
            double k0 = a.Length, k1 = b.Length + 1e-6;
            return k0 * (k0 - 1) / k1;
        }

        /// <summary>How much a vertex follows side s: 1 inside the (grown) rest ellipsoid, fading to 0 over blend.</summary>
        public double Mask(V3 x, int s, double expand, double blend)
        {
            double t = Math.Min(1, Math.Max(0, (RestDistance(x, s) - expand) / blend));
            return 1 - t * t * (3 - 2 * t);
        }

        // ---------- volume correction (index.html volCorrection) ----------
        /// <summary>Volume quadrature without a model quadrature: grid points per axis inside the unit ball (8); fixed-point steps per point (index.html: 5).</summary>
        public int QuadResolution { get => quadRes; set { if (value != quadRes) { quadRes = value; quad = null; } } }
        public int VolumeIterations = 5;
        int quadRes = 8;

        struct QPt { public V3 R; public double w; }
        QPt[][] quad;        // per side
        double[] V0;

        void BuildVolQuad()
        {
            int n = QuadResolution; double hq = 2.0 / n;
            var pts = new System.Collections.Generic.List<(V3 em, double w)>();
            // the model's quadrature of the breast volume (index.html MODEL.vol), else a grid in the extents' ellipsoid
            if (shapeQuad != null)
                for (int i = 0; i + 3 < shapeQuad.Length; i += 4) pts.Add((new V3(shapeQuad[i], shapeQuad[i + 1], shapeQuad[i + 2]), shapeQuad[i + 3]));
            else for (int i = 0; i < n; i++) for (int j = 0; j < n; j++) for (int k = 0; k < n; k++)
            {
                V3 u = new V3(-1 + (i + 0.5) * hq, -1 + (j + 0.5) * hq, -1 + (k + 0.5) * hq);
                if (u.x * u.x + u.y * u.y + u.z * u.z > 1) continue;
                V3 rad = new V3(u.x > 0 ? RP.x : RN.x, u.y > 0 ? RP.y : RN.y, u.z > 0 ? RP.z : RN.z);
                V3 l = new V3(u.x * rad.x, u.y * rad.y, u.z * rad.z);
                // Mᵀ l + E with M = shape.rot (row-major), i.e. em_j = Σ_i R[3j+i] l_i
                V3 em = new V3(Rot.m0 * l.x + Rot.m1 * l.y + Rot.m2 * l.z + E.x,
                               Rot.m3 * l.x + Rot.m4 * l.y + Rot.m5 * l.z + E.y,
                               Rot.m6 * l.x + Rot.m7 * l.y + Rot.m8 * l.z + E.z);
                pts.Add((em, hq * hq * hq * rad.x * rad.y * rad.z));
            }
            quad = new QPt[2][]; V0 = new double[2];
            for (int side = 0; side < 2; side++)
            {
                int sg = side == 0 ? -1 : 1;
                V3 c = new V3(sg * E.x, E.y, wallZ);
                var arr = new QPt[pts.Count];
                for (int p = 0; p < pts.Count; p++) arr[p] = new QPt { R = new V3(sg * pts[p].em.x - c.x, pts[p].em.y - c.y, pts[p].em.z - c.z), w = pts[p].w };
                quad[side] = arr;
                V0[side] = Volume(side, V3.Zero, V3.Zero, V3.Zero);
            }
        }
        // The field depends on q.y only through fy and on q.z only through Depth, never on q.x: the volume integral
        // below evaluates those parts once and reuses them (same arithmetic as warpJS, fewer exp/log).
        static double ScaleFrom(double dz, double dz2)
        {
            double div = (dz2 - dz) / DivStep;
            div = 0.75 * div - 0.25 * Math.Sqrt(div * div + 1e-4);
            return Math.Cbrt(Math.Min(1.7, Math.Max(0.6, 1 + div)));
        }

        double Volume(int side, V3 a, V3 b, V3 c)
        {
            const double hh = 1e-3;
            double V = 0;
            foreach (var pt in quad[side])
            {
                V3 R = pt.R, q = R;
                V3 d = default; double s = 1, fy = 1; Depth z0 = default, z2 = default;
                int nIt = VolumeIterations;
                for (int it = 0; it <= nIt; it++)       // fixed-point steps, then the warp at the solution
                {
                    z0 = new Depth(q.z, Zf); z2 = new Depth(q.z + DivStep, Zf); fy = Fy(q.y);
                    d = Combine(z0, fy, a, b, c);
                    s = ScaleFrom(d.z, Combine(z2, fy, a, b, c).z);
                    if (it < nIt) q = new V3(R.x / s + d.x, R.y / s + d.y, R.z / s + d.z);
                }
                V3 o = (q - d) * s;
                // ∂/∂x: d and s do not depend on x
                V3 J0 = ((q + new V3(hh, 0, 0) - d) * s - o) * (1 / hh);
                // ∂/∂y: fy changes
                double fyy = Fy(q.y + hh);
                V3 dy = Combine(z0, fyy, a, b, c);
                double sy = ScaleFrom(dy.z, Combine(z2, fyy, a, b, c).z);
                V3 J1 = ((q + new V3(0, hh, 0) - dy) * sy - o) * (1 / hh);
                // ∂/∂z: the depth changes
                V3 dz = Combine(new Depth(q.z + hh, Zf), fy, a, b, c);
                double sz = ScaleFrom(dz.z, Combine(new Depth(q.z + hh + DivStep, Zf), fy, a, b, c).z);
                V3 J2 = ((q + new V3(0, 0, hh) - dz) * sz - o) * (1 / hh);
                double det = J0.x * (J1.y * J2.z - J2.y * J1.z) - J1.x * (J0.y * J2.z - J2.y * J0.z) + J2.x * (J0.y * J1.z - J1.y * J0.z);
                V += pt.w / Math.Max(Math.Abs(det), 0.2);
            }
            return V;
        }

        /// <summary>Quadrature points of a side (rest coordinates relative to c, weight): for a GPU implementation.</summary>
        public int QuadCount { get { if (quad == null) BuildVolQuad(); return quad[0].Length; } }
        public void GetQuad(int side, int i, out V3 R, out double weight) { if (quad == null) BuildVolQuad(); R = quad[side][i].R; weight = quad[side][i].w; }

        /// <summary>
        /// Volume correction of one side for node displacements D (TissueSim.Displacement): the stretch axis k (mirrored
        /// rest space) and the cross-section scale w = sqrt(V / V0), as index.html volCorrection().
        /// </summary>
        public void VolumeCorrection(int side, V3 a, V3 b, V3 f, out V3 k, out double w)
        {
            if (quad == null) BuildVolQuad();
            double sx = side == 0 ? -1 : 1;
            V3 t = new V3(sx * (f.x - a.x), f.y - a.y, Proj + f.z - a.z);
            k = t * (1 / t.Length);
            w = Math.Sqrt(Volume(side, a, b, f) / V0[side]);
        }
    }
}
