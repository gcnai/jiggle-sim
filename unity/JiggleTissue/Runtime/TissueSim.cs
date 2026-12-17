// Breast soft-tissue physics: a 1:1 port of the simulation in index.html (jiggle-sim).
//
// No UnityEngine dependency (so it is unit-tested against the browser version outside Unity) and double
// precision throughout, as in JavaScript. Coordinates are the simulation's own:
//   torso frame  x = the character's LEFT, y = up, z = forward (right-handed, metres)
//   world        any right-handed frame with y up (gravity −y)
// The Unity wrapper (JiggleTissueBehaviour) mirrors x to convert from / to Unity's left-handed frame.
//
// Side index 0 is s = −1 (the character's right), side 1 is s = +1 (the character's left).
// Per side: 3 lumped masses through the depth of the tissue (0 base on the chest wall, 1 middle, 2 front).
// Every spring is a generalised Maxwell (Prony) solid; Cooper's ligaments are tension-only with a J-curve.
// See index.html for the reasoning behind each term; names and order of operations follow it closely.
using System;

namespace JiggleTissue
{
    public struct V3
    {
        public double x, y, z;
        public V3(double x, double y, double z) { this.x = x; this.y = y; this.z = z; }
        public static readonly V3 Zero = new V3(0, 0, 0);
        public static V3 operator +(V3 a, V3 b) => new V3(a.x + b.x, a.y + b.y, a.z + b.z);
        public static V3 operator -(V3 a, V3 b) => new V3(a.x - b.x, a.y - b.y, a.z - b.z);
        public static V3 operator -(V3 a) => new V3(-a.x, -a.y, -a.z);
        public static V3 operator *(V3 a, double s) => new V3(a.x * s, a.y * s, a.z * s);
        public static V3 operator *(double s, V3 a) => new V3(a.x * s, a.y * s, a.z * s);
        public static double Dot(V3 a, V3 b) => a.x * b.x + a.y * b.y + a.z * b.z;
        public double Length => Math.Sqrt(x * x + y * y + z * z);
        public double this[int i]
        {
            get => i == 0 ? x : i == 1 ? y : z;
            set { if (i == 0) x = value; else if (i == 1) y = value; else z = value; }
        }
        public override string ToString() => $"({x:G6}, {y:G6}, {z:G6})";
    }

    /// <summary>3×3 rotation, row-major (m0 m1 m2 / m3 m4 m5 / m6 m7 m8), world = R · local.</summary>
    public struct M3
    {
        public double m0, m1, m2, m3, m4, m5, m6, m7, m8;
        public M3(double a0, double a1, double a2, double a3, double a4, double a5, double a6, double a7, double a8)
        { m0 = a0; m1 = a1; m2 = a2; m3 = a3; m4 = a4; m5 = a5; m6 = a6; m7 = a7; m8 = a8; }
        public static readonly M3 Identity = new M3(1, 0, 0, 0, 1, 0, 0, 0, 1);
        public V3 Mul(V3 v) => new V3(m0 * v.x + m1 * v.y + m2 * v.z, m3 * v.x + m4 * v.y + m5 * v.z, m6 * v.x + m7 * v.y + m8 * v.z);
        public V3 MulT(V3 v) => new V3(m0 * v.x + m3 * v.y + m6 * v.z, m1 * v.x + m4 * v.y + m7 * v.z, m2 * v.x + m5 * v.y + m8 * v.z);

        /// <summary>R = Ry(yaw) · Rx(pitch) · Rz(roll) (index.html rotM).</summary>
        public static M3 Rot(double yaw, double pitch, double roll)
        {
            double cy = Math.Cos(yaw), sy = Math.Sin(yaw), cx = Math.Cos(pitch), sx = Math.Sin(pitch), cz = Math.Cos(roll), sz = Math.Sin(roll);
            return new M3(cy * cz + sy * sx * sz, -cy * sz + sy * sx * cz, sy * cx,
                          cx * sz, cx * cz, -sx,
                          -sy * cz + cy * sx * sz, sy * sz + cy * sx * cz, cy * cx);
        }
    }

    /// <summary>Unit quaternion (w, x, y, z), same convention as Unity's / the rotation matrix of M3.</summary>
    public struct Qd
    {
        public double w, x, y, z;
        public Qd(double w, double x, double y, double z) { this.w = w; this.x = x; this.y = y; this.z = z; }
        public static readonly Qd Identity = new Qd(1, 0, 0, 0);

        public M3 ToM3()
        {
            return new M3(1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
                          2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
                          2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y));
        }

        public static Qd FromM3(M3 m)
        {
            double tr = m.m0 + m.m4 + m.m8; Qd q;
            if (tr > 0) { double s = Math.Sqrt(tr + 1) * 2; q.w = 0.25 * s; q.x = (m.m7 - m.m5) / s; q.y = (m.m2 - m.m6) / s; q.z = (m.m3 - m.m1) / s; }
            else if (m.m0 > m.m4 && m.m0 > m.m8) { double s = Math.Sqrt(1 + m.m0 - m.m4 - m.m8) * 2; q.w = (m.m7 - m.m5) / s; q.x = 0.25 * s; q.y = (m.m1 + m.m3) / s; q.z = (m.m2 + m.m6) / s; }
            else if (m.m4 > m.m8) { double s = Math.Sqrt(1 + m.m4 - m.m0 - m.m8) * 2; q.w = (m.m2 - m.m6) / s; q.x = (m.m1 + m.m3) / s; q.y = 0.25 * s; q.z = (m.m5 + m.m7) / s; }
            else { double s = Math.Sqrt(1 + m.m8 - m.m0 - m.m4) * 2; q.w = (m.m3 - m.m1) / s; q.x = (m.m2 + m.m6) / s; q.y = (m.m5 + m.m7) / s; q.z = 0.25 * s; }
            return q;
        }

        public static Qd Slerp(Qd a, Qd b, double t)
        {
            double d = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
            if (d < 0) { b.w = -b.w; b.x = -b.x; b.y = -b.y; b.z = -b.z; d = -d; }
            double ka, kb;
            if (d > 0.9995) { ka = 1 - t; kb = t; }
            else { double th = Math.Acos(d), s = Math.Sin(th); ka = Math.Sin((1 - t) * th) / s; kb = Math.Sin(t * th) / s; }
            Qd q = new Qd(ka * a.w + kb * b.w, ka * a.x + kb * b.x, ka * a.y + kb * b.y, ka * a.z + kb * b.z);
            double n = Math.Sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
            return new Qd(q.w / n, q.x / n, q.y / n, q.z / n);
        }
    }

    /// <summary>
    /// Runs TissueSim from per-frame torso poses: fixed substeps, pose interpolated (lerp / slerp) between the previous
    /// and the current frame and taken at the end of each substep, leftover time carried to the next frame, teleport
    /// reset, floating origin. Poses are in simulation coordinates.
    /// </summary>
    public sealed class FrameStepper
    {
        public readonly TissueSim Sim;
        public double SubstepRate = 2000;
        public double MaxDeltaTime = 0.05;
        public bool Interpolate = true;
        public double TeleportDistance = 1;
        public double RebaseDistance = 100;

        bool started;
        double acc;              // time owed from earlier frames: the simulation is acc behind the last frame (0 ≤ acc < h)
        V3 prevP, origin;
        Qd prevQ;

        public int LastSubsteps { get; private set; }
        /// <summary>How far the simulation lags the latest frame (s).</summary>
        public double Lag => acc;

        public FrameStepper(TissueSim sim) { Sim = sim; }

        public void Reset() { started = false; }

        /// <summary>Advance by one frame of length deltaTime ending at the given world pose. Returns the substeps taken.</summary>
        public int Advance(V3 position, Qd rotation, double deltaTime)
        {
            V3 cur = position - origin;
            if (cur.Length > RebaseDistance) { Sim.ShiftOrigin(cur); origin = origin + cur; prevP = prevP - cur; cur = V3.Zero; }
            if (!started || (cur - prevP).Length > TeleportDistance)
            {
                Sim.Reset(); prevP = cur; prevQ = rotation; acc = 0; started = true;
            }
            double dt = Math.Min(deltaTime, MaxDeltaTime);
            int n = 0;
            if (dt > 0)
            {
                double rate = Math.Max(SubstepRate, 60), h = 1 / rate;
                int maxSteps = (int)Math.Ceiling(MaxDeltaTime * rate) + 1;
                // substep k ends k·h − acc after the start of this frame
                double tau = h - acc;
                for (; tau <= dt + 1e-9 && n < maxSteps; tau += h)
                {
                    double a = Interpolate ? Math.Min(1, tau / dt) : 1;
                    V3 p = prevP + (cur - prevP) * a;
                    M3 R = (a >= 1 ? rotation : Qd.Slerp(prevQ, rotation, a)).ToM3();
                    Sim.Step(p, R, h);
                    n++;
                }
                acc = dt - (tau - h);   // time after the last substep
                if (acc < 0 || acc >= h) acc = 0;
            }
            prevP = cur; prevQ = rotation;
            LastSubsteps = n;
            return n;
        }
    }

    [Serializable]
    public class TissueParams
    {
        /// <summary>Bounce frequency at the reference size (Hz; scaled by 1/√size). Presets: firm 3.6, standard 2.0, soft 1.5.</summary>
        public double f = 2.0;
        /// <summary>Damping ratio. Presets: firm 0.75, standard 0.5, soft 0.25.</summary>
        public double zeta = 0.5;
        /// <summary>Stiffness ratio along the tissue links (0 = squashes freely, 1 = moves as one).</summary>
        public double linkAx = 0.2;
        /// <summary>Strength multipliers of the upper / septum / inframammary-fold ligaments (0 = none).</summary>
        public double ligUp = 2.15, ligSep = 0, ligImf = 1;

        public TissueParams Clone() => (TissueParams)MemberwiseClone();
    }

    /// <summary>
    /// Rest shape of the breast, measured from a body model by tools/build_mesh.py (index.html: MODELS[i].shape and
    /// .vol), torso-local metres of the simulation, +x side. E: centroid of the breast in front of the chest wall,
    /// rP / rN: its extent on the + / − side of each axis, wallZ / frontZ: chest wall and front of the bust on the
    /// line through E, vol: volume of one breast (cm³; sets the size: mass and frequency).
    /// </summary>
    public sealed class TissueShape
    {
        public V3 E, rP, rN;
        public double wallZ, frontZ, vol;
        /// <summary>Volume quadrature of the breast (+x side): x, y, z (m), weight (m³) per point, at most 512 points.
        /// Null: a grid in the ellipsoid of the extents.</summary>
        public double[] quad;

        public TissueShape Clone() { var c = (TissueShape)MemberwiseClone(); c.quad = quad == null ? null : (double[])quad.Clone(); return c; }

        /// <summary>The first model of index.html (CK_Torso_Clothed), without its quadrature.</summary>
        public static TissueShape Default => new TissueShape
        {
            E = new V3(0.1161, 0.0017, 0.1332), rP = new V3(0.1239, 0.1503, 0.1048), rN = new V3(0.1161, 0.1217, 0.1832),
            wallZ = 0.0898, frontZ = 0.2332, vol = 6160
        };

        /// <summary>From index.html's arrays: shape {E, rP, rN, wallZ, frontZ, vol} and vol = [x, y, z (0.1 mm), weight (mm³), …].</summary>
        public static TissueShape FromModel(double[] e, double[] rp, double[] rn, double wallZ, double frontZ, double vol, int[] volPoints)
        {
            var sh = new TissueShape { E = new V3(e[0], e[1], e[2]), rP = new V3(rp[0], rp[1], rp[2]), rN = new V3(rn[0], rn[1], rn[2]), wallZ = wallZ, frontZ = frontZ, vol = vol };
            if (volPoints != null)
            {
                sh.quad = new double[volPoints.Length];
                for (int i = 0; i < volPoints.Length; i += 4)
                {
                    sh.quad[i] = volPoints[i] * 1e-4; sh.quad[i + 1] = volPoints[i + 1] * 1e-4; sh.quad[i + 2] = volPoints[i + 2] * 1e-4;
                    sh.quad[i + 3] = volPoints[i + 3] * 1e-9;
                }
            }
            return sh;
        }
    }

    /// <summary>User offsets (m) of the ligament attachments and node rest positions: x = outward (mirrored per side), y up, z forward.</summary>
    [Serializable]
    public class AnchorAdjust
    {
        public V3 up, sep, imf, n0, n1, n2;
        public V3 Get(int k) => k switch { 0 => up, 1 => sep, 2 => imf, 3 => n0, 4 => n1, _ => n2 };
        public AnchorAdjust Clone() => (AnchorAdjust)MemberwiseClone();
    }

    public enum LigKind { Up = 0, Sep = 1, Imf = 2 }

    public sealed class Ligament
    {
        public int node;
        public LigKind kind;
        public double share;
        public V3 A;            // attachment, torso-local
        public double l0, kt, xr, Treq, lRest;
        public V3 dir;
        /// <summary>Current tension (N, per unit of the model's mass scale).</summary>
        public double T;
    }

    public sealed class TissueSim
    {
        // ---------- constants (index.html) ----------
        public const double G = 9.81;
        public const double DefaultDt = 1.0 / 2000.0;

        static readonly double[] NODE_Y = { 0.006, 0.0, -0.008 };
        public static readonly double[] NODE_M = { 0.35, 0.40, 0.25 };
        static readonly double[] NODE_WALL = { 4.0, 1.4, 0.7 };
        static readonly double[] NODE_LINK = { 3.0, 2.0 };
        static readonly double[] NODE_VY = { 1.0, 0.35, 0.35 };
        const double LIG_STIFF = 0.65, LIG_LOAD = 0.45;
        // reference attachment / node offsets: up, sep, imf, n0, n1, n2
        static readonly V3[] ANCH_DEF = { new V3(-0.011, 0, -0.05), V3.Zero, new V3(0, 0, 0.031), new V3(0, 0.021, 0.01), V3.Zero, V3.Zero };
        public const double ANCH_LIM = 0.05;
        static readonly double[] AX = { 1.5, 1.0 };
        const double XT = 0.008, XS = 0.03;
        const double STATIC_RATIO = 0.35, TAU_SLOW = 1.5;
        static readonly double[] Z_IN = { 2.0, 1.2, 0.8 }, Z_OUT = { 1.2, 0.6, 0.45 };
        const double WALL_SLIDE = 1.4;
        const double DYN_L = 0.035;
        const double LINK_CMIN = 0.45;
        /// <summary>Lowest eigenvalue of M⁻¹K for the chain (scales stiffness to the target frequency).</summary>
        public static readonly double LAMBDA_MIN = ComputeLambdaMin();

        // ---------- parameters ----------
        public readonly TissueParams P = new TissueParams();
        public readonly AnchorAdjust Adj = new AnchorAdjust();
        /// <summary>Reference volume of the size scaling (cm³): Size = cbrt(vol / VolRef).</summary>
        public const double VolRef = 731;

        // ---------- derived shape (updateShape) ----------
        /// <summary>The rest shape (a copy). Setting it rebuilds the support and resets the motion (index.html setModel).</summary>
        public TissueShape Shape { get => shape.Clone(); set { shape = (value ?? TissueShape.Default).Clone(); ShapeVersion++; UpdateShape(); Reset(); } }
        /// <summary>Changes whenever Shape is set.</summary>
        public int ShapeVersion { get; private set; }
        /// <summary>Volume quadrature of the current shape (null: the extents' ellipsoid); not a copy, do not modify.</summary>
        public double[] ShapeQuad => shape.quad;
        public V3 ShapeE { get; private set; }
        public V3 ShapeRP { get; private set; }
        public V3 ShapeRN { get; private set; }
        public double WallZ { get; private set; }
        public double FrontZ { get; private set; }
        public double ShapeVol { get; private set; }
        public double Proj { get; private set; }
        /// <summary>Linear size relative to the reference volume (cube root of the volume ratio).</summary>
        public double Size { get; private set; } = 1;
        readonly double[] nodeZ = { -0.03, 0.04, 0.075 };
        TissueShape shape = TissueShape.Default;

        // ---------- state ----------
        public sealed class Node
        {
            public V3 p, v, pa, u, w;   // world position / velocity, anchor-base position, torso-local displacement / relative velocity
        }

        public sealed class Side
        {
            public int s;                         // −1 / +1
            public M3 Q;
            public bool init;
            public double early, mid, late; // upper surface pulse in metres
            public string supKey = "";
            public readonly Node[] n = { new Node(), new Node(), new Node() };
            public readonly V3[] wall = new V3[3], link = new V3[2], wall2 = new V3[3], link2 = new V3[2];
            public Ligament[] lig = Array.Empty<Ligament>();
            public readonly V3[] f0 = new V3[3];
            public readonly V3[] anchors = new V3[3];
            public V3[] anchPt = new V3[3];       // ligament attachments (torso-local): up, sep, imf
            // per-step caches (rebuilt with the support / when ω, dt or ζ change): node rest and base points, spring constants
            internal readonly V3[] rest = new V3[3], restBase = new V3[3];
            internal Prm prm; internal double prmOm = double.NaN, prmDt = double.NaN, prmZeta = double.NaN;
        }

        public readonly Side[] B;

        // torso pose of the step being computed
        V3 torsoP; M3 torsoR = M3.Identity;

        internal struct Prm { public double kInf, k1, k2, alpha, alpha2, cv; }

        public TissueSim()
        {
            B = new Side[2];
            for (int i = 0; i < 2; i++)
            {
                int s = i == 0 ? -1 : 1;
                B[i] = new Side { s = s, Q = M3.Rot(0, -0.1, s * 0.1) };
            }
            UpdateShape();
        }

        /// <summary>Forget the motion state; the next step starts at rest on the anchors.</summary>
        public void Reset()
        {
            foreach (var b in B)
            {
                b.init = false;
                b.early = b.mid = b.late = 0;
                for (int i = 0; i < 3; i++) { b.wall[i] = V3.Zero; b.wall2[i] = V3.Zero; b.n[i].v = V3.Zero; b.n[i].u = V3.Zero; b.n[i].w = V3.Zero; }
                for (int j = 0; j < 2; j++) { b.link[j] = V3.Zero; b.link2[j] = V3.Zero; }
            }
        }

        /// <summary>Move the world origin by −delta (floating-origin rebasing): exact, the physics only sees differences.</summary>
        public void ShiftOrigin(V3 delta)
        {
            foreach (var b in B)
                for (int i = 0; i < 3; i++) { b.n[i].p -= delta; b.n[i].pa -= delta; b.anchors[i] -= delta; }
        }

        // ---------- geometry helpers ----------
        public double EffFreq => P.f / Math.Sqrt(Size);
        public V3 RestLocal(int s) => new V3(s * ShapeE.x, ShapeE.y, WallZ);
        V3 AnchTot(int k) => ANCH_DEF[k] + Adj.Get(k);
        public V3 NodeOff(int s, int i) { var a = AnchTot(3 + i); return new V3(s * a.x, a.y, a.z); }
        public V3 NodeRest(int s, int i)
        {
            V3 c = RestLocal(s), o = NodeOff(s, i);
            return new V3(c.x + o.x, c.y + NODE_Y[i] + o.y, c.z + nodeZ[i] + o.z);
        }
        public double NodeZ(int i) => nodeZ[i];
        public double NodeY(int i) => NODE_Y[i];

        /// <summary>Displacement of a node from the fitted rest geometry, torso-local — what the renderer's warp consumes (uL / uR).</summary>
        public V3 Displacement(int side, int node) => B[side].n[node].u + NodeOff(B[side].s, node);

        void UpdateShape()
        {
            ShapeE = shape.E; ShapeRP = shape.rP; ShapeRN = shape.rN;
            WallZ = shape.wallZ; FrontZ = shape.frontZ; ShapeVol = shape.vol;
            Proj = FrontZ - WallZ;
            // mass grows with volume: frequency ∝ 1/√size (EffFreq), stretch limits ∝ size
            Size = Math.Cbrt(ShapeVol / VolRef);
            nodeZ[0] = -0.03; nodeZ[1] = 0.4 * Proj; nodeZ[2] = 0.75 * Proj;
        }

        // ---------- ligaments ----------
        static double LigT(double kt, double xr, double x)
        {
            if (x <= 0) return 0;
            double T = x < XT ? kt * x * x / (2 * XT) : kt * (x - XT / 2);
            if (x > xr) { double e = x - xr; T += kt * e * e / XS; }
            return T;
        }

        double LigMult(LigKind k) => k == LigKind.Up ? P.ligUp : k == LigKind.Sep ? P.ligSep : P.ligImf;

        void BuildSupport(Side b, double ks)
        {
            int s = b.s; V3 c = RestLocal(s);
            var rest0 = new V3[3]; var rest = new V3[3];
            for (int i = 0; i < 3; i++) { rest0[i] = new V3(c.x, c.y + NODE_Y[i], c.z + nodeZ[i]); rest[i] = NodeRest(s, i); }
            double dz1 = nodeZ[1], dz2 = nodeZ[2] - 0.035;
            var bas = new V3[]
            {
                new V3(c.x - s * 0.015, c.y + 0.105, c.z - 0.025 + 0.5 * (dz1 + dz2)),
                new V3(c.x, c.y + 0.02, c.z - 0.075 + dz2),
                new V3(c.x, c.y - 0.075, c.z - 0.035 + dz1),
            };
            var pt = new V3[3];
            for (int k = 0; k < 3; k++) { var a = AnchTot(k); pt[k] = new V3(bas[k].x + s * a.x, bas[k].y + a.y, bas[k].z + a.z); }
            b.anchPt = pt;
            for (int i = 0; i < 3; i++) { b.rest[i] = rest[i]; b.restBase[i] = rest0[i]; }

            var defs = new (int node, LigKind kind, double share)[]
            {
                (1, LigKind.Up, LIG_LOAD), (2, LigKind.Up, LIG_LOAD), (2, LigKind.Sep, 0), (1, LigKind.Imf, 0)
            };
            var lig = new Ligament[defs.Length];
            for (int d = 0; d < defs.Length; d++)
            {
                var (node, kind, share) = defs[d];
                var l = new Ligament { node = node, kind = kind, share = share, A = pt[(int)kind] };
                V3 v = l.A - rest[node]; double lRest = v.Length;
                if (lRest < 0.01) { v = v * (0.01 / Math.Max(lRest, 1e-6)); lRest = 0.01; }
                V3 dir = v * (1 / lRest);
                double W = NODE_M[node] * G;
                V3 v0 = bas[(int)kind] - rest0[node], dir0 = v0 * (1 / v0.Length);
                double kt, Treq;
                if (kind == LigKind.Up) { kt = LIG_STIFF * ks * NODE_WALL[node] / Math.Max(dir0.y * dir0.y, 0.3); Treq = share * W / Math.Max(dir0.y, 0.3); }
                else if (kind == LigKind.Sep) { kt = 0.3 * ks * NODE_WALL[node]; Treq = 0.15 * W; }
                else { kt = 0.4 * ks * NODE_WALL[node]; Treq = 0; }
                double mult = LigMult(kind);
                kt *= mult;
                if (mult <= 0) Treq = 0;
                double xr, l0;
                if (Treq > 0)
                {
                    xr = Treq / kt >= XT / 2 ? Treq / kt + XT / 2 : Math.Sqrt(2 * XT * Treq / kt);
                    if (xr > 0.7 * lRest) { xr = 0.7 * lRest; Treq = LigT(kt, xr, xr); }
                    l0 = lRest - xr;
                }
                else { xr = 0.02; l0 = lRest + 0.003; }
                l.l0 = l0; l.kt = kt; l.xr = xr; l.Treq = Treq; l.T = Treq; l.dir = dir; l.lRest = lRest;
                lig[d] = l;
            }
            for (int i = 0; i < 3; i++)
            {
                V3 f = new V3(0, -NODE_M[i] * G, 0);
                foreach (var l in lig) if (l.node == i) f = f + l.dir * l.Treq;
                b.f0[i] = -f;
            }
            b.lig = lig;
        }

        V3 LigForce(Side b, Ligament l, in Prm prm)
        {
            var n = b.n[l.node];
            V3 pos = b.rest[l.node] + n.u;
            V3 v = l.A - pos; double len = v.Length; V3 dir = v * (1 / len);
            double x = len - l.l0;
            if (x <= 0) { l.T = 0; return V3.Zero; }
            double ldot = -V3.Dot(dir, n.w);
            l.T = Math.Max(0, LigT(l.kt, l.xr, x) + prm.cv * l.kt * ldot);
            return dir * l.T;
        }

        // ---------- viscoelastic springs ----------
        Prm TissuePrm(double om, double dt)
        {
            double zM = Math.Min(0.6 * P.zeta, 0.25);
            double k1 = 4 * zM, kInf = STATIC_RATIO, k2 = Math.Max(0, 1 - kInf - k1 / 2);
            return new Prm { kInf = kInf, k1 = k1, k2 = k2, alpha = 1 - Math.Exp(-dt * om), alpha2 = 1 - Math.Exp(-dt / TAU_SLOW), cv = 2 * (P.zeta - zM) / om };
        }

        static double SStep(double a, double b, double x) { double t = Math.Min(1, Math.Max(0, (x - a) / (b - a))); return t * t * (3 - 2 * t); }

        V3 WallForce(Side b, int i, double k, in Prm prm)
        {
            var n = b.n[i];
            V3 st = b.wall[i], st2 = b.wall2[i];
            V3 e = b.Q.MulT(n.u), ed = b.Q.MulT(n.w);
            double L = 0.07 * Size;
            double nl = 1 + 3 * V3.Dot(e, e) / (L * L);
            double az = Z_IN[i] + (Z_OUT[i] - Z_IN[i]) * SStep(-0.003, 0.003, e.z);
            V3 ax = new V3(AX[0], NODE_VY[i], az);
            V3 d = e - st2;
            double kd = prm.k2 + prm.kInf * 4 * V3.Dot(d, d) / (DYN_L * DYN_L * Size * Size);
            // per axis (written out: Mono does not inline the V3 indexer)
            st.x += (e.x - st.x) * prm.alpha; st2.x += (e.x - st2.x) * prm.alpha2;
            st.y += (e.y - st.y) * prm.alpha; st2.y += (e.y - st2.y) * prm.alpha2;
            st.z += (e.z - st.z) * prm.alpha; st2.z += (e.z - st2.z) * prm.alpha2;
            V3 f = new V3(
                -k * ax.x * (prm.kInf * nl * e.x + prm.k1 * (e.x - st.x) + kd * (e.x - st2.x) + prm.cv * ed.x),
                -k * ax.y * (prm.kInf * nl * e.y + prm.k1 * (e.y - st.y) + kd * (e.y - st2.y) + prm.cv * ed.y),
                -k * ax.z * (prm.kInf * nl * e.z + prm.k1 * (e.z - st.z) + kd * (e.z - st2.z) + prm.cv * ed.z));
            b.wall[i] = st; b.wall2[i] = st2;
            return b.Q.Mul(f);
        }

        V3 LinkForce(Side b, int j, double k, in Prm prm)
        {
            V3 st = b.link[j], st2 = b.link2[j];
            V3 e = b.n[j + 1].u - b.n[j].u, ed = b.n[j + 1].w - b.n[j].w;
            V3 r0 = new V3(0, NODE_Y[j + 1] - NODE_Y[j], nodeZ[j + 1] - nodeZ[j]);
            double l0 = r0.Length; V3 ax = r0 * (1 / l0);
            double L = 0.05 * Size, nl = 1 + 3 * V3.Dot(e, e) / (L * L);
            st2.x += (e.x - st2.x) * prm.alpha2; st.x += (e.x - st.x) * prm.alpha;
            st2.y += (e.y - st2.y) * prm.alpha2; st.y += (e.y - st.y) * prm.alpha;
            st2.z += (e.z - st2.z) * prm.alpha2; st.z += (e.z - st.z) * prm.alpha;
            V3 f = new V3(
                -k * (prm.kInf * nl * e.x + prm.k1 * (e.x - st.x) + prm.k2 * (e.x - st2.x) + prm.cv * ed.x),
                -k * (prm.kInf * nl * e.y + prm.k1 * (e.y - st.y) + prm.k2 * (e.y - st2.y) + prm.cv * ed.y),
                -k * (prm.kInf * nl * e.z + prm.k1 * (e.z - st.z) + prm.k2 * (e.z - st2.z) + prm.cv * ed.z));
            b.link[j] = st; b.link2[j] = st2;
            f = f - ax * ((1 - P.linkAx) * V3.Dot(f, ax));
            double cmp = -V3.Dot(e, ax) - (1 - LINK_CMIN) * l0;
            if (cmp > 0) f = f + ax * (k * 4 * cmp * (1 + cmp / (0.05 * l0)));
            return f;
        }

        string SupportKey()
        {
            var sb = new System.Text.StringBuilder();
            sb.Append(P.f.ToString("R")).Append('|').Append(ShapeVersion).Append('|').Append(P.ligUp.ToString("R")).Append('|')
              .Append(P.ligSep.ToString("R")).Append('|').Append(P.ligImf.ToString("R"));
            for (int k = 0; k < 6; k++) { var a = Adj.Get(k); sb.Append('|').Append(a.x.ToString("R")).Append(',').Append(a.y.ToString("R")).Append(',').Append(a.z.ToString("R")); }
            return sb.ToString();
        }

        // cached key so the string is built only when a parameter actually changed
        double kf = double.NaN, ku = double.NaN, ksp = double.NaN, ki = double.NaN;
        int kv = -1;
        V3 ka0, ka1, ka2, ka3, ka4, ka5; string cachedKey = "";
        string CurrentKey()
        {
            if (P.f != kf || ShapeVersion != kv || P.ligUp != ku || P.ligSep != ksp || P.ligImf != ki ||
                !Eq(Adj.up, ka0) || !Eq(Adj.sep, ka1) || !Eq(Adj.imf, ka2) || !Eq(Adj.n0, ka3) || !Eq(Adj.n1, ka4) || !Eq(Adj.n2, ka5))
            {
                kf = P.f; kv = ShapeVersion; ku = P.ligUp; ksp = P.ligSep; ki = P.ligImf;
                ka0 = Adj.up; ka1 = Adj.sep; ka2 = Adj.imf; ka3 = Adj.n0; ka4 = Adj.n1; ka5 = Adj.n2;
                cachedKey = SupportKey();
            }
            return cachedKey;
        }
        static bool Eq(V3 a, V3 b) => a.x == b.x && a.y == b.y && a.z == b.z;

        // ---------- stepping ----------
        void StepTissue(Side b, double dt)
        {
            M3 R = torsoR;
            double om = 2 * Math.PI * EffFreq * (b.s > 0 ? 1.03 : 1);
            double ks = om * om / LAMBDA_MIN;
            if (om != b.prmOm || dt != b.prmDt || P.zeta != b.prmZeta) { b.prm = TissuePrm(om, dt); b.prmOm = om; b.prmDt = dt; b.prmZeta = P.zeta; }
            Prm prm = b.prm;
            string key = CurrentKey();
            if (b.supKey != key) { BuildSupport(b, ks); b.supKey = key; }
            for (int i = 0; i < 3; i++)
            {
                var n = b.n[i];
                V3 anchor = torsoP + R.Mul(b.rest[i]);
                V3 aBase = torsoP + R.Mul(b.restBase[i]);
                if (!b.init) { n.p = anchor; n.pa = aBase; n.v = V3.Zero; }
                V3 va = (aBase - n.pa) * (1 / dt); n.pa = aBase;
                n.u = R.MulT(n.p - anchor); n.w = R.MulT(n.v - va);
                b.anchors[i] = anchor;
            }
            // Match stepTissue's velocity-driven delay line in index.html.
            double speed = b.n[2].w.y - b.n[0].w.y;
            double drive = 0.009 * Math.Tanh(speed / 0.45);
            double lag = 1 - Math.Exp(-dt / 0.032);
            b.early += (drive - b.early) * (1 - Math.Exp(-dt / 0.014));
            b.mid += (b.early - b.mid) * lag;
            b.late += (b.mid - b.late) * lag;
            b.init = true;
            Span<V3> F = stackalloc V3[3];
            for (int i = 0; i < 3; i++) F[i] = WallForce(b, i, NODE_WALL[i] * ks, prm);
            for (int j = 0; j < 2; j++)
            {
                V3 f = LinkForce(b, j, NODE_LINK[j] * ks, prm);
                F[j + 1] = F[j + 1] + f; F[j] = F[j] - f;
            }
            foreach (var l in b.lig) F[l.node] = F[l.node] + LigForce(b, l, prm);
            for (int i = 0; i < 3; i++) F[i] = F[i] + b.f0[i];
            double gIn = Math.Max(0, R.m5 * G);
            if (gIn > 0) for (int i = 0; i < 3; i++) { var fi = F[i]; fi.x += b.s * WALL_SLIDE * NODE_M[i] * gIn; F[i] = fi; }
            for (int i = 0; i < 3; i++)
            {
                var n = b.n[i];
                V3 acc = R.Mul(F[i]) * (1 / NODE_M[i]) + new V3(0, -G, 0);
                n.v = n.v + acc * dt;
                n.p = n.p + n.v * dt;
                n.u = R.MulT(n.p - b.anchors[i]);
            }
        }

        /// <summary>Apply the current parameters without stepping (rest shape, ligaments): for editor previews.</summary>
        public void Prepare()
        {
            string key = CurrentKey();
            foreach (var b in B)
            {
                if (b.supKey == key) continue;
                double om = 2 * Math.PI * EffFreq * (b.s > 0 ? 1.03 : 1);
                BuildSupport(b, om * om / LAMBDA_MIN); b.supKey = key;
            }
        }

        /// <summary>Advance both sides by dt with the torso at the given pose (the pose at the END of the step).</summary>
        public void Step(V3 torsoPosition, M3 torsoRotation, double dt)
        {
            torsoP = torsoPosition; torsoR = torsoRotation;
            StepTissue(B[0], dt);
            StepTissue(B[1], dt);
        }

        // ---------- setup ----------
        static double[,] Inv3(double[,] A)
        {
            double a = A[0, 0], b = A[0, 1], c = A[0, 2], d = A[1, 0], e = A[1, 1], f = A[1, 2], g = A[2, 0], h = A[2, 1], i = A[2, 2];
            double A0 = e * i - f * h, B0 = -(d * i - f * g), C0 = d * h - e * g, det = a * A0 + b * B0 + c * C0;
            return new double[,]
            {
                { A0 / det, -(b * i - c * h) / det, (b * f - c * e) / det },
                { B0 / det, (a * i - c * g) / det, -(a * f - c * d) / det },
                { C0 / det, -(a * h - b * g) / det, (a * e - b * d) / det }
            };
        }

        static double ComputeLambdaMin()
        {
            double[] w = NODE_WALL, l = NODE_LINK;
            double[] s = { Math.Sqrt(NODE_M[0]), Math.Sqrt(NODE_M[1]), Math.Sqrt(NODE_M[2]) };
            double[,] K = { { w[0] + l[0], -l[0], 0 }, { -l[0], w[1] + l[0] + l[1], -l[1] }, { 0, -l[1], w[2] + l[1] } };
            var Ks = new double[3, 3];
            for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) Ks[i, j] = K[i, j] / (s[i] * s[j]);
            var Ai = Inv3(Ks);
            double[] x = { 1, 1, 1 }; double lam = 1;
            for (int it = 0; it < 80; it++)
            {
                double y0 = Ai[0, 0] * x[0] + Ai[0, 1] * x[1] + Ai[0, 2] * x[2];
                double y1 = Ai[1, 0] * x[0] + Ai[1, 1] * x[1] + Ai[1, 2] * x[2];
                double y2 = Ai[2, 0] * x[0] + Ai[2, 1] * x[1] + Ai[2, 2] * x[2];
                lam = Math.Sqrt(y0 * y0 + y1 * y1 + y2 * y2);
                x[0] = y0 / lam; x[1] = y1 / lam; x[2] = y2 / lam;
            }
            return 1 / lam;
        }
    }
}
