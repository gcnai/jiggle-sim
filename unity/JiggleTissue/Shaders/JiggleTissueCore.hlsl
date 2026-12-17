// Shape side of jiggle-sim for the GPU: a line-by-line copy of Runtime/TissueWarp.cs (DField, DepthScale,
// ForwardNewton, RestDistance, SideDeform, DeformVertex with computed or mesh masks, the volume term). No Unity includes, so the vertex shader, the
// volume compute shader and the test kernel share it.
// Simulation coordinates: torso frame, x = the character's LEFT, y up, z forward, metres of the simulation model.
#ifndef JIGGLE_TISSUE_CORE_INCLUDED
#define JIGGLE_TISSUE_CORE_INCLUDED

#define JT_ZW (-0.01)          // ramp start, behind the chest wall
#define JT_WR 0.012            // ramp rounding
#define JT_KAPPA 0.8           // near the chest wall, outward motion ≤ KAPPA × distance from the wall (soft)
#define JT_DIVSTEP 0.006       // finite-difference step of the depth stretch (part of the model)
#define JT_BASE_SLIDE 0.5      // BASE_SLIDE
#ifndef JT_NEWTON_ITERATIONS
#define JT_NEWTON_ITERATIONS 3
#endif
#define JT_NEWTON_H 5e-5
#define JT_MASK_GRAD_H 1e-4
static const float JT_S0 = 0.99916597;   // depth scale at rest: cbrt(1 − 0.25·sqrt(1e-4))

struct JT_Shape
{
    float3 E;              // breast centroid (+x side): centre of the volume correction and of the mask ellipsoid
    float3 RP, RN;         // extents on the + / − side of each shape-frame axis (mask ellipsoid)
    float3 R0, R1, R2;     // rows of the shape-frame → torso rotation
    float zf;              // front of the field (proj + 0.01)
};

struct JT_Side
{
    float s;               // −1 (character's right) / +1 (left)
    float3 c;              // chest-wall reference
    float2 pulse;           // early / delayed upper surface displacement
    float3 a, b, f;        // displacement of the base / middle / front node
    float3 k;              // volume correction: stretch axis (mirrored rest space)
    float w;               //   and cross-section scale
};

// ---------- displacement field ----------
float JT_Softplus(float x, float w) { return max(x, 0.0) + w * log(1.0 + exp(-abs(x) / w)); }
float JT_Ramp(float z, float zf) { return (JT_Softplus(z - JT_ZW, JT_WR) - JT_Softplus(z - zf, JT_WR)) / (zf - JT_ZW); }
float JT_InvLogistic(float x) { return 1.0 / (1.0 + exp(clamp(x, -80.0, 80.0))); }   // 1 / (1 + eˣ)
float JT_Fy(float y) { return (0.85 + 0.25 * JT_InvLogistic(y / 0.025)) * (1.0 - 0.3 * JT_InvLogistic(-(y - 0.1) / 0.03)); }

// z: deformed-space depth relative to the chest-wall reference (the ramp is taken here). Near the chest wall the
// tissue moves outward by at most KAPPA × its distance from the wall (soft limit): without it a breast pulled far
// out (deep bow: the front moves out by more than the tissue's depth) folds the warp near the wall (∂d_z/∂z > 1)
// and the forward map has no solution there.
float3 JT_Combine(float z, float fy, float3 a, float3 b, float3 c, float zf)
{
    float r = JT_Ramp(z, zf), h = 2.0 * r * (1.0 - r);
    float3 d = (r * c + h * (b - 0.6 * c) + (1.0 - r) * JT_BASE_SLIDE * float3(a.xy, 0.0)) * fy;
    float m = length(d) / 0.09;
    d /= sqrt(sqrt(1.0 + m * m * m * m));
    if (d.z > 0.0) { float u = d.z / (JT_KAPPA * JT_Softplus(z - JT_ZW, JT_WR)); d.z /= sqrt(sqrt(1.0 + u * u * u * u)); }
    return d;
}

float JT_ScaleFrom(float dz, float dz2)
{
    float div = (dz2 - dz) / JT_DIVSTEP;
    div = 0.75 * div - 0.25 * sqrt(div * div + 1e-4);
    return pow(clamp(1.0 + div, 0.6, 1.7), 1.0 / 3.0);
}

// warp part of the inverse map, relative to c: (q − d(q)) · s(q) / S0
float3 JT_WarpRel(float3 q, JT_Side st, float zf)
{
    float fy = JT_Fy(q.y);
    float3 d = JT_Combine(q.z, fy, st.a, st.b, st.f, zf);
    float s = JT_ScaleFrom(d.z, JT_Combine(q.z + JT_DIVSTEP, fy, st.a, st.b, st.f, zf).z);
    return (q - d) * (s / JT_S0);
}

// solve [c0 c1 c2] · x = b
float3 JT_Solve3(float3 c0, float3 c1, float3 c2, float3 b)
{
    float3 x01 = cross(c1, c2), x12 = cross(c2, c0), x20 = cross(c0, c1);
    return float3(dot(b, x01), dot(b, x12), dot(b, x20)) / dot(c0, x01);
}

float3 JT_VolJ(float3 col, JT_Side st)
{
    float3 m = col; m.x *= st.s;
    float3 o = m * st.w + st.k * ((1.0 - st.w) * dot(st.k, m));
    o.x *= st.s;
    return o;
}

// forward map rest → deformed (torso coordinates); g0..g2: columns of the inverse map's Jacobian
float3 JT_ForwardNewton(float3 x, JT_Side st, JT_Shape sh, out float3 g0, out float3 g1, out float3 g2)
{
    float3 e = x; e.x *= st.s;
    float3 v = e - sh.E;
    float al = dot(v, st.k);
    v = al * st.k + (v - al * st.k) / st.w;
    e = sh.E + v; e.x *= st.s;
    float3 r = e - st.c;
    float fy0 = JT_Fy(r.y);
    float3 d0 = JT_Combine(r.z, fy0, st.a, st.b, st.f, sh.zf);
    float s0 = JT_ScaleFrom(d0.z, JT_Combine(r.z + JT_DIVSTEP, fy0, st.a, st.b, st.f, sh.zf).z);
    float3 q = r * (JT_S0 / s0) + d0;
    float3 c0 = float3(1, 0, 0), c1 = float3(0, 1, 0), c2 = float3(0, 0, 1);
    const float h = JT_NEWTON_H;
    [loop] for (int i = 0; i < JT_NEWTON_ITERATIONS; i++)
    {
        float3 H = JT_WarpRel(q, st, sh.zf);
        c0 = (JT_WarpRel(q + float3(h, 0, 0), st, sh.zf) - H) / h;
        c1 = (JT_WarpRel(q + float3(0, h, 0), st, sh.zf) - H) / h;
        c2 = (JT_WarpRel(q + float3(0, 0, h), st, sh.zf) - H) / h;
        q -= JT_Solve3(c0, c1, c2, H - r);
    }
    g0 = JT_VolJ(c0, st); g1 = JT_VolJ(c1, st); g2 = JT_VolJ(c2, st);
    return q + st.c;
}

// ---------- mask ----------
float JT_SdEll(float3 p, float3 r)
{
    float k0 = length(p / r), k1 = length(p / (r * r)) + 1e-6;
    return k0 * (k0 - 1.0) / k1;
}

float JT_RestDistance(float3 x, float s, JT_Shape sh)
{
    float3 e = x; e.x *= s;
    float3 v = e - sh.E;
    float3 l = v.x * sh.R0 + v.y * sh.R1 + v.z * sh.R2;           // Rotᵀ v
    float3 t = float3(JT_InvLogistic(-l.x / 0.015), JT_InvLogistic(-l.y / 0.015), JT_InvLogistic(-l.z / 0.015));
    return JT_SdEll(l, lerp(sh.RN, sh.RP, t));
}

// the forward-map displacement dx of one side and J_F − I (columns f0..f2) (TissueWarp.SideDeform)
void JT_SideDeform(float3 x, JT_Side st, JT_Shape sh, out float3 dx, out float3 f0, out float3 f1, out float3 f2)
{
    float3 g0, g1, g2;
    float3 y = JT_ForwardNewton(x, st, sh, g0, g1, g2);
    dx = y - x;
    float3 r0 = cross(g1, g2), r1 = cross(g2, g0), r2 = cross(g0, g1);
    float idet = 1.0 / dot(g0, r0);
    r0 *= idet; r1 *= idet; r2 *= idet;
    f0 = float3(r0.x - 1.0, r1.x, r2.x); f1 = float3(r0.y, r1.y - 1.0, r2.y); f2 = float3(r0.z, r1.z, r2.z - 1.0);

    // Same compact profile and Jacobian as upperRipple in the WebGL vertex shader.
    float3 r = x - st.c;
    float2 pulse = st.pulse;
    // Rise from the front, then fade above the attachment. The side mask also
    // tapers toward the clavicle. Project along the upper slope (up and back)
    // so the delayed pulse reaches the wall even where height barely changes.
    float h = clamp((r.y - 0.060) / 0.070, -1.0, 0.0) + clamp((r.y - 0.135) / 0.070, 0.0, 1.0);
    float l = r.x / 0.115;
    float u = max(0.0, 1.0 - h*h);
    float v = max(0.0, 1.0 - l*l);
    float t = clamp((0.65*r.y - 0.76*r.z + 0.055) / 0.140, 0.0, 1.0);
    float3 front = float3(0.0, 0.0, pulse.x);
    float3 change = float3(0.0, 0.72, 0.69)*pulse.y - front;
    float3 wave = front + change*(t*t*(3.0 - 2.0*t));
    float3 slope = change*(u*u*v*v*6.0*t*(1.0 - t) / 0.140);
    float3 rx = wave*(-4.0*l*v*u*u / 0.115);
    float3 ry = wave*(-4.0*h*u*v*v / 0.070) + slope*0.65;
    float3 rz = slope*(-0.76);
    dx += wave*(u*u*v*v);
    f0 += rx;
    f1 += ry;
    f2 += rz;
}

// one side's part of the deformation (TissueWarp.SideTerm): mask m (× vmask) and its gradient, the forward-map
// displacement dx and J_F − I (columns f0..f2). False (m = 0) outside the side's mask.
bool JT_SideTerm(float3 x, JT_Side st, JT_Shape sh, float vmask, float expand, float blend,
                 out float m, out float3 gm, out float3 dx, out float3 f0, out float3 f1, out float3 f2)
{
    m = 0; gm = float3(0, 0, 0); dx = float3(0, 0, 0); f0 = float3(0, 0, 0); f1 = float3(0, 0, 0); f2 = float3(0, 0, 0);
    float sd = JT_RestDistance(x, st.s, sh);
    float u = (sd - expand) / blend;
    bool active = u < 1.0 && vmask > 0.0;
    [branch] if (active)
    {
        float uc = saturate(u);
        m = (1.0 - uc * uc * (3.0 - 2.0 * uc)) * vmask;
        float gk = (u > 0.0 && u < 1.0) ? -6.0 * u * (1.0 - u) / blend * vmask : 0.0;
        [branch] if (gk != 0.0)
        {
            const float hg = JT_MASK_GRAD_H;
            gm = float3(JT_RestDistance(x + float3(hg, 0, 0), st.s, sh) - sd,
                        JT_RestDistance(x + float3(0, hg, 0), st.s, sh) - sd,
                        JT_RestDistance(x + float3(0, 0, hg), st.s, sh) - sd) * (gk / hg);
        }
        JT_SideDeform(x, st, sh, dx, f0, f1, f2);
    }
    return active;
}

// the blend of the two sides (TissueWarp.Blend). The sides are combined as a union, not a sum:
// w0 = m0 (1 − m1/2), w1 = m1 (1 − m0/2). The normal is cofactor(J) n, the tangent J t.
void JT_Blend(inout float3 p, inout float3 n, inout float3 t, float m0, float3 gm0, float3 dx0, float3 f00, float3 f01, float3 f02,
              float m1, float3 gm1, float3 dx1, float3 f10, float3 f11, float3 f12)
{
    float3 x = p;
    float w0 = m0 * (1.0 - 0.5 * m1), w1 = m1 * (1.0 - 0.5 * m0);
    float3 gw0 = gm0 * (1.0 - 0.5 * m1) - gm1 * (0.5 * m0), gw1 = gm1 * (1.0 - 0.5 * m0) - gm0 * (0.5 * m1);
    float3 j0 = float3(1, 0, 0) + f00 * w0 + f10 * w1 + dx0 * gw0.x + dx1 * gw1.x;
    float3 j1 = float3(0, 1, 0) + f01 * w0 + f11 * w1 + dx0 * gw0.y + dx1 * gw1.y;
    float3 j2 = float3(0, 0, 1) + f02 * w0 + f12 * w1 + dx0 * gw0.z + dx1 * gw1.z;
    p = x + dx0 * w0 + dx1 * w1;
    float3 c0 = cross(j1, j2), c1 = cross(j2, j0), c2 = cross(j0, j1);
    float3 nn = c0 * n.x + c1 * n.y + c2 * n.z;   // cofactor(J) n: normal of the mapped tangent plane, mapped orientation
    n = normalize(nn);
    t = normalize(j0 * t.x + j1 * t.y + j2 * t.z);
}

// Deform a vertex given in simulation coordinates (TissueWarp.DeformVertex). The sides are combined as a union,
// not a sum: w0 = m0 (1 − m1/2), w1 = m1 (1 − m0/2). Returns false (and changes nothing) outside both masks.
bool JT_DeformSim(inout float3 p, inout float3 n, inout float3 t, float vmask, JT_Shape sh, JT_Side s0, JT_Side s1, float expand, float blend)
{
    float3 x = p;
    float m0, m1; float3 gm0, gm1, dx0, dx1, f00, f01, f02, f10, f11, f12;
    bool a0 = JT_SideTerm(x, s0, sh, vmask, expand, blend, m0, gm0, dx0, f00, f01, f02);
    bool a1 = JT_SideTerm(x, s1, sh, vmask, expand, blend, m1, gm1, dx1, f10, f11, f12);
    if (!a0 && !a1) return false;
    JT_Blend(p, n, t, m0, gm0, dx0, f00, f01, f02, m1, gm1, dx1, f10, f11, f12);
    return true;
}

// Deform a vertex with masks from the mesh (TissueWarp.DeformVertex with masks, index.html's vertex shader):
// m0 / m1 the masks of side 0 / 1, gm0 / gm1 their surface gradients (simulation coordinates).
bool JT_DeformSimMasks(inout float3 p, inout float3 n, inout float3 t, JT_Shape sh, JT_Side s0, JT_Side s1,
                       float m0, float3 gm0, float m1, float3 gm1)
{
    if (m0 <= 0.0 && m1 <= 0.0) return false;
    float3 x = p, dx0 = 0, dx1 = 0, f00 = 0, f01 = 0, f02 = 0, f10 = 0, f11 = 0, f12 = 0;
    // A side whose mask is 0 here is not evaluated (dx = 0), but its mask gradient is kept: it still enters the other
    // side's weight gradient, ∇w₁ = ∇m₁(1 − m₀/2) − ∇m₀·m₁/2 (as index.html).
    m0 = max(m0, 0.0); m1 = max(m1, 0.0);
    [branch] if (m0 > 0.0) JT_SideDeform(x, s0, sh, dx0, f00, f01, f02);
    [branch] if (m1 > 0.0) JT_SideDeform(x, s1, sh, dx1, f10, f11, f12);
    JT_Blend(p, n, t, m0, gm0, dx0, f00, f01, f02, m1, gm1, dx1, f10, f11, f12);
    return true;
}

// ---------- volume correction (index.html volumeJS; the depth scale is NOT divided by S0 here) ----------
// One quadrature point: 1 / max(|det ∂R/∂q|, 0.2) at the deformed point q of rest point R (relative to c).
float JT_VolumeTerm(float3 R, float3 a, float3 b, float3 c, float zf, int iterations)
{
    float3 q = R, d = 0;
    float s = 1, fy = 1;
    [loop] for (int it = 0; it <= iterations; it++)
    {
        fy = JT_Fy(q.y);
        d = JT_Combine(q.z, fy, a, b, c, zf);
        s = JT_ScaleFrom(d.z, JT_Combine(q.z + JT_DIVSTEP, fy, a, b, c, zf).z);
        if (it < iterations) q = R / s + d;
    }
    float3 o = (q - d) * s;
    const float hh = 1e-3;
    float3 J0 = ((q + float3(hh, 0, 0) - d) * s - o) / hh;
    float fyy = JT_Fy(q.y + hh);
    float3 dy = JT_Combine(q.z, fyy, a, b, c, zf);
    float sy = JT_ScaleFrom(dy.z, JT_Combine(q.z + JT_DIVSTEP, fyy, a, b, c, zf).z);
    float3 J1 = ((q + float3(0, hh, 0) - dy) * sy - o) / hh;
    float3 dz = JT_Combine(q.z + hh, fy, a, b, c, zf);
    float sz = JT_ScaleFrom(dz.z, JT_Combine(q.z + hh + JT_DIVSTEP, fy, a, b, c, zf).z);
    float3 J2 = ((q + float3(0, 0, hh) - dz) * sz - o) / hh;
    return 1.0 / max(abs(dot(J0, cross(J1, J2))), 0.2);
}

#endif
