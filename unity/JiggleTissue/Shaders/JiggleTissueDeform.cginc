// Built-in render pipeline: deform a vertex by the jiggle-sim tissue displacement.
//
// Call JiggleTissueDeformEx(v.vertex, v.normal, v.tangent, v.color, v.texcoord2, v.texcoord3) (or, without mesh
// masks, JiggleTissueDeform(v.vertex, v.normal, v.tangent, v.color)) at the start of any vertex function (a surface
// shader's vertex:vert modifier, or a vert/frag shader, including its ShadowCaster pass). The per-renderer values
// come from the JiggleTissueRenderer component (MaterialPropertyBlock); while it is not running (_JT_Enabled = 0)
// the mesh is left unchanged. Needs #pragma target 4.0 or higher (loops and many instructions).
//
// Material properties to declare (see JiggleTissueStandard.shader):
//   _JT_MaskSource  0: the mask comes from the rest shape (the properties below); 1: from the mesh, as index.html:
//                   UV2 (TEXCOORD2) = (gradient of the side-0 mask along the surface, object space; mask), UV3 the
//                   same for side 1 (side 0 = the character's right). The demo's importer writes these.
//   _JT_MaskExpand  grow (+) / shrink (−) the region that follows the breast, beyond the extents' ellipsoid (sim m)
//   _JT_MaskBlend   width of the fade from full deformation to none at rest (sim m)
//   _JT_VertexColorMask  1: multiply the mask by vertex colour red (paint the region by hand)
#ifndef JIGGLE_TISSUE_DEFORM_INCLUDED
#define JIGGLE_TISSUE_DEFORM_INCLUDED

#include "UnityCG.cginc"
#include "JiggleTissueCore.hlsl"

float _JT_Enabled;
float4x4 _JT_WorldToSim, _JT_SimToWorld;
float4 _JT_E;                                   // xyz: rest ellipsoid centre, w: front of the field (zf)
float4 _JT_RP, _JT_RN;
float4 _JT_Rot0, _JT_Rot1, _JT_Rot2;            // rows of the shape-frame rotation
float4 _JT_C0, _JT_A0, _JT_B0, _JT_F0, _JT_K0;  // side 0 = character's right: reference, nodes, stretch axis (xyz) + cross-section scale (w)
float4 _JT_C1, _JT_A1, _JT_B1, _JT_F1, _JT_K1;  // side 1 = character's left
sampler2D _JT_VolTex;                           // 2×1: cross-section scale per side, from the GPU volume pass
float _JT_VolFromTex;
float _JT_MaskExpand, _JT_MaskBlend, _JT_VertexColorMask, _JT_MaskSource;

JT_Side JT_MakeSide(float s, float4 c, float4 a, float4 b, float4 f, float4 k)
{
    JT_Side st;
    st.s = s; st.c = c.xyz; st.a = a.xyz; st.b = b.xyz; st.f = f.xyz; st.k = k.xyz; st.w = k.w;
    st.pulse = float2(a.w, b.w);
    return st;
}

void JiggleTissueDeformEx(inout float4 vertex, inout float3 normal, inout float4 tangent, float4 color, float4 uv2, float4 uv3)
{
    [branch] if (_JT_Enabled < 0.5) return;
    bool meshMask = _JT_MaskSource > 0.5;
    float vm = lerp(1.0, color.r, _JT_VertexColorMask);
    [branch] if (meshMask ? (uv2.w <= 0.0 && uv3.w <= 0.0) : vm <= 0.0) return;

    JT_Shape sh;
    sh.E = _JT_E.xyz; sh.zf = _JT_E.w; sh.RP = _JT_RP.xyz; sh.RN = _JT_RN.xyz;
    sh.R0 = _JT_Rot0.xyz; sh.R1 = _JT_Rot1.xyz; sh.R2 = _JT_Rot2.xyz;
    JT_Side s0 = JT_MakeSide(-1.0, _JT_C0, _JT_A0, _JT_B0, _JT_F0, _JT_K0);
    JT_Side s1 = JT_MakeSide(1.0, _JT_C1, _JT_A1, _JT_B1, _JT_F1, _JT_K1);
    [branch] if (_JT_VolFromTex > 0.5)
    {
        s0.w = tex2Dlod(_JT_VolTex, float4(0.25, 0.5, 0, 0)).r;
        s1.w = tex2Dlod(_JT_VolTex, float4(0.75, 0.5, 0, 0)).r;
    }

    float3 wp = mul(unity_ObjectToWorld, float4(vertex.xyz, 1.0)).xyz;
    float3 p = mul(_JT_WorldToSim, float4(wp, 1.0)).xyz;
    // _JT_WorldToSim is a rotation, a mirror and a uniform scale: normals and tangents use its linear part as is
    float3 n = normalize(mul((float3x3)_JT_WorldToSim, UnityObjectToWorldNormal(normal)));
    bool hasTangent = dot(tangent.xyz, tangent.xyz) > 1e-12;
    float3 t = hasTangent ? normalize(mul((float3x3)_JT_WorldToSim, UnityObjectToWorldDir(tangent.xyz))) : float3(1, 0, 0);

    bool moved;
    [branch] if (meshMask)
    {
        // mask gradients are covectors: object → world → simulation by the transposed linear parts
        float3 g0 = mul(mul(uv2.xyz, (float3x3)unity_WorldToObject), (float3x3)_JT_SimToWorld);
        float3 g1 = mul(mul(uv3.xyz, (float3x3)unity_WorldToObject), (float3x3)_JT_SimToWorld);
        moved = JT_DeformSimMasks(p, n, t, sh, s0, s1, saturate(uv2.w), g0, saturate(uv3.w), g1);
    }
    else moved = JT_DeformSim(p, n, t, vm, sh, s0, s1, _JT_MaskExpand, max(_JT_MaskBlend, 1e-4));
    [branch] if (!moved) return;

    wp = mul(_JT_SimToWorld, float4(p, 1.0)).xyz;
    vertex.xyz = mul(unity_WorldToObject, float4(wp, 1.0)).xyz;
    float3 wn = mul((float3x3)_JT_SimToWorld, n);
    normal = normalize(mul(wn, (float3x3)unity_ObjectToWorld));          // world → object normal: Mᵀ n
    if (hasTangent)
        tangent.xyz = normalize(mul((float3x3)unity_WorldToObject, mul((float3x3)_JT_SimToWorld, t)));
}

void JiggleTissueDeform(inout float4 vertex, inout float3 normal, inout float4 tangent, float4 color)
{
    JiggleTissueDeformEx(vertex, normal, tangent, color, float4(0, 0, 0, 0), float4(0, 0, 0, 0));
}

#endif
