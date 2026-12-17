// Demo: JiggleTissue/Standard with index.html's look and display modes.
//   _DemoDisplay 0: normal, 1: wireframe (dark body, lines), 2: normal + lines
// Colours by rest position as index.html's material(): skin, shirt with its trim and hem, grey cut faces. The mesh
// carries the breast masks (TEXCOORD2 / TEXCOORD3) and colour = (breast core, cut face, ambient occlusion).
// The lines are drawn in rest (simulation) coordinates, so they stretch with the tissue: a 2 cm grid on the torso
// (cyan), latitude / longitude around each breast (amber). Both faces are drawn (folded skin seen from behind).
Shader "JiggleTissueDemo/Skin"
{
    Properties
    {
        _DemoDisplay ("Display (0 normal, 1 wire, 2 overlay)", Float) = 0
        [Enum(UnityEngine.Rendering.CullMode)] _Cull ("Cull", Float) = 0

        [Header(Jiggle Tissue)]
        [Enum(Rest Shape,0,Mesh UV2 UV3,1)] _JT_MaskSource ("Mask Source", Float) = 1
        _JT_MaskExpand ("Mask Expand (sim m)", Range(-0.05, 0.1)) = 0.0
        _JT_MaskBlend ("Mask Blend (sim m)", Range(0.005, 0.15)) = 0.045
        [Toggle] _JT_VertexColorMask ("Multiply Mask By Vertex Color R", Float) = 0
        [HideInInspector] _JT_VolTex ("", 2D) = "white" {}
    }
    SubShader
    {
        Tags { "RenderType"="Opaque" }
        Cull [_Cull]
        CGPROGRAM
        #pragma surface surf Standard fullforwardshadows vertex:vert addshadow
        #pragma target 4.5
        #include "Packages/com.jigglesim.tissue/Shaders/JiggleTissueDeform.cginc"

        float _DemoDisplay;
        float3 _DemoCapN;   // normal of the arm-hole cut face (+x side, simulation coordinates): DemoModelSwitch

        struct Input
        {
            float3 restSim;     // rest position, simulation coordinates
            float3 restNrm;     // rest normal, simulation coordinates
            float4 color;       // breast core, cut face, ambient occlusion
            float3 viewDir;     // tangent space: z = dot(view direction, normal)
        };

        void vert(inout appdata_full v, out Input o)
        {
            UNITY_INITIALIZE_OUTPUT(Input, o);
            if (_JT_Enabled > 0.5)
            {
                float3 wp = mul(unity_ObjectToWorld, float4(v.vertex.xyz, 1.0)).xyz;
                o.restSim = mul(_JT_WorldToSim, float4(wp, 1.0)).xyz;
                o.restNrm = mul((float3x3)_JT_WorldToSim, UnityObjectToWorldNormal(v.normal));
            }
            else
            {
                // not running: the mesh is the simulation model mirrored to Unity's x (DemoModelImporter)
                o.restSim = float3(-v.vertex.x, v.vertex.y, v.vertex.z);
                o.restNrm = float3(-v.normal.x, v.normal.y, v.normal.z);
            }
            o.color = v.color;
            JiggleTissueDeformEx(v.vertex, v.normal, v.tangent, v.color, v.texcoord2, v.texcoord3);
        }

        float GridLine(float x, float sp)
        {
            float u = x / sp, fw = fwidth(u) + 1e-5;
            float f = abs(frac(u - 0.5) - 0.5);
            return 1.0 - smoothstep(0.5 * fw, 1.5 * fw, f);
        }

        // index.html wireframe(): torso slices, breast latitude / longitude (poles on the vertical axis)
        float Wireframe(float3 pr, float core, out float wB)
        {
            float gT = max(max(GridLine(pr.x, 0.02), GridLine(pr.y, 0.02)), GridLine(pr.z, 0.02));
            float3 e = float3(abs(pr.x), pr.y, pr.z) - _JT_E.xyz;
            float3 rad = lerp(_JT_RN.xyz, _JT_RP.xyz, 1.0 / (1.0 + exp(-e / 0.015)));
            float3 nr = e / rad;
            float lat = acos(clamp(nr.y / max(length(nr), 1e-5), -1.0, 1.0));
            float gLat = GridLine(lat, 3.14159265 / 12.0);
            float u = atan2(nr.x, nr.z) / (6.2831853 / 20.0);
            float u2 = atan2(-nr.x, -nr.z) / (6.2831853 / 20.0);
            float fw = min(fwidth(u), fwidth(u2)) + 1e-5;
            float gLon = (1.0 - smoothstep(0.5 * fw, 1.5 * fw, abs(frac(u - 0.5) - 0.5))) * smoothstep(0.1, 0.35, min(lat, 3.14159265 - lat));
            wB = smoothstep(0.35, 0.65, core);
            return lerp(gT, max(gLat, gLon), wB);
        }

        // index.html isCut(): the flag marks the caps and their rims; the arm-hole rim is split by the rest normal
        bool IsCut(float3 p, float3 nr, float flag)
        {
            if (flag < 0.02) return false;
            float3 nm = normalize(float3(p.x < 0.0 ? -nr.x : nr.x, nr.y, nr.z));
            return abs(nm.y) > 0.9 || dot(nm, _DemoCapN) > 0.985;
        }

        // index.html material()
        float3 Material(float3 p, bool cut, out float gloss)
        {
            float3 skin = float3(0.89, 0.81, 0.73), shirt = float3(0.19, 0.43, 0.80), trim = float3(0.11, 0.28, 0.58), cutc = float3(0.62, 0.65, 0.70);
            gloss = 0.25;
            if (cut)
            {
                if (p.y > 0.24) return skin * 0.92;
                gloss = 0.05; return cutc;
            }
            if (p.y < -0.222) { gloss = 0.1; return trim; }
            float nl = 0.236 - 0.034 * exp(-p.x * p.x / 0.003) * smoothstep(-0.03, 0.05, p.z);
            if (p.y > nl + 0.009) return skin;
            gloss = 0.12;
            if (p.y > nl) return trim;
            return shirt;
        }

        // index.html's colours are display (sRGB) values
        float3 Lin(float3 c)
        {
        #ifdef UNITY_COLORSPACE_GAMMA
            return c;
        #else
            return GammaToLinearSpace(c);
        #endif
        }

        void surf(Input IN, inout SurfaceOutputStandard o)
        {
            float wB = 0, wire = 0;
            if (_DemoDisplay > 0.5) wire = Wireframe(IN.restSim, IN.color.r, wB);
            float gloss;
            float3 base = Material(IN.restSim, IsCut(IN.restSim, IN.restNrm, IN.color.g), gloss);
            float3 lineCol = lerp(float3(0.35, 0.85, 1.0), float3(1.0, 0.72, 0.3), wB);   // torso cyan, breast tissue amber
            o.Normal = float3(0, 0, IN.viewDir.z >= 0 ? 1 : -1);   // folded skin seen from behind: lit from its own side (index.html)
            o.Occlusion = saturate(IN.color.b * 1.25 - 0.25);
            o.Metallic = 0;
            o.Alpha = 1;
            if (_DemoDisplay > 0.5 && _DemoDisplay < 1.5)
            {
                o.Albedo = Lin(float3(0.08, 0.11, 0.18));
                o.Emission = Lin(lineCol) * wire;
                o.Smoothness = 0.2;
            }
            else
            {
                o.Albedo = base;
                if (_DemoDisplay > 1.5) o.Albedo = lerp(o.Albedo, lerp(float3(1, 1, 1), lineCol, 0.5), wire * 0.6);
                o.Albedo = Lin(o.Albedo);
                o.Smoothness = gloss * 1.6;
            }
        }
        ENDCG
    }
    FallBack "Diffuse"
}
