// Test only: the material path of the deformation (JiggleTissueDeformEx with the renderer's matrices and the mesh
// masks) for a point mesh: each vertex writes its deformed world position (or normal) and its index + 1 into one
// pixel of a float target (the pixel is given in TEXCOORD0 as clip coordinates).
Shader "Hidden/JiggleTissueVertexOut"
{
    Properties
    {
        _JT_MaskSource ("", Float) = 1
        _JT_MaskExpand ("", Float) = 0
        _JT_MaskBlend ("", Float) = 0.045
        _JT_VertexColorMask ("", Float) = 0
        _JT_VolTex ("", 2D) = "white" {}
        _OutNormal ("", Float) = 0
    }
    SubShader
    {
        Pass
        {
            Cull Off ZTest Always ZWrite Off
            CGPROGRAM
            #pragma vertex vert
            #pragma fragment frag
            #pragma target 4.5
            #include "Assets/JiggleTissue/Shaders/JiggleTissueDeform.cginc"

            float _OutNormal;
            struct v2f { float4 pos : SV_POSITION; float4 val : TEXCOORD0; float size : PSIZE; };

            v2f vert(appdata_full v, uint id : SV_VertexID)
            {
                JiggleTissueDeformEx(v.vertex, v.normal, v.tangent, v.color, v.texcoord2, v.texcoord3);
                v2f o;
                o.pos = float4(v.texcoord.xy, 0.5, 1.0);
                float3 val = _OutNormal > 0.5 ? UnityObjectToWorldNormal(v.normal) : mul(unity_ObjectToWorld, float4(v.vertex.xyz, 1.0)).xyz;
                o.val = float4(val, id + 1);
                o.size = 1;
                return o;
            }

            float4 frag(v2f i) : SV_Target { return i.val; }
            ENDCG
        }
    }
}
