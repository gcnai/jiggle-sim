// Test only: the deformed mesh (masks from the mesh) with a simple light, the distance from the camera in alpha;
// back faces (folds turned towards the camera) in red.
Shader "Hidden/JiggleTissueDistance"
{
    Properties
    {
        _JT_MaskSource ("", Float) = 1
        _JT_MaskExpand ("", Float) = 0
        _JT_MaskBlend ("", Float) = 0.045
        _JT_VertexColorMask ("", Float) = 0
        _JT_VolTex ("", 2D) = "white" {}
    }
    SubShader
    {
        Tags { "RenderType"="Opaque" }
        Pass
        {
            Cull Off
            CGPROGRAM
            #pragma vertex vert
            #pragma fragment frag
            #pragma target 4.5
            #include "Assets/JiggleTissue/Shaders/JiggleTissueDeform.cginc"

            float3 _LightDir;
            float4 _Skin, _Ambient;

            struct v2f { float4 pos : SV_POSITION; float3 wp : TEXCOORD0; float3 wn : TEXCOORD1; };

            v2f vert(appdata_full v)
            {
                JiggleTissueDeformEx(v.vertex, v.normal, v.tangent, v.color, v.texcoord2, v.texcoord3);
                v2f o;
                o.pos = UnityObjectToClipPos(v.vertex);
                o.wp = mul(unity_ObjectToWorld, v.vertex).xyz;
                o.wn = UnityObjectToWorldNormal(v.normal);
                return o;
            }

            float4 frag(v2f i, bool front : SV_IsFrontFace) : SV_Target
            {
                float3 n = normalize(i.wn);
                float3 col = front ? _Skin.rgb * (_Ambient.rgb + max(dot(n, _LightDir), 0.0)) : float3(0.9, 0.1, 0.1);   // red: back faces (folds)
                return float4(col, distance(i.wp, _WorldSpaceCameraPos));
            }
            ENDCG
        }
    }
}
