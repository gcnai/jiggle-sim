// Standard (metallic) surface shader with the jiggle-sim tissue deformation. Built-in render pipeline.
// The deformation also runs in the shadow caster pass (addshadow), so the shadow moves with the mesh.
Shader "JiggleTissue/Standard"
{
    Properties
    {
        _Color ("Color", Color) = (1,1,1,1)
        _MainTex ("Albedo (RGB)", 2D) = "white" {}
        [Normal] _BumpMap ("Normal Map", 2D) = "bump" {}
        _BumpScale ("Normal Scale", Float) = 1
        _Glossiness ("Smoothness", Range(0,1)) = 0.4
        _Metallic ("Metallic", Range(0,1)) = 0.0

        [Header(Jiggle Tissue)]
        [Enum(Rest Shape,0,Mesh UV2 UV3,1)] _JT_MaskSource ("Mask Source", Float) = 0
        _JT_MaskExpand ("Mask Expand (sim m)", Range(-0.05, 0.1)) = 0.0
        _JT_MaskBlend ("Mask Blend (sim m)", Range(0.005, 0.15)) = 0.04
        [Toggle] _JT_VertexColorMask ("Multiply Mask By Vertex Color R", Float) = 0
        [HideInInspector] _JT_VolTex ("", 2D) = "white" {}
    }
    SubShader
    {
        Tags { "RenderType"="Opaque" }
        LOD 300

        CGPROGRAM
        #pragma surface surf Standard fullforwardshadows vertex:vert addshadow
        #pragma target 4.5
        #include "JiggleTissueDeform.cginc"

        sampler2D _MainTex, _BumpMap;
        fixed4 _Color;
        half _Glossiness, _Metallic, _BumpScale;

        struct Input
        {
            float2 uv_MainTex;
        };

        void vert(inout appdata_full v)
        {
            JiggleTissueDeformEx(v.vertex, v.normal, v.tangent, v.color, v.texcoord2, v.texcoord3);
        }

        void surf(Input IN, inout SurfaceOutputStandard o)
        {
            fixed4 c = tex2D(_MainTex, IN.uv_MainTex) * _Color;
            o.Albedo = c.rgb;
            o.Normal = UnpackScaleNormal(tex2D(_BumpMap, IN.uv_MainTex), _BumpScale);
            o.Metallic = _Metallic;
            o.Smoothness = _Glossiness;
            o.Alpha = c.a;
        }
        ENDCG
    }
    FallBack "Diffuse"
}
