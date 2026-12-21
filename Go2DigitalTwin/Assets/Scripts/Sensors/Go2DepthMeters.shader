// Shader de substituição da câmera RGB-D (RgbdCameraPublisher): grava no canal R a distância ao
// longo do eixo óptico, em metros (z do espaço de visão; a câmera da Unity olha para -z).
Shader "Hidden/Go2/DepthMeters"
{
    SubShader
    {
        Tags { "RenderType" = "Opaque" }
        Pass
        {
            ZWrite On
            Cull Back
            CGPROGRAM
            #pragma vertex vert
            #pragma fragment frag
            #include "UnityCG.cginc"

            struct v2f
            {
                float4 pos : SV_POSITION;
                float depth : TEXCOORD0;
            };

            v2f vert(appdata_base v)
            {
                v2f o;
                o.pos = UnityObjectToClipPos(v.vertex);
                o.depth = -UnityObjectToViewPos(v.vertex).z;
                return o;
            }

            float4 frag(v2f i) : SV_Target
            {
                return float4(i.depth, 0, 0, 1);
            }
            ENDCG
        }
    }
}
