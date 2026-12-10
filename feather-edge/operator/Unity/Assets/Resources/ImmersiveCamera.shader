Shader "Feather/ImmersiveCamera" {
    Properties { _MainTex ("Camera frame", 2D) = "black" {} _Tint ("Freshness tint", Color) = (1,1,1,1) _StereoSbs ("Synchronized stereo", Float)=0 _PreviewEye ("Offline eye override", Float)=-1 }
    SubShader {
        Tags { "Queue"="Background" "RenderType"="Opaque" }
        Cull Off ZWrite Off ZTest Always
        Pass {
            CGPROGRAM
            #pragma vertex vert
            #pragma fragment frag
            #pragma multi_compile_instancing
            #include "UnityCG.cginc"
            struct appdata { float4 vertex:POSITION;float2 uv:TEXCOORD0;float3 rightVertex:TEXCOORD1;UNITY_VERTEX_INPUT_INSTANCE_ID };
            struct v2f { float4 position:SV_POSITION;float3 ray:TEXCOORD0;UNITY_VERTEX_OUTPUT_STEREO };
            sampler2D _MainTex;float4 _Tint,_LensLeft,_LensRight;float _StereoSbs,_PreviewEye;
            float Eye() {
                if(_PreviewEye>=0)return _PreviewEye;
                #if defined(UNITY_SINGLE_PASS_STEREO) || defined(UNITY_STEREO_INSTANCING_ENABLED) || defined(UNITY_STEREO_MULTIVIEW_ENABLED)
                return unity_StereoEyeIndex;
                #else
                return 0;
                #endif
            }
            v2f vert(appdata v) {
                v2f o;UNITY_SETUP_INSTANCE_ID(v);UNITY_INITIALIZE_OUTPUT(v2f,o);UNITY_INITIALIZE_VERTEX_OUTPUT_STEREO(o);
                if(_StereoSbs>.5&&Eye()>.5)v.vertex.xyz=v.rightVertex;
                // Recover calibrated pixel rays per fragment. Interpolated
                // cylinder UVs distort the image inside each mesh triangle.
                o.ray=v.vertex.xyz;
                // Stereo camera rays originate at the viewer's own eyes. Avoid
                // adding the arbitrary screen distance's binocular parallax.
                #if defined(UNITY_SINGLE_PASS_STEREO) || defined(UNITY_STEREO_INSTANCING_ENABLED) || defined(UNITY_STEREO_MULTIVIEW_ENABLED)
                if(_StereoSbs>.5) {
                    float3 center=(unity_StereoWorldSpaceCameraPos[0]+unity_StereoWorldSpaceCameraPos[1])*.5;
                    float3 eyeOffset=unity_StereoWorldSpaceCameraPos[unity_StereoEyeIndex]-center;
                    v.vertex.xyz+=mul((float3x3)unity_WorldToObject,eyeOffset);
                }
                #endif
                o.position=UnityObjectToClipPos(v.vertex);return o;
            }
            fixed4 frag(v2f i):SV_Target {
                UNITY_SETUP_STEREO_EYE_INDEX_POST_VERTEX(i);
                float4 lens=_StereoSbs>.5&&Eye()>.5?_LensRight:_LensLeft;
                float2 uv=float2(lens.x*i.ray.x/i.ray.z+lens.z,1-lens.w+lens.y*i.ray.y/i.ray.z);
                float edge=min(min(uv.x,1-uv.x),min(uv.y,1-uv.y));
                float2 sampleUv=uv;
                if(_StereoSbs>.5)sampleUv.x=sampleUv.x*.5+(Eye()>.5?.5:0);
                return fixed4(tex2D(_MainTex,sampleUv).rgb*_Tint.rgb*smoothstep(0,.015,edge),1);
            }
            ENDCG
        }
    }
}
