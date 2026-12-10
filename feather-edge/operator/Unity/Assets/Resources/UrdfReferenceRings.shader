Shader "Feather/URDF Reference Rings" {
    Properties { _Color("Ring",Color)=(.3,.8,1,.55) _HalfBaseline("Scaled half baseline",Float)=0 _WorldAnchored("Fixed camera frame",Float)=0 }
    SubShader {
        Tags { "Queue"="Transparent+100" "RenderType"="Transparent" }
        Blend SrcAlpha OneMinusSrcAlpha Cull Off ZWrite Off ZTest Always
        Pass {
            CGPROGRAM
            #pragma vertex vert
            #pragma fragment frag
            #pragma multi_compile_instancing
            #include "UnityCG.cginc"
            struct appdata { float4 vertex:POSITION;UNITY_VERTEX_INPUT_INSTANCE_ID };
            struct v2f { float4 position:SV_POSITION;float visible:TEXCOORD0;UNITY_VERTEX_OUTPUT_STEREO };
            fixed4 _Color;float3 _ReferenceOrigin,_ReferenceRight;float _HalfBaseline,_WorldAnchored,_ProjectSurface,_CurvedSurface;float3 _ReferenceUp,_ReferenceForward;
            v2f vert(appdata v) {
                v2f o;UNITY_SETUP_INSTANCE_ID(v);UNITY_INITIALIZE_OUTPUT(v2f,o);UNITY_INITIALIZE_VERTEX_OUTPUT_STEREO(o);
                float4 world=mul(unity_ObjectToWorld,v.vertex);o.visible=1;
                if(_ProjectSurface>.5){
                    float sign=-1;
                    #if defined(UNITY_SINGLE_PASS_STEREO) || defined(UNITY_STEREO_INSTANCING_ENABLED) || defined(UNITY_STEREO_MULTIVIEW_ENABLED)
                    sign=unity_StereoEyeIndex>.5?1:-1;
                    #endif
                    // Project URDF vertices through the same optical axes and
                    // physical baseline as each image, onto its exact surface.
                    float3 delta=world.xyz-_ReferenceOrigin-_ReferenceRight*(_HalfBaseline*sign);
                    float3 ray=float3(dot(delta,_ReferenceRight),dot(delta,_ReferenceUp),dot(delta,_ReferenceForward));
                    o.visible=ray.z-.025;
                    float divisor=_CurvedSurface>.5?sqrt(ray.x*ray.x+ray.z*ray.z):ray.z;
                    ray*=1.5/max(divisor,.0001);
                    world.xyz=_ReferenceOrigin+_ReferenceRight*ray.x+_ReferenceUp*ray.y+_ReferenceForward*ray.z;
                    #if defined(UNITY_SINGLE_PASS_STEREO) || defined(UNITY_STEREO_INSTANCING_ENABLED) || defined(UNITY_STEREO_MULTIVIEW_ENABLED)
                    float3 center=(unity_StereoWorldSpaceCameraPos[0]+unity_StereoWorldSpaceCameraPos[1])*.5;
                    world.xyz+=unity_StereoWorldSpaceCameraPos[unity_StereoEyeIndex]-center;
                    #endif
                }
                o.position=mul(UNITY_MATRIX_VP,world);return o;
            }
            fixed4 frag(v2f i):SV_Target { clip(i.visible);return _Color; }
            ENDCG
        }
    }
}
