#pragma once

// Compiled once by the system Metal runtime. Keeping this source inside the
// application lets a Command Line Tools build ship without a shader compiler.
namespace viewer::three {
inline constexpr char landscapeMetal[] = R"MSL(
#include <metal_stdlib>
using namespace metal;

// Matched by the host structs in gpu.mm. All positions are in metres.
struct Scene {
    float4 right, up, forward, projection, screen;
    float4 sun, zenith, horizon, haze, atmosphere, east, vertical, south;
};
struct Object {
    float4 origin, x, y, z, world;
};
struct Triangle {
    packed_float3 a, b, c;
    uint colorA, colorB, colorC, normalA, normalB, normalC;
};

float4 projectPoint(float3 p,constant Scene& s) {
    float z=dot(p,s.forward.xyz);
    float2 xy=float2(dot(p,s.right.xyz),dot(p,s.up.xyz));
    // Metal clips to 0 <= depth <= w, then divides by w. This gives
    // near/z with an infinite far plane and a 22 cm near plane.
    return float4(xy*s.projection.xy+z*s.projection.zw,0.22f,z);
}

vertex float4 skyVertex(uint id [[vertex_id]]) {
    return float4(id==1 ? 3.f:-1.f,id==2 ? 3.f:-1.f,0.f,1.f);
}

fragment half4 skyFragment(float4 pixel [[position]],constant Scene& s [[buffer(0)]]) {
    const float2 offset=(pixel.xy-s.screen.xy)*s.screen.z;
    const float3 ray=normalize(s.forward.xyz+offset.x*s.right.xyz-offset.y*s.up.xyz);
    const float air=s.atmosphere.z;
    const float altitude=s.atmosphere.x;
    const float high=smoothstep(5000.f,75000.f,altitude);
    // Relative to the local vertical, the visible limb falls below the
    // tangent plane as the observer climbs. horizon.w holds its sine.
    const float elevation=ray.y-s.horizon.w;
    const float daylight=smoothstep(-.15f,.14f,s.sun.y);
    float3 color=mix(s.horizon.rgb,s.zenith.rgb,sqrt(saturate(ray.y*1.25f)));
    const float3 space=float3(.002f,.004f,.012f);
    color=mix(color,space,(1.f-daylight)*.83f*air);
    // A compact solar disc plus a low-cost forward scattering approximation.
    const float d=distance(ray,s.sun.xyz);
    const float halo=air*(1.f-high)*.42f*exp(-5.f*d)+.46f*exp(-48.f*d);
    const float disc=1.f-smoothstep(.004f,.0055f,d);
    color+=(halo+disc)*float3(1.f,.92f,.73f)*smoothstep(-.04f,.002f,elevation);
    return half4(half3(saturate(color)),1.h);
}

fragment half4 weatherFragment(float4 pixel [[position]], texture2d<half> layer [[texture(0)]],
                               constant float2& inverseSize [[buffer(1)]]) {
    constexpr sampler filtering(coord::normalized, address::clamp_to_edge, filter::linear);
    return layer.sample(filtering,pixel.xy*inverseSize);
}

struct Star {
    float4 position [[position]];
    float size [[point_size]];
    half4 color;
};
vertex Star starVertex(uint id [[vertex_id]],constant Scene& s [[buffer(0)]],
                       device const float4* points [[buffer(1)]]) {
    const float4 p=points[id];
    Star v;
    v.position=projectPoint(p.xyz,s);
    v.size=p.w>.84f ? 1.65f:1.f;
    float strength=s.screen.w*p.w*smoothstep(0.f,.04f,p.y-s.horizon.w);
    v.color=half4(.87h,.93h,1.h,half(strength));
    return v;
}
fragment half4 starFragment(Star v [[stage_in]]) { return v.color; }

struct Surface {
    float4 position [[position]];
    half4 color;
    float3 uv,weight;
    float detail;
};
vertex Surface faceVertex(uint id [[vertex_id]],constant Scene& s [[buffer(0)]],
                          constant Object& obj [[buffer(1)]],
                          device const Triangle* tris [[buffer(2)]]) {
    const Triangle f=tris[id/3];
    const float3 a=f.a, b=f.b, c=f.c;
    const float3 local=id%3==0 ? a : (id%3==1 ? b:c);
    const float3x3 rotation(obj.x.xyz,obj.y.xyz,obj.z.xyz);
    const float3 offset=rotation*local;
    // obj.origin was translated relative to the camera in double precision.
    float3 p=obj.origin.xyz+offset;
    const int mode=int(obj.world.w);
    Surface v;
    v.detail=0.f;
    v.uv=v.weight=float3(0.f);
    if (mode==3) {
        // The pad plane is in local metres. Ignore painted road markings
        // and the pad surface. They receive shadows but don't cast them.
        if (max(max(a.y,b.y),c.y)<.08f) {
            v.position=float4(0.f,0.f,2.f,1.f);
            v.color=half4(0.h);
            return v;
        }
        const float height=obj.world.y+offset.y;
        p.xz-=s.sun.xz*(height/max(s.sun.y,.025f));
        p.y+=.07f-height;
        v.position=projectPoint(p,s);
        v.color=half4(.078h,.14h,.25h,half(.5f*s.sun.w*smoothstep(.025f,.15f,s.sun.y)));
        return v;
    }

    v.position=projectPoint(p,s);
    const uint rgb=id%3==0 ? f.colorA : (id%3==1 ? f.colorB:f.colorC);
    float3 color=float3(float((rgb>>16)&255u),float((rgb>>8)&255u),float(rgb&255u))/255.f;
    if (mode==2 || mode==4) {
        v.color=half4(half3(color),mode==4?half(rgb>>24)/255.h:1.h);
        return v;
    }

    // Terrain shares vertex colors across adjacent triangles. Sample fog,
    // the local solar angle and orbital limb at the same vertices so these
    // fields also interpolate seamlessly. Use smooth normals where supplied.
    const bool terrain=mode==1;
    const float3 mid=terrain?offset:rotation*((a+b+c)*(1.f/3.f));
    const float3 center=obj.origin.xyz+mid;
    float3 n=rotation*cross(b-a,c-a);
    n*=rsqrt(max(dot(n,n),1.e-24f));
    const uint bits=id%3==0 ? f.normalA : (id%3==1 ? f.normalB:f.normalC);
    if (bits) {
        const float3 decoded=float3(float(bits&1023u),float((bits>>10)&1023u),float(bits>>20))-511.5f;
        n=rotation*normalize(decoded);
    }
    if (dot(n,center)>0.f) n=-n;
    const float air=s.atmosphere.z;
    const float high=smoothstep(5000.f,75000.f,s.atmosphere.x);
    const float3 radial=normalize(obj.world.xyz+mid+float3(0.f,s.atmosphere.y,0.f));
    const float daylight=terrain?smoothstep(-.18f,.18f,dot(radial,s.sun.xyz)):s.sun.w;
    const float direct=max(0.f,dot(terrain?mix(n,radial,high):n,s.sun.xyz));
    const float ambient=terrain?mix(.24f,.55f,air):.34f+.12f*n.y;
    const float key=terrain?mix(1.7f,1.08f,air):1.23f;
    const float3 lit=ambient+float3(0.f,.014f,.09f)+float3(.61f,.57f,.46f)*direct*key;
    const float z=max(0.f,dot(center,s.forward.xyz)-130.f);
    const float fog=1.f-exp(-z/s.atmosphere.w);
    const float3 haze=s.haze.rgb*mix(.19f,1.f,daylight);
    if (terrain) {
        const float3 indirect=mix(float3(.14f,.19f,.32f),float3(.21f,.31f,.45f),high);
        color*=mix(indirect,lit,daylight);
        // At altitude the longest atmospheric path is along a grazing ray,
        // not straight down. Preserve terrain contrast directly below.
        const float incidence=saturate(-dot(normalize(center),radial));
        const float grazing=1.f-incidence;
        const float hazeWeight=mix(.92f*fog,.08f+.67f*grazing*grazing,high);
        const float3 rim=mix(haze,float3(.31f,.52f,.83f)*(.18f+.82f*daylight),high);
        color=mix(color,rim,air*hazeWeight);
        const float3x3 body=float3x3(s.east.xyz,s.vertical.xyz,s.south.xyz);
        v.uv=(body*offset+float3(s.east.w,s.vertical.w,s.south.w))*(1.f/32768.f);
        const float3 axis=body*n;
        v.weight=axis*axis*axis*axis;
        v.weight/=max(.001f,dot(v.weight,float3(1.f)));
        v.detail=(1.f-air*hazeWeight)*mix(1.65f,1.f,air)*(1.f-high);
    } else {
        // A broad cool fill preserves the silhouette and panel facets in
        // eclipse. It is an artistic exposure aid, independent of physics.
        const float fill=.33f+.13f*dot(n,.8f*s.up.xyz-.6f*s.right.xyz);
        const float edge=1.f-saturate(-dot(n,normalize(center)));
        const float3 indirect=fill*float3(.81f,.94f,1.15f)+edge*edge*float3(.06f,.11f,.17f);
        const float3 eye=-normalize(center);
        const float gloss=pow(saturate(dot(n,normalize(s.sun.xyz+eye))),42.f);
        const float bounce=.22f*saturate(-n.y)*air;
        const float3 reflections=bounce*float3(.29f,.42f,.66f)+
            float3(.04f,.09f,.18f)*edge*edge+gloss*float3(.37f,.34f,.31f);
        color=color*mix(indirect,lit,daylight)+reflections*daylight;
        color=mix(color,haze,air*.92f*fog*(1.f-high));
    }
    v.color=half4(half3(saturate(color)),1.h);
    return v;
}
fragment half4 faceFragment(Surface v [[stage_in]],constant Scene& s [[buffer(0)]],
                            texture2d<half> grain [[texture(1)]]) {
    if (v.detail<=.001f) return v.color;
    constexpr sampler repeatTile(coord::normalized, address::repeat, filter::linear, mip_filter::linear);
    // Blend according to the slope so cliffs have the same material scale
    // as flat ground. Keep the weights normalized through interpolation.
    float3 f=float3(-.5f);
    for (int i=0;i<3;i++) {
        const float2 uv=i==0?v.uv.yz:i==1?v.uv.zx:v.uv.xy;
        f+=v.weight[i]*(float3(grain.sample(repeatTile,uv).rgb)*.23f
            +float3(grain.sample(repeatTile,uv*16.f).rgb)*.32f
            +float3(grain.sample(repeatTile,uv*256.f).rgb)*.28f
            +float3(grain.sample(repeatTile,uv*4096.f).rgb)*.17f);
    }
    const float slope=dot(f.yz,s.sun.xz);
    const float variation=(f.x*.88f+slope*.78f)*v.detail;
    return half4(v.color.rgb*half(1.f+variation),v.color.a);
}
)MSL";
} // namespace viewer::three
