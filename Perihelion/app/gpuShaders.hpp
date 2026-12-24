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
    float4 viewport, subject, lightX, lightY, engine;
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
                               constant Scene& s [[buffer(0)]],constant float2& inverseSize [[buffer(1)]]) {
    constexpr sampler filtering(coord::normalized, address::clamp_to_edge, filter::linear);
    float2 uv=pixel.xy*inverseSize;
    // A compact tent filter averages the fixed stratified samples before
    // drawing vehicles and instruments. Retain the crisp distant limb.
    half4 center=layer.sample(filtering,uv);
    float amount=1.f-smoothstep(14000.f,54000.f,s.viewport.z);
    if (amount<=0.f) return center;
    float2 step=1.f/float2(layer.get_width(),layer.get_height());
    half4 result=center*.2h;
    for (int i=0;i<4;i++) {
        float2 delta=float2(i&1?1.f:-1.f,i&2?1.f:-1.f);
        result+=.14h*layer.sample(filtering,uv+delta*step*.86f);
        result+=.06h*layer.sample(filtering,uv+float2(delta.x-delta.y,delta.x+delta.y)*step);
    }
    return mix(center,result,half(amount));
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
    float3 relative;
    uint material [[flat]];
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
    v.relative=p;
    v.detail=0.f;
    v.uv=v.weight=float3(0.f);
    v.position=projectPoint(p,s);
    const uint rgb=id%3==0 ? f.colorA : (id%3==1 ? f.colorB:f.colorC);
    float3 color=float3(float((rgb>>16)&255u),float((rgb>>8)&255u),float(rgb&255u))/255.f;
    v.material=rgb>>24;
    if (mode==6) {
        float3 opposite=(id%6<3)?c:b;
        float3 middle=.5f*(a+opposite);
        float2 delta=local.xy-middle.xy;
        v.relative=obj.origin.xyz+middle+s.right.xyz*delta.x+s.up.xyz*delta.y;
        v.position=projectPoint(v.relative,s);
        v.uv=float3(delta/max(abs(opposite.xy-middle.xy),float2(.001f)),float(id/6));
        v.detail=-3.f;
        v.color=half4(half3(color),half(rgb>>24)/255.h);
        return v;
    }
    if (mode==2 || mode==4) {
        float opacity=mode==4?float(rgb>>24)/255.f:1.f;
        const uint bits=id%3==0 ? f.normalA : (id%3==1 ? f.normalB:f.normalC);
        if (mode==4 && bits) {
            float3 radial=float3(float(bits&1023u),float((bits>>10)&1023u),float(bits>>20))-511.5f;
            opacity*=max(.12f,1.15f*abs(dot(normalize(p),normalize(rotation*radial))));
        }
        v.color=half4(half3(color),half(opacity));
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
        n=normalize(rotation*decoded);
    }
    // Hardware uses two-sided lighting in the fragment stage. Orient
    // terrain normals here for its vertex lighting pass.
    if (terrain && dot(n,center)>0.f) n=-n;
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
        // Include the terrain patch translation as the moving camera
        // changes its tangent frame. Texture coordinates stay body-fixed.
        v.uv=(body*(obj.world.xyz+offset)+float3(s.east.w,s.vertical.w,s.south.w))*(1.f/32768.f);
        v.weight=body*n;
        v.detail=(1.f-air*hazeWeight)*mix(1.65f,1.f,air)*(1.f-high);
    } else {
        // These attributes are free on hardware. Reuse the terrain slots
        // for its smooth surface normal, fog amount and material position.
        v.uv=local;
        v.weight=n;
        v.detail=-1.f-air*.92f*fog*(1.f-high);
    }
    v.color=half4(half3(saturate(color)),1.h);
    return v;
}
// A sun-facing orthographic volume follows the selected vehicle. Project
// camera-relative metres only, even when the craft is hundreds of km up.
float3 lightPoint(float3 p,constant Scene& s) {
    float3 t=(p-s.subject.xyz)*s.subject.w;
    return float3(dot(t,s.lightX.xyz),dot(t,s.lightY.xyz),.5f-.25f*dot(t,s.sun.xyz));
}
vertex float4 occluderVertex(uint id [[vertex_id]],constant Scene& s [[buffer(0)]],
                            constant Object& obj [[buffer(1)]],device const Triangle* tris [[buffer(2)]]) {
    const Triangle f=tris[id/3];
    float3 local=id%3==0 ? float3(f.a) : id%3==1 ? float3(f.b) : float3(f.c);
    float3 p=obj.origin.xyz+float3x3(obj.x.xyz,obj.y.xyz,obj.z.xyz)*local;
    return float4(lightPoint(p,s),1.f);
}
float shadowLight(float3 p,constant Scene& s,depth2d<float> depth) {
    if (s.subject.w==0.f) return 1.f;
    float3 q=lightPoint(p,s);
    float edge=max(max(abs(q.x),abs(q.y)),abs(q.z*2.f-1.f));
    if (edge>=1.f) return 1.f;
    constexpr sampler compareDepth(coord::normalized,filter::linear,address::clamp_to_edge,
                                   compare_func::less_equal);
    float2 uv=q.xy*float2(.5f,-.5f)+.5f;
    float radius=.68f/float(depth.get_width());
    float result=0.f;
    for (int i=0;i<4;i++) {
        float2 delta=float2(i&1?-.82f:.82f,i&2?-1.f:1.f);
        result+=depth.sample_compare(compareDepth,uv+radius*delta,q.z-.00028f,level(0));
    }
    return mix(.25f*result,1.f,smoothstep(.82f,1.f,edge));
}

// An inexpensive local emitter just below the active nozzles, in metres.
// Use a smooth finite source instead of a singular point at the throat.
float3 engineLight(float3 p,constant Scene& s) {
    float3 delta=s.engine.xyz-p;
    float scale=s.engine.w*34.f/(28.f+dot(delta,delta));
    return float3(1.f,.41f,.09f)*scale;
}

// Single-scattering microfacet model. Finishes are selected per part in
// finishes.hpp. A rough dielectric paint and tinted glass have similar
// normal-incidence reflectance but very different highlight widths.
float pow5(float t) { return t*t*t*t*t; }
half4 hardware(Surface v,constant Scene& s,depth2d<float> shadow) {
    float3 eye=-normalize(v.relative);
    float3 n=v.weight*rsqrt(max(dot(v.weight,v.weight),1.e-10f));
    if (dot(n,eye)<0.f) n=-n;
    float3 dye=float3(v.color.rgb);
    float3 base=dye*dye;  // approximate linearization of the authored RGB
    uint tag=v.material;
    bool metal=tag==1 || tag==4;
    bool glass=tag==2;
    float rough=tag==1?.36f:glass?.16f:tag==3?.83f:tag==4?.21f:.49f;
    float3 f0=metal?max(base,float3(.12f)):float3(glass?.075f:.04f);
    float3 diffuse=metal?float3(0.f):base*(glass?.38f:1.f);
    float3 h=eye+s.sun.xyz;
    h*=rsqrt(max(dot(h,h),1.e-8f));
    float nv=max(.002f,dot(n,eye)),nl=saturate(dot(n,s.sun.xyz));
    float nh=saturate(dot(n,h)),vh=saturate(dot(eye,h));
    // GGX normal distribution, height-correlated Smith masking and Schlick
    // Fresnel. Both the Lambertian term and D have a common 1/pi factor
    // absorbed into the solar exposure. Never divide by nl at the terminator.
    float a=rough*rough,a2=a*a;
    float d=nh*nh*(a2-1.f)+1.f;
    float D=a2/(d*d);
    float vis=.5f/max(.001f,nl*sqrt(nv*nv*(1.f-a2)+a2)+nv*sqrt(nl*nl*(1.f-a2)+a2));
    float3 F=f0+(1.f-f0)*pow5(1.f-vh);
    float3 direct=((1.f-F)*diffuse+F*(D*vis))*nl;
    float high=smoothstep(3500.f,71000.f,s.atmosphere.x),day=s.sun.w;
    float3 sun=mix(float3(1.f,.50f,.23f),float3(1.f,.925f,.815f),
                   max(high,smoothstep(.04f,.42f,s.sun.y)));
    float3 lit=direct*sun*(1.12f*shadowLight(v.relative,s,shadow)*day);
    // Analytic sky, ground and hangar lights approximate the environment.
    // The Earth fills much of the lower hemisphere even in low orbit.
    float3 r=reflect(-eye,n);
    float blur=.05f+.48f*a;
    float horizon=smoothstep(-blur,blur,r.y-s.horizon.w);
    float3 bounce=mix(float3(.20f,.19f,.15f),float3(.10f,.24f,.52f),high);
    float3 sky=mix(float3(.35f,.60f,1.f),float3(.012f,.026f,.056f),high);
    float3 reflection=mix(bounce,sky,horizon);
    float rim=1.f-smoothstep(0.f,blur+.18f,abs(r.y-s.horizon.w));
    reflection+=rim*float3(.48f,.57f,.62f);
    float3 ambient=mix(float3(.115f,.135f,.16f),float3(.24f,.34f,.52f),.5f+.5f*n.y);
    ambient+=bounce*(.43f*high*saturate(-n.y));
    if (s.lightX.w>0.f) {
        float band=smoothstep(.88f,.983f,abs(r.x))*(1.f-smoothstep(.1f,.32f,abs(r.y)));
        reflection=float3(.12f,.18f,.28f)+band*float3(1.7f,1.9f,2.1f);
        ambient+=float3(.07f,.065f,.06f);
    }
    float3 grazing=max(f0,float3(1.f-rough));
    float3 envF=f0+(grazing-f0)*pow5(1.f-saturate(nv));
    lit+=((1.f-envF)*diffuse*ambient+envF*reflection*(1.f-.53f*a))*(.26f+.74f*day);
    lit+=engineLight(v.relative,s)*(.12f+.88f*saturate(.38f-.62f*dot(n,s.forward.xyz)));
    if (tag==5) lit+=1.75f*base;
    // Smooth highlight roll-off before conversion back to display RGB.
    float3 excess=max(lit-.56f,float3(0.f));
    lit=lit-excess+excess/(1.f+excess*2.28f);
    float3 display=sqrt(max(lit,float3(0.f)));
    return half4(half3(mix(display,s.haze.rgb*mix(.19f,1.f,day),-v.detail-1.f)),1.h);
}
fragment half4 effectFragment(Surface v [[stage_in]],constant Scene& s [[buffer(0)]],
                            texture2d<half> turbulence [[texture(3)]]) {
    if (v.detail< -2.f) {
        constexpr sampler tiled(coord::normalized,address::repeat,filter::linear);
        float age=v.color.a;
        float2 p=v.uv.xy;
        float2 uv=.12f*p+float2(.317f,.074f)*v.uv.z+float2(.04f,-.11f)*age;
        float field=float(turbulence.sample(tiled,uv,level(0)).r);
        float opacity=smoothstep(.04f,.78f,1.f-dot(p,p)+.47f*field);
        float3 light=float3(v.color.rgb)*(.85f+.14f*p.y+.23f*field);
        light+=engineLight(v.relative,s);
        return half4(half3(light),half(.74f*opacity*(1.f-age*age)));
    }
    return v.color;
}

// Keep coverage tests out of opaque geometry. Only the foliage batch can
// discard a pixel, so the GPU can reject hidden ground and hardware early.
fragment half4 hardwareFragment(Surface v [[stage_in]],constant Scene& s [[buffer(0)]],
                                depth2d<float> shadow [[texture(2)]]) {
    return hardware(v,s,shadow);
}
half4 groundMaterial(Surface v,constant Scene& s,texture2d<half> grain,
                     depth2d<float> shadow,bool plant) {
    if (v.detail<=.001f) return v.color;
    constexpr sampler repeatTile(coord::normalized, address::repeat, filter::linear, mip_filter::linear);
    // Triplanar height and finite differences, in body-fixed coordinates.
    // The projected Sun is in the same frame as the texture gradients.
    float3 axis=v.weight*rsqrt(max(1.e-6f,dot(v.weight,v.weight)));
    float3 weights=max(axis*axis*axis*axis-.003f,float3(0.f));
    weights/=max(.001f,dot(weights,float3(1.f)));
    float3 gradient=float3(0.f);
    float field=0.f,graininess=0.f;
    bool leaf=plant && v.material>=1 && v.material<=3;
    float3 dx=dfdx(v.uv),dy=dfdy(v.uv);
    for (int i=0;i<3;i++) {
        if (weights[i]<=0.f) continue;
        float2 uv=i==0?v.uv.yz:i==1?v.uv.zx:v.uv.xy;
        float2 x=i==0?dx.yz:i==1?dx.zx:dx.xy;
        float2 y=i==0?dy.yz:i==1?dy.zx:dy.xy;
        float3 rock=float3(grain.sample(repeatTile,uv,gradient2d(x,y)).rgb)-.5f;
        float3 soil=float3(grain.sample(repeatTile,uv*16.f,gradient2d(x*16.f,y*16.f)).rgb)-.5f;
        float3 grit=float3(grain.sample(repeatTile,uv*256.f,gradient2d(x*256.f,y*256.f)).rgb)-.5f;
        float3 fleck=float3(grain.sample(repeatTile,uv*4096.f,gradient2d(x*4096.f,y*4096.f)).rgb)-.5f;
        float3 f=leaf?.24f*grit+.76f*fleck:.21f*rock+.30f*soil+.32f*grit+.17f*fleck;
        field+=weights[i]*f.x;
        graininess+=weights[i]*(grit.x+.38f*soil.x);
        float2 g=weights[i]*f.yz;
        gradient+=i==0?float3(0.f,g):i==1?float3(g.y,0.f,g.x):float3(g,0.f);
    }
    float3 sun=float3x3(s.east.xyz,s.vertical.xyz,s.south.xyz)*s.sun.xyz;
    // Remove the normal component to form a perturbation in the local
    // tangent plane. Retain the large-scale lighting already in the vertices.
    float3 slope=gradient-axis*dot(gradient,axis);
    float relief=dot(sun,slope);
    float occlusion=shadowLight(v.relative,s,shadow);
    float3 transmission=mix(float3(.56f,.65f,.79f),float3(1.f),occlusion);
    float3 albedo=float3(v.color.rgb);
    if (leaf) {
        float3 eye=-normalize(v.relative);
        float3 view=float3x3(s.east.xyz,s.vertical.xyz,s.south.xyz)*eye;
        float edge=1.f-saturate(abs(dot(axis,view)));
        // Small perforations break up silhouettes without sorting trees.
        // Mip filtering removes the holes when leaves fall below a pixel.
        if (field+.10f*graininess<-.26f+.17f*edge) discard_fragment();
        float light=saturate(-dot(s.sun.xyz,eye))*s.sun.w;
        albedo*=1.f+.96f*field+.61f*graininess-.56f*relief;
        albedo+=float3(.17f,.19f,.044f)*light*(.32f+edge)*occlusion;
        transmission=mix(transmission,float3(1.f),.24f);
    } else {
        float crag=plant && v.material==4?1.f:smoothstep(.09f,.48f,1.f-abs(dot(s.vertical.xyz,axis)));
        float cleft=1.f-smoothstep(0.f,.11f,abs(field+.20f*graininess));
        float textureLight=field*.89f-relief*1.17f+graininess*.15f-crag*.27f*cleft;
        float meadow=smoothstep(.008f,.075f,albedo.g-albedo.b);
        albedo+=meadow*graininess*float3(.14f,.069f,-.062f)*v.detail;
        albedo*=1.f+clamp(textureLight,-.6f,.68f)*v.detail;
    }
    return half4(half3(albedo*transmission+engineLight(v.relative,s)),1.h);
}

fragment half4 groundFragment(Surface v [[stage_in]],constant Scene& s [[buffer(0)]],
                              texture2d<half> grain [[texture(1)]],depth2d<float> shadow [[texture(2)]]) {
    return groundMaterial(v,s,grain,shadow,false);
}
fragment half4 foliageFragment(Surface v [[stage_in]],constant Scene& s [[buffer(0)]],
                               texture2d<half> grain [[texture(1)]],depth2d<float> shadow [[texture(2)]]) {
    return groundMaterial(v,s,grain,shadow,true);
}

// Extract bloom at one sixteenth of the pixel count. Bilinear taps cover
// all 16 source pixels, including thin lamps and the edge of a nozzle.
kernel void highlights(uint2 xy [[thread_position_in_grid]],texture2d<half> color [[texture(0)]],
                       texture2d<half,access::write> halo [[texture(1)]]) {
    if (xy.x>=halo.get_width() || xy.y>=halo.get_height()) return;
    constexpr sampler filtering(coord::pixel,address::clamp_to_edge,filter::linear);
    float2 p=float2(xy)*4.f+1.f;
    half3 glow=half3(0.h);
    for (int i=0;i<4;i++) {
        half3 c=color.sample(filtering,p+float2(i&1?2:0,i&2?2:0),level(0)).rgb;
        glow+=c*smoothstep(.83h,1.h,max(c.r,max(c.g,c.b)));
    }
    halo.write(half4(.25h*glow,1.h),xy);
}

// The final pass writes tightly packed BGRA directly to shared memory, so
// AppKit needs no staging blit or CPU repacking when the window is resized.
kernel void develop(uint2 xy [[thread_position_in_grid]],texture2d<half> color [[texture(0)]],
                    texture2d<half> halo [[texture(1)]],device uint* pixels [[buffer(0)]],
                    constant uint2& size [[buffer(1)]],constant float& hudHeight [[buffer(2)]]) {
    if (any(xy>=size)) return;
    constexpr sampler filtering(coord::pixel,address::clamp_to_edge,filter::linear);
    float2 source=(float2(xy)+.5f)*float2(color.get_width(),color.get_height())/float2(size);
    float2 uv=source*.25f;
    half3 glow=half3(0.h);
    for (int i=0;i<4;i++) {
        float2 offset=float2(i&1?1.f:-1.f,i&2?1.f:-1.f);
        glow+=halo.sample(filtering,uv+offset*.94f,level(0)).rgb;
        glow+=halo.sample(filtering,uv+offset*float2(2.8f,.3f),level(0)).rgb*.38h;
        glow+=halo.sample(filtering,uv+offset*float2(.3f,2.8f),level(0)).rgb*.38h;
    }
    half3 c=color.sample(filtering,source,level(0)).rgb;
    half2 ndc=half2((float2(xy)+.5f)/float2(size))-.5h;
    // Gentle contrast around the midtones and falloff at the image edges.
    c+=.28h*c*(c-.50h)*(1.h-c);
    c*=1.025h-.32h*dot(ndc,ndc);
    c+=glow*.019h*(1.h-.68h*c);
    // Fold the wide instrument gradients into the resolve pass. AppKit
    // still composites vector text, gauges and icons at native resolution.
    if (hudHeight>0.f) {
        float y=(float(xy.y)+.5f)*hudHeight/float(size.y);
        float shade=1.f-saturate(min(y/134.f,(hudHeight-y)/144.f));
        c=mix(c,half3(2,9,22)/255.h,half(shade*.94f));
    }
    uint3 bgr=uint3(saturate(c.bgr)*255.h+.5h);
    pixels[xy.y*size.x+xy.x]=bgr.x|(bgr.y<<8)|(bgr.z<<16)|0xff000000u;
}
)MSL";
} // namespace viewer::three
