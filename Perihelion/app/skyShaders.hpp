#pragma once

// Appended to landscapeMetal. The CPU path uses a single shell in weather.cpp.
// Both paths use the same planet-fixed noise tile.
namespace viewer::three {
inline constexpr char skyMetal[] = R"MSL(
float skyNoise(texture2d<half> tile,float3 n,float frequency,float lod=0.f) {
    constexpr sampler repeatTile(coord::normalized,address::repeat,filter::linear,mip_filter::nearest);
    float3 w=n*n;
    w=max(w*w-.002f,float3(0.f));
    w/=dot(w,float3(1.f));
    float3 p=n*(frequency/1024.f);
    float value=0.f;
    // The soft cutoff and tile coordinates match field() in weather.cpp.
    if (w.x>0.f) value+=w.x*tile.sample(repeatTile,p.yz+float2(.5f,143.5f)/1024.f,level(lod)).r;
    if (w.y>0.f) value+=w.y*tile.sample(repeatTile,p.zx+float2(.5f,719.5f)/1024.f,level(lod)).r;
    if (w.z>0.f) value+=w.z*tile.sample(repeatTile,p.xy+float2(.5f,367.5f)/1024.f,level(lod)).r;
    return value;
}

// Periodic cellular noise. At the edges, wrap the random feature point
// indices but preserve the distance to the unwrapped cell in the volume.
float billow(float3 p,int side) {
    float3 v=p*float(side);
    int3 cell=int3(floor(v));
    float3 u=fract(v);
    float closest=2.f;
    for (int z=-1;z<=1;z++) for (int y=-1;y<=1;y++) for (int x=-1;x<=1;x++) {
        int3 offset=int3(x,y,z);
        uint3 key=uint3((cell+offset+side)%side);
        uint h=(key.x*73856093u)^(key.y*19349663u)^(key.z*83492791u);
        h^=h>>16; h*=0x7feb352du; h^=h>>15; h*=0x846ca68bu; h^=h>>16;
        float3 seed=float3(uint3(h,h>>10,h>>20)&1023u)*(1.f/1024.f);
        float3 delta=float3(offset)+.12f+.76f*seed-u;
        closest=min(closest,dot(delta,delta));
    }
    return 1.f-sqrt(closest);
}
kernel void makeBillows(uint3 xyz [[thread_position_in_grid]],
                        texture3d<half,access::write> volume [[texture(0)]]) {
    float3 p=(float3(xyz)+.5f)/float(volume.get_width());
    float shape=.51f*billow(p,6)+.28f*billow(p,13)+.14f*billow(p,28)+.07f*billow(p,57);
    volume.write(half4(half(saturate(1.33f*shape-.18f))),xyz);
}

float4 layerOver(float4 old,float3 rgb,float opacity) {
    return mix(old,float4(saturate(rgb),1.f),opacity);
}

// First visible interval in the spherical cloud layer, in metres along a
// unit ray. Stable roots near the observer keep an aircraft crossing the
// base or top from snapping to the opposite side of the layer.
float2 cloudInterval(float h,float R,float dy,float base,float top,float elevation) {
    float b=(R+h)*dy;
    float outer=(h-top)*(2.f*R+h+top),inner=(h-base)*(2.f*R+h+base);
    float disc=b*b-outer;
    if (disc<=0.f || (h>=top && dy>=0.f)) return float2(0.f);
    float start=0.f;
    float end=dy>0.f?-outer/(sqrt(disc)+b):sqrt(disc)-b;
    if (h<base) {
        if (elevation<0.f) return float2(0.f); // blocked by the planet
        float root=sqrt(b*b-inner);
        start=dy>0.f?-inner/(root+b):root-b;
    } else {
        if (h>=top) start=outer/end;
        if (b<0.f && b*b>inner) end=inner/(sqrt(b*b-inner)-b);
    }
    return float2(start,end);
}

// A broad coverage field, a cloud body, then finer erosion. Height modifies
// both the envelope and the detail, so slanted rays cut through billows.
// The sun probe uses only the first two frequencies.
float cloudMass(float field,float z) {
    float envelope=smoothstep(.0f,.17f,z)*(1.f-smoothstep(.32f,1.f,z));
    return envelope*smoothstep(.032f,.53f,field-.34f*(1.f-envelope));
}
float4 clouds(float3 d,float2 bounds,constant Scene& s,texture2d<half> tile,float below,float jitter,texture3d<half> volume) {
    constexpr sampler repeatVolume(coord::normalized,address::repeat,filter::linear);
    float R=s.atmosphere.y,h=s.viewport.z,eye=R+h,base=s.viewport.w,depth=s.haze.w;
    // Bound the integration range of a nearly horizontal path through the
    // layer. Distant chords at the limb are already washed out by haze.
    bounds.y=min(bounds.y,bounds.x+31500.f);
    float b=eye*d.y,mid=.5f*(bounds.x+bounds.y);
    float3x3 body=float3x3(s.east.xyz,s.vertical.xyz,s.south.xyz);
    float3 local=normalize(mid*d+float3(0.f,eye,0.f));
    float3 sun=body*s.sun.xyz;
    float mu=dot(local,s.sun.xyz),day=smoothstep(-.16f,.17f,mu);
    float slant=abs(dot(d,local)),footprint=mid/max(.22f,slant);
    float farMix=smoothstep(55000.f,370000.f,mid);
    float fine=1.f-smoothstep(210000.f,880000.f,footprint);
    float wisps=1.f-smoothstep(18000.f,90000.f,footprint);
    float coverage=.38f+.39f*farMix;
    float3 center=body*local;
    float3 toward=sun-mu*center;
    float3 view=body*d;
    // Signed absolute position in the fixed volume, in units of one tile.
    const float3x3 tilt=float3x3(float3(.8f,.6f,0.f),float3(-.48f,.64f,.60f),float3(.36f,-.48f,.8f));
    float3 seed=eye*(tilt*s.vertical.xyz)*(1.f/16384.f);
    float3 delta=(tilt*view)*(1.f/16384.f);
    float3 rise=s.vertical.xyz;
    float warm=1.f-smoothstep(-.04f,.35f,mu);
    float forward=pow(saturate(dot(d,s.sun.xyz)),8.f);
    float3 direct=mix(float3(1.f,.993f,.942f),float3(1.f,.67f,.42f),warm);
    float3 ambient=mix(float3(.43f,.55f,.70f),float3(.37f,.36f,.42f),warm);
    float4 cloud=float4(0.f);
    // Fewer samples where the layer subtends only a few pixels. A fixed
    // pattern leaves paused and rewound frames identical, with no history.
    int steps=mid>190000.f?6:slant<.30f?20:11;
    float ds=(bounds.y-bounds.x)/float(steps);
    // Filter the horizontal footprint of a step as well as the pixel.
    // The sample phase is fixed per pixel, strongest at grazing incidence.
    float extent=max(mid*s.screen.z*.19f,.025f*ds*sqrt(saturate(1.f-slant*slant)));
    float lod=log2(max(1.f,extent*(109000.f/R)));
    float spread=.22f+.78f*(1.f-smoothstep(.20f,.54f,slant));
    float region=coverage*skyNoise(tile,center,4900.f,lod-4.48f);
    float heightTerm=(h-base)*(2.f*R+h+base),denom=depth*(2.f*(R+base)+depth);
    for (int i=0;i<steps;i++) {
        float shift=fract(jitter+.61803399f*float(i))-.5f;
        float t=bounds.x+(float(i)+.5f+shift*spread)*ds;
        float z=saturate((heightTerm+t*(2.f*b+t))/denom);
        float3 n=(eye*rise+t*view)/(R+base+z*depth);
        float broad=region;
        float medium=.62f*skyNoise(tile,n,24700.f,lod-2.14f);
        float field=broad+medium;
        float3 uv=seed+t*delta;
        if (fine>0.f) field+=1.42f*fine*(float(volume.sample(repeatVolume,uv,level(0)).r)-.5f);
        if (wisps>0.f) field+=.59f*wisps*(float(volume.sample(repeatVolume,uv.zxy*4.f,level(0)).r)-.5f);
        float rho=cloudMass(field,z);
        if (rho<.001f) continue;
        // Beer-Lambert extinction with optical depth per metre. Cap the
        // effective step near the limb to filter sparse, very long chords.
        float alpha=1.f-exp(-.0021f*rho*min(ds,1600.f));
        float lightField=broad+medium;
        if (fine<1.f) lightField=broad+.62f*skyNoise(tile,n+.00025f*toward,24700.f,lod-2.14f);
        if (fine>0.f) lightField+=1.36f*fine*(float(volume.sample(repeatVolume,uv+.083f*(tilt*sun),level(0)).r)-.5f);
        float shade=cloudMass(lightField,z+.38f*max(.15f,mu));
        float trans=exp(-1.36f*shade-1.10f*rho*(1.f-z));
        float3 lit=ambient*(.84f+.27f*z)+direct*(.61f+.31f*forward)*trans;
        float3 light=mix(float3(.075f,.108f,.18f),lit,day);
        cloud+=(1.f-cloud.a)*alpha*float4(light,1.f);
        if (cloud.a>.985f) break;
    }
    float above=smoothstep(base,base+depth,h);
    float haze=mix(smoothstep(6200.f,36000.f,mid),.76f*(1.f-smoothstep(.035f,.25f,slant)),above);
    haze*=smoothstep(0.f,6500.f,bounds.x+1700.f);
    cloud.rgb=mix(cloud.rgb,cloud.a*s.haze.rgb*(.25f+.75f*day),.53f*haze);
    cloud*=1.f-.78f*haze;
    float4 groundShade=float4(0.f);
    if (above>0.f && mu>.035f && below>.018f && cloud.a<.96f) {
        // Trace the ground hit back to the middle of the deck toward the
        // Sun. Cloud shadows need only the low-frequency coverage field.
        float g=h*(2.f*R+h),top=base+.5f*depth;
        float3 ground=g/(sqrt(max(0.f,b*b-g))-b)*d+float3(0.f,eye,0.f);
        float along=dot(ground,s.sun.xyz),gap=top*(2.f*R+top);
        float towardSun=gap/(sqrt(along*along+gap)+along);
        float3 shadow=body*((ground+towardSun*s.sun.xyz)/(R+top));
        float mask=coverage*skyNoise(tile,shadow,4900.f)+.62f*skyNoise(tile,shadow,24700.f);
        groundShade=layerOver(groundShade,float3(6,16,40)/255.f,.40f*smoothstep(-.02f,.55f,mask)
            *smoothstep(.035f,.25f,mu)*smoothstep(.018f,.2f,below)*smoothstep(0.f,8000.f,h-base));
    }
    return cloud+(1.f-cloud.a)*groundShade;
}

kernel void makeWeather(uint2 xy [[thread_position_in_grid]],constant Scene& s [[buffer(0)]],
                        texture2d<half> tile [[texture(0)]],
                        texture2d<half,access::write> layer [[texture(1)]],
                        texture3d<half> volume [[texture(2)]]) {
    uint2 size=uint2(layer.get_width(),layer.get_height());
    if (any(xy>=size)) return;
    float2 offset=((float2(xy)+.5f)*s.viewport.xy/float2(size)-s.screen.xy)*s.screen.z;
    float3 d=normalize(s.forward.xyz+offset.x*s.right.xyz-offset.y*s.up.xyz);
    float h=s.viewport.z,R=s.atmosphere.y,eye=R+h,base=s.viewport.w;
    float limb=sqrt(h*(2.f*R+h))/eye;
    float elevation=d.y+limb,below=max(0.f,-elevation),angle=max(0.f,elevation);
    float high=smoothstep(2500.f,26500.f,h);
    float4 color=float4(0.f);
    if (base>0.f) {
        float2 bounds=cloudInterval(h,R,d.y,base,base+s.haze.w,elevation);
        uint seed=xy.x*0x9e3779b9u+xy.y*0x85ebca6bu;
        seed^=seed>>16; seed*=0x846ca68bu; seed^=seed>>16;
        float jitter=float(seed&65535u)*(1.f/65536.f);
        if (bounds.y>bounds.x) color=clouds(d,bounds,s,tile,below,jitter,volume);
    }
    if (high>0.f && elevation>-.55f && elevation<.25f) {
        float mu=dot(normalize(float3(0,1,0)+limb*d),s.sun.xyz);
        float light=.08f+.92f*smoothstep(-.23f,.16f,mu);
        float twilight=1.f-smoothstep(0.f,.17f,abs(mu+.03f));
        float rim=exp(-angle*34.f-below*9.5f),core=exp(-angle*80.f-below*29.f);
        float amount=high*s.atmosphere.z;
        if (base>0.f) {
            color=layerOver(color,float3(21,113,244)*(light/255.f),.97f*amount*rim);
            color=layerOver(color,(float3(187,229,255)+twilight*float3(68,-70,-143))*(light/255.f),.98f*amount*core);
        } else color=layerOver(color,light*s.haze.rgb,amount*(.65f*rim+.35f*core));
    }
    layer.write(half4(color),xy);
}
)MSL";
} // namespace viewer::three
