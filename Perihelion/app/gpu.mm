#include "gpu.hpp"
#include "weather.hpp"
#include "gpuShaders.hpp"
#include "skyShaders.hpp"

#import <Metal/Metal.h>

#include <algorithm>
#include <vector>

namespace viewer::three {
namespace {
// Keep the C++ and Metal layouts explicit. In particular packed_float3 in a
// device buffer is 12 bytes, unlike a SIMD float3 or a constant float4.
// AppKit can queue the image for presentation after the next draw starts.
// The provider owns a lease on the underlying Metal buffer until release.
struct SharedImage { id<MTLBuffer> data=nil; };
using Lease=std::shared_ptr<SharedImage>;
struct Size { unsigned width,height; };
struct Point { float x,y,z; };
struct Triangle { Point a,b,c; std::array<Color,3> colors,normals; };
struct alignas(16) Four { float x,y,z,w; };
struct Scene {
    Four right,up,forward,projection,screen;
    Four sun,zenith,horizon,haze,atmosphere,east,vertical,south;
    Four viewport,subject,lightX,lightY,engine;
};
struct Object { Four origin,x,y,z,world; };
static_assert(sizeof(Triangle)==60 && sizeof(Scene)==288 && sizeof(Object)==80);
static_assert(int(Paint::dust)==6 && int(Paint::exhaust)==4 && int(Paint::solid)==0 && int(Paint::terrain)==1 && int(Paint::glow)==2 && int(Paint::shadow)==3);
constexpr auto colorFormat=MTLPixelFormatBGRA8Unorm;
constexpr auto depthFormat=MTLPixelFormatDepth32Float;

Point point(V v) { return {float(v.x),float(v.y),float(v.z)}; }
Four four(V v,double w=0) { return {float(v.x),float(v.y),float(v.z),float(w)}; }
Four rgb(Color c,double w=0) {
    return {float((c>>16)&255)/255,float((c>>8)&255)/255,float(c&255)/255,float(w)};
}

Scene uniforms(int w,int h,const Lens& lens,const Sky& sky) {
    V sun=normalized(sky.sun);
    if (dot3(sun,sun)<.5) sun=normalized({.58,.74,.34});
    const double altitude=std::max(0.,sky.altitude),radius=std::max(1.,sky.radius);
    const double t=altitude/(radius+altitude);
    const double limb=-std::sqrt(t*(2-t));
    const auto x=normalized(cross3(sun,std::abs(sun.z)>.94?V{0,1,0}:V{0,0,1}));
    const auto y=cross3(sun,x);
    const auto scale=sky.shadowRadius>0 && sky.light>.015?1./sky.shadowRadius:0.;
    return {
        four(lens.right),four(lens.up),four(lens.forward),
        {float(2*lens.focal/w),float(2*lens.focal/h),float(2*lens.cx/w-1),float(1-2*lens.cy/h)},
        {float(lens.cx),float(lens.cy),float(1/lens.focal),float(std::clamp(sky.stars,0.,1.))},
        four(sun,std::clamp(sky.light,0.,1.)),rgb(sky.zenith),rgb(sky.horizon,limb),rgb(sky.haze,Weather::cloudTop-Weather::cloudBase),
        {float(altitude),float(radius),float(std::clamp(sky.air,0.,1.)),float(std::max(1.,sky.fogRange))},
        four(sky.east,sky.textureOrigin.x),four(sky.up,sky.textureOrigin.y),four(sky.south,sky.textureOrigin.z),
        {float(w),float(h),float(std::max(0.,lens.eye.y)),float(sky.terrestrial?Weather::cloudBase:0.)},
        four(sky.subject-lens.eye,scale),four(x,sky.studio),four(y,sky.hudHeight),four(sky.plumeLight-lens.eye,sky.intensity)
    };
}

std::vector<Four> makeStars() {
    // Match the CPU sky's fixed directions, independent of simulation time.
    std::uint32_t seed=73;
    auto random=[&] {seed=1664525u*seed+1013904223u;return seed/2147483648.-1;};
    std::vector<Four> stars;
    for (int i=0;i<8500;++i) {
        V v{random(),random(),random()};
        if (dot3(v,v)<1.) stars.push_back(four(normalized(v),.2+.07*((stars.size()+1)%11)));
    }
    return stars;
}
} // namespace

struct GPU::Impl {
    id<MTLDevice> device=nil;
    id<MTLCommandQueue> queue=nil;
    id<MTLRenderPipelineState> background=nil,stars=nil,surface=nil,weatherPass=nil,flame=nil;
    id<MTLRenderPipelineState> ground=nil,foliage=nil,effect=nil,occluders=nil;
    id<MTLDepthStencilState> skyDepth=nil,solidDepth=nil,shadowDepth=nil,emissionDepth=nil;
    id<MTLComputePipelineState> atmospherePass=nil,highlights=nil,develop=nil;
    id<MTLTexture> shadow=nil,skyNoise=nil,volume=nil,halo=nil;
    id<MTLTexture> color=nil,depth=nil,clouds=nil,material=nil,multisample=nil;
    id<MTLBuffer> triangles=nil,points=nil;
    std::array<Lease,3> pool;
    Size output{};
    id<MTLBuffer> pixels=nil;
    id<MTLCommandBuffer> command=nil;
    id<MTLRenderCommandEncoder> encoder=nil;
    NSUInteger samples=1;
    NSUInteger width=0,height=0,offset=0;
    struct Batch {
        id<MTLBuffer> data;
        NSUInteger begin,count;
        Object pose;
        Paint mode;
        NSUInteger firstFoliage;
    };
    std::vector<Batch> batches;
    std::size_t weatherIndex=0;
    bool useWeather=false;
    Lens lens{};
    Scene scene{};
    bool failed=false;
    double elapsed=0;

    bool fail(NSString* reason,NSError* error=nil) {
        if (!failed) NSLog(@"Perihelion Metal renderer unavailable (%@). %@ Using CPU rendering.",
                           reason,error.localizedDescription ?: @"");
        failed=true;
        return false;
    }

    id<MTLRenderPipelineState> pipeline(id<MTLLibrary> library,NSString* vertex,NSString* fragment,
                                        bool blend,bool premultiplied=false,bool emissive=false) {
        auto desc=[MTLRenderPipelineDescriptor new];
        desc.label=vertex;
        desc.vertexFunction=[library newFunctionWithName:vertex];
        desc.fragmentFunction=[library newFunctionWithName:fragment];
        if (!desc.vertexFunction || !desc.fragmentFunction) {
            fail(vertex);
            return nil;
        }
        desc.rasterSampleCount=samples;
        desc.depthAttachmentPixelFormat=depthFormat;
        auto attachment=desc.colorAttachments[0];
        attachment.pixelFormat=colorFormat;
        attachment.blendingEnabled=blend;
        if (blend) {
            attachment.sourceRGBBlendFactor=premultiplied?MTLBlendFactorOne:MTLBlendFactorSourceAlpha;
            attachment.destinationRGBBlendFactor=emissive?MTLBlendFactorOne:MTLBlendFactorOneMinusSourceAlpha;
            attachment.sourceAlphaBlendFactor=MTLBlendFactorOne;
            attachment.destinationAlphaBlendFactor=MTLBlendFactorOneMinusSourceAlpha;
        }
        NSError* error=nil;
        auto state=[device newRenderPipelineStateWithDescriptor:desc error:&error];
        if (!state) fail(vertex,error);
        return state;
    }

    id<MTLDepthStencilState> depthState(bool test,bool write,bool light=false) {
        auto desc=[MTLDepthStencilDescriptor new];
        desc.depthCompareFunction=light?MTLCompareFunctionLess:test?MTLCompareFunctionGreater:MTLCompareFunctionAlways;
        desc.depthWriteEnabled=write;
        return [device newDepthStencilStateWithDescriptor:desc];
    }

    id<MTLComputePipelineState> compute(id<MTLLibrary> library,NSString* name) {
        NSError* error=nil;
        auto kernel=[library newFunctionWithName:name];
        if (!kernel) { fail(name); return nil; }
        auto result=[device newComputePipelineStateWithFunction:kernel error:&error];
        if (!result) fail(name,error);
        return result;
    }

    bool initialize() {
        device=MTLCreateSystemDefaultDevice();
        if (!device) return fail(@"no Metal device");
        samples=[device supportsTextureSampleCount:4]?4:1;
        queue=[device newCommandQueue];
        if (!queue) return fail(@"command queue");
        NSError* error=nil;
        auto source=[[NSString stringWithUTF8String:landscapeMetal] stringByAppendingString:[NSString stringWithUTF8String:skyMetal]];
        id<MTLLibrary> library=[device newLibraryWithSource:source options:nil error:&error];
        if (!library) return fail(@"shader compilation",error);
        background=pipeline(library,@"skyVertex",@"skyFragment",false);
        stars=pipeline(library,@"starVertex",@"starFragment",true);
        weatherPass=pipeline(library,@"skyVertex",@"weatherFragment",true,true);
        flame=pipeline(library,@"faceVertex",@"effectFragment",true,false,true);
        effect=pipeline(library,@"faceVertex",@"effectFragment",true);
        surface=pipeline(library,@"faceVertex",@"hardwareFragment",false);
        ground=pipeline(library,@"faceVertex",@"groundFragment",false);
        foliage=pipeline(library,@"faceVertex",@"foliageFragment",false);
        if (failed) return false;
        skyDepth=depthState(false,false);
        solidDepth=depthState(true,true);
        shadowDepth=depthState(true,true,true);
        emissionDepth=depthState(true,false);
        if (!emissionDepth || !skyDepth || !solidDepth || !shadowDepth) return fail(@"depth state");
        auto caster=[MTLRenderPipelineDescriptor new];
        caster.vertexFunction=[library newFunctionWithName:@"occluderVertex"];
        caster.depthAttachmentPixelFormat=depthFormat;
        occluders=[device newRenderPipelineStateWithDescriptor:caster error:&error];
        if (!occluders) return fail(@"local shadows",error);
        atmospherePass=compute(library,@"makeWeather");
        highlights=compute(library,@"highlights");
        develop=compute(library,@"develop");
        if (failed) return false;
        auto map=[MTLTextureDescriptor texture2DDescriptorWithPixelFormat:depthFormat
            width:1536 height:1536 mipmapped:NO];
        map.storageMode=MTLStorageModePrivate;
        map.usage=MTLTextureUsageRenderTarget|MTLTextureUsageShaderRead;
        shadow=[device newTextureWithDescriptor:map];
        if (!shadow) return fail(@"shadow texture");
        constexpr int n=Weather::cloudSide;
        auto noise=[MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatR16Float
            width:n height:n mipmapped:YES];
        noise.usage=MTLTextureUsageShaderRead;
        skyNoise=[device newTextureWithDescriptor:noise];
        if (!skyNoise) return fail(@"cloud noise");
        const auto& original=Weather::cloudTile();
        std::vector<_Float16> values(original.begin(),original.end());
        [skyNoise replaceRegion:MTLRegionMake2D(0,0,n,n) mipmapLevel:0
                      withBytes:values.data() bytesPerRow:n*sizeof(_Float16)];
        constexpr int side=Weather::tileSide;
        auto desc=[MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA8Unorm
                width:side height:side mipmapped:YES];
        desc.usage=MTLTextureUsageShaderRead;
        material=[device newTextureWithDescriptor:desc];
        if (!material) return fail(@"terrain detail texture");
        [material replaceRegion:MTLRegionMake2D(0,0,side,side) mipmapLevel:0
                      withBytes:Weather::surfaceTile().data() bytesPerRow:4*side];
        // Bake one periodic density volume per renderer. The shader spends
        // a single trilinear read per sample on the billow shapes in flight.
        auto bake=compute(library,@"makeBillows");
        if (!bake) return false;
        constexpr NSUInteger edge=128;
        auto cloud=[MTLTextureDescriptor new];
        cloud.textureType=MTLTextureType3D;
        cloud.width=edge;
        cloud.height=edge;
        cloud.depth=edge;
        cloud.pixelFormat=MTLPixelFormatR8Unorm;
        cloud.storageMode=MTLStorageModePrivate;
        cloud.usage=MTLTextureUsageShaderRead|MTLTextureUsageShaderWrite;
        volume=[device newTextureWithDescriptor:cloud];
        if (!volume) return fail(@"cloud volume");
        auto upload=[queue commandBuffer];
        auto fill=[upload computeCommandEncoder];
        if (!fill) return fail(@"cloud volume encoder");
        [fill setComputePipelineState:bake];
        [fill setTexture:volume atIndex:0];
        [fill dispatchThreadgroups:MTLSizeMake(edge/8,edge/4,edge/4) threadsPerThreadgroup:MTLSizeMake(8,4,4)];
        [fill endEncoding];
        auto blit=[upload blitCommandEncoder];
        [blit generateMipmapsForTexture:skyNoise];
        [blit generateMipmapsForTexture:material];
        [blit endEncoding];
        [upload commit];
        const auto directions=makeStars();
        points=[device newBufferWithBytes:directions.data() length:directions.size()*sizeof(Four)
                                  options:MTLResourceStorageModeShared];
        if (!points) return fail(@"star buffer");
        return true;
    }

    bool resize(NSUInteger w,NSUInteger h) {
        if (width==w && height==h) return true;
        width=w;
        height=h;
        auto layer=[MTLTextureDescriptor texture2DDescriptorWithPixelFormat:colorFormat
            width:(w+1)/2 height:(h+1)/2 mipmapped:NO];
        layer.storageMode=MTLStorageModePrivate;
        layer.usage=MTLTextureUsageShaderRead|MTLTextureUsageShaderWrite;
        clouds=[device newTextureWithDescriptor:layer];
        layer.width=(w+3)/4;
        layer.height=(h+3)/4;
        halo=[device newTextureWithDescriptor:layer];
        auto desc=[MTLTextureDescriptor texture2DDescriptorWithPixelFormat:colorFormat width:w height:h mipmapped:NO];
        desc.storageMode=MTLStorageModePrivate;
        desc.usage=MTLTextureUsageRenderTarget|MTLTextureUsageShaderRead;
        color=[device newTextureWithDescriptor:desc];
        desc.usage=MTLTextureUsageRenderTarget;
        if (samples>1) {
            desc.textureType=MTLTextureType2DMultisample;
            desc.sampleCount=samples;
            // Color resolves into the ordinary target. No samples need to
            // survive this pass on a tile-based Apple GPU.
            if ([device supportsFamily:MTLGPUFamilyApple1])
                desc.storageMode=MTLStorageModeMemoryless;
            multisample=[device newTextureWithDescriptor:desc];
            if (!multisample) return fail(@"multisample target");
        }
        desc.pixelFormat=depthFormat;
        depth=[device newTextureWithDescriptor:desc];
        if (!color || !depth || !halo || !clouds) return fail(@"render targets");
        return true;
    }

    bool start(int w,int h,Lens camera,Sky atmosphere) {
        if (failed || w<1 || h<1 || w>16384 || h>16384 || !(camera.focal>0)) return false;
        if (!device && !initialize()) return false;
        if (!resize(w,h)) return false;
        lens=camera;
        scene=uniforms(w,h,camera,atmosphere);
        offset=0;
        batches.clear();
        weatherIndex=0;
        useWeather=false;
        return true;
    }

    bool beginColor() {
        auto pass=[MTLRenderPassDescriptor renderPassDescriptor];
        pass.colorAttachments[0].texture=samples>1?multisample:color;
        if (samples>1) pass.colorAttachments[0].resolveTexture=color;
        pass.colorAttachments[0].loadAction=MTLLoadActionDontCare;
        pass.colorAttachments[0].storeAction=samples>1?MTLStoreActionMultisampleResolve:MTLStoreActionStore;
        pass.depthAttachment.texture=depth;
        pass.depthAttachment.loadAction=MTLLoadActionClear;
        pass.depthAttachment.clearDepth=0;
        pass.depthAttachment.storeAction=MTLStoreActionDontCare;
        encoder=[command renderCommandEncoderWithDescriptor:pass];
        if (!encoder) return fail(@"render encoder");
        [encoder setVertexBytes:&scene length:sizeof(scene) atIndex:0];
        [encoder setFragmentBytes:&scene length:sizeof(scene) atIndex:0];
        [encoder setRenderPipelineState:background];
        [encoder setDepthStencilState:skyDepth];
        [encoder drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
        if (scene.screen.w>.02f) {
            [encoder setRenderPipelineState:stars];
            [encoder setVertexBuffer:points offset:0 atIndex:1];
            [encoder drawPrimitives:MTLPrimitiveTypePoint vertexStart:0 vertexCount:points.length/sizeof(Four)];
        }
        [encoder setRenderPipelineState:surface];
        [encoder setFragmentTexture:material atIndex:1];
        [encoder setFragmentTexture:shadow atIndex:2];
        [encoder setFragmentTexture:skyNoise atIndex:3];
        return true;
    }

    void draw(const Mesh& mesh,const Transform& pose,Paint mode) {
        // The CPU renderer still uses the earlier planar shadow draw.
        // On Metal the opaque mesh serves as its own caster.
        if (failed || mesh.faces.empty() || mode==Paint::shadow) return;
        const NSUInteger bytes=mesh.faces.size()*sizeof(Triangle);
        if (!triangles || offset+bytes>triangles.length) {
            // The command buffer retains prior allocations until completion.
            // Reuse the largest allocation across frames, never overwrite a
            // previous draw's vertices while its command is being recorded.
            const auto capacity=std::max({bytes,NSUInteger(4096),2*triangles.length});
            triangles=[device newBufferWithLength:capacity options:MTLResourceStorageModeShared];
            if (!triangles) {
                fail(@"triangle buffer");
                return;
            }
            offset=0;
        }
        auto out=reinterpret_cast<Triangle*>(static_cast<unsigned char*>(triangles.contents)+offset);
        const bool corners=mesh.colors.size()==mesh.faces.size();
        for (std::size_t k=0;k<mesh.faces.size();++k) {
            const auto& f=mesh.faces[k];
            const auto colors=corners?mesh.colors[k]:std::array{f.color,f.color,f.color};
            const auto normals=k<mesh.normals.size()?mesh.normals[k]:std::array<Color,3>{};
            out[k]={point(f.a),point(f.b),point(f.c),colors,normals};
        }

        const Object obj{four(pose.base-lens.eye),four(pose.x),four(pose.y),four(pose.z),
                         four(pose.base,int(mode))};
        batches.push_back({triangles,offset,3*mesh.faces.size(),obj,mode,3*mesh.firstFoliage});
        offset+=(bytes+255)&~NSUInteger(255);
    }

    void weather(const Weather&) {
        weatherIndex=batches.size();
        useWeather=scene.atmosphere.z>0 && (scene.viewport.w>0 || scene.viewport.z>2500.f);
    }

    void encode(const Batch& b,NSUInteger start=0,NSUInteger count=0) {
        [encoder setVertexBytes:&b.pose length:sizeof(Object) atIndex:1];
        [encoder setVertexBuffer:b.data offset:b.begin atIndex:2];
        [encoder drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:start vertexCount:(count?count:b.count-start)];
    }

    bool drawShadows() {
        if (!scene.subject.w) return true;
        auto pass=[MTLRenderPassDescriptor renderPassDescriptor];
        pass.depthAttachment.texture=shadow;
        pass.depthAttachment.loadAction=MTLLoadActionClear;
        pass.depthAttachment.clearDepth=1;
        pass.depthAttachment.storeAction=MTLStoreActionStore;
        encoder=[command renderCommandEncoderWithDescriptor:pass];
        if (!encoder) return fail(@"shadow encoder");
        [encoder setRenderPipelineState:occluders];
        [encoder setDepthStencilState:shadowDepth];
        [encoder setVertexBytes:&scene length:sizeof(scene) atIndex:0];
        [encoder setDepthBias:.00008f slopeScale:1.55f clamp:.003f];
        for (const auto& b:batches) {
            if (b.mode==Paint::solid) encode(b);
            else if (b.mode==Paint::terrain && b.firstFoliage && b.firstFoliage<b.count)
                encode(b,b.firstFoliage);
        }
        [encoder endEncoding];
        encoder=nil;
        return true;
    }

    bool dispatch(id<MTLComputePipelineState> state,id<MTLTexture> input,id<MTLTexture> other,
                  NSUInteger w,NSUInteger h) {
        auto pass=[command computeCommandEncoder];
        if (!pass) return fail(@"compute encoder");
        [pass setComputePipelineState:state];
        [pass setTexture:input atIndex:0];
        [pass setTexture:other atIndex:1];
        if (state==develop) {
            [pass setBuffer:pixels offset:0 atIndex:0];
            [pass setBytes:&output length:sizeof(output) atIndex:1];
            [pass setBytes:&scene.lightY.w length:sizeof(float) atIndex:2];
        }
        if (state==atmospherePass) {
            [pass setTexture:volume atIndex:2];
            [pass setBytes:&scene length:sizeof(scene) atIndex:0];
        }
        [pass dispatchThreadgroups:MTLSizeMake((w+15)/16,(h+7)/8,1) threadsPerThreadgroup:MTLSizeMake(16,8,1)];
        [pass endEncoding];
        return true;
    }

    bool finish() {
        if (failed) return false;
        command=[queue commandBuffer];
        command.label=@"Perihelion surface";
        if (!command) return fail(@"frame command");
        if (useWeather && !dispatch(atmospherePass,skyNoise,clouds,clouds.width,clouds.height)) return false;
        if (!drawShadows() || !beginColor()) return false;
        for (size_t i=0;i<=batches.size();++i) {
            if (useWeather && i==weatherIndex) {
                const float inverseSize[]={1.f/width,1.f/height};
                [encoder setRenderPipelineState:weatherPass];
                [encoder setDepthStencilState:skyDepth];
                [encoder setFragmentTexture:clouds atIndex:0];
                [encoder setFragmentBytes:inverseSize length:sizeof(inverseSize) atIndex:1];
                [encoder drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
            }
            if (i==batches.size()) break;
            const auto& b=batches[i];
            const bool additive=b.mode==Paint::exhaust,smoke=b.mode==Paint::dust;
            [encoder setDepthStencilState:(additive || smoke)?emissionDepth:solidDepth];
            if (b.mode==Paint::terrain) {
                [encoder setRenderPipelineState:ground];
                encode(b,0,b.firstFoliage);
                if (b.firstFoliage && b.firstFoliage<b.count) {
                    [encoder setRenderPipelineState:foliage];
                    encode(b,b.firstFoliage);
                }
            } else {
                [encoder setRenderPipelineState:additive?flame:(smoke || b.mode==Paint::glow)?effect:surface];
                encode(b);
            }
        }
        [encoder endEncoding];
        encoder=nil;
        if (!dispatch(highlights,color,halo,halo.width,halo.height) ||
            !dispatch(develop,color,halo,output.width,output.height)) return false;
        [command commit];
        [command waitUntilCompleted];
        if (command.status!=MTLCommandBufferStatusCompleted) return fail(@"frame execution",command.error);
        elapsed=1000.*std::max(0.,command.GPUEndTime-command.GPUStartTime);
        command=nil;
        return true;
    }

    CGImageRef copyFrame(unsigned w,unsigned h) {
        if (!w || !h || w>16384 || h>16384 || failed) return nullptr;
        output={w,h};
        Lease target;
        for (auto& slot:pool) {
            if (!slot) slot=std::make_shared<SharedImage>();
            if (slot.use_count()==1) { target=slot; break; }
        }
        // Never overwrite an image the compositor still holds.
        if (!target) target=std::make_shared<SharedImage>();
        const NSUInteger bytes=4*w*h;
        if (target->data.length<bytes)
            target->data=[device newBufferWithLength:bytes options:MTLResourceStorageModeShared];
        pixels=target->data;
        if (!pixels || !finish()) return nullptr;
        auto* lease=new Lease(std::move(target));
        auto provider=CGDataProviderCreateWithData(lease,pixels.contents,bytes,
            [](void* info,const void*,size_t) {delete static_cast<Lease*>(info);});
        if (!provider) {delete lease; return nullptr;}
        auto space=CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
        auto format=CGBitmapInfo(unsigned(kCGBitmapByteOrder32Little)|unsigned(kCGImageAlphaNoneSkipFirst));
        auto image=CGImageCreate(w,h,8,32,w*4,space,format,provider,nullptr,true,kCGRenderingIntentDefault);
        CGColorSpaceRelease(space);
        CGDataProviderRelease(provider);
        return image;
    }
};

GPU::GPU() : impl(std::make_unique<Impl>()) {}
GPU::~GPU()=default;

bool GPU::start(int w,int h,Lens camera,Sky atmosphere) {
    @autoreleasepool { return impl->start(w,h,camera,atmosphere); }
}

void GPU::draw(const Mesh& mesh,const Transform& pose,Paint mode) {
    impl->draw(mesh,pose,mode);
}

void GPU::weather(const Weather& layer) { impl->weather(layer); }

CGImageRef GPU::copyFrame(int w,int h) {
    @autoreleasepool { return impl->copyFrame(w,h); }
}

double GPU::milliseconds() const { return impl->elapsed; }

} // namespace viewer::three
