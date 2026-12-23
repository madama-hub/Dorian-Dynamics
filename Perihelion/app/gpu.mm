#include "gpu.hpp"
#include "weather.hpp"
#include "gpuShaders.hpp"

#import <Metal/Metal.h>

#include <algorithm>
#include <cstring>

namespace viewer::three {
namespace {
// Keep the C++ and Metal layouts explicit. In particular packed_float3 in a
// device buffer is 12 bytes, unlike a SIMD float3 or a constant float4.
struct Point { float x,y,z; };
struct Triangle { Point a,b,c; std::array<Color,3> colors,normals; };
struct alignas(16) Four { float x,y,z,w; };
struct Scene {
    Four right,up,forward,projection,screen;
    Four sun,zenith,horizon,haze,atmosphere,east,vertical,south;
};
struct Object { Four origin,x,y,z,world; };
static_assert(sizeof(Triangle)==60 && sizeof(Scene)==208 && sizeof(Object)==80);
static_assert(int(Paint::exhaust)==4 && int(Paint::solid)==0 && int(Paint::terrain)==1 && int(Paint::glow)==2 && int(Paint::shadow)==3);
constexpr auto colorFormat=MTLPixelFormatBGRA8Unorm;
constexpr auto depthFormat=MTLPixelFormatDepth32Float_Stencil8;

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
    return {
        four(lens.right),four(lens.up),four(lens.forward),
        {float(2*lens.focal/w),float(2*lens.focal/h),float(2*lens.cx/w-1),float(1-2*lens.cy/h)},
        {float(lens.cx),float(lens.cy),float(1/lens.focal),float(std::clamp(sky.stars,0.,1.))},
        four(sun,std::clamp(sky.light,0.,1.)),rgb(sky.zenith),rgb(sky.horizon,limb),rgb(sky.haze),
        {float(altitude),float(radius),float(std::clamp(sky.air,0.,1.)),float(std::max(1.,sky.fogRange))},
        four(sky.east,sky.textureOrigin.x),four(sky.up,sky.textureOrigin.y),four(sky.south,sky.textureOrigin.z)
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
    id<MTLDepthStencilState> skyDepth=nil,solidDepth=nil,terrainDepth=nil,shadowDepth=nil,emissionDepth=nil;
    id<MTLTexture> color=nil,depth=nil,clouds=nil,material=nil,multisample=nil;
    id<MTLBuffer> triangles=nil,points=nil,pixels=nil;
    id<MTLCommandBuffer> command=nil;
    id<MTLRenderCommandEncoder> encoder=nil;
    NSUInteger samples=1;
    NSUInteger width=0,height=0,rowBytes=0,offset=0;
    Lens lens{};
    Scene scene{};
    bool failed=false,complete=false;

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
        desc.stencilAttachmentPixelFormat=depthFormat;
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

    id<MTLDepthStencilState> depthState(bool test,bool write,bool terrain=false,bool shadow=false) {
        auto desc=[MTLDepthStencilDescriptor new];
        desc.depthCompareFunction=test?MTLCompareFunctionGreater:MTLCompareFunctionAlways;
        desc.depthWriteEnabled=write;
        if (terrain || shadow || write) {
            // Only a terrain pixel tagged 1 can receive a shadow. Consume
            // that tag on the first hit so overlapping casters darken once.
            auto mask=[MTLStencilDescriptor new];
            mask.stencilCompareFunction=shadow?MTLCompareFunctionEqual:MTLCompareFunctionAlways;
            mask.depthStencilPassOperation=terrain?MTLStencilOperationReplace:MTLStencilOperationZero;
            desc.frontFaceStencil=mask;
            desc.backFaceStencil=mask;
        }
        return [device newDepthStencilStateWithDescriptor:desc];
    }

    bool initialize() {
        device=MTLCreateSystemDefaultDevice();
        if (!device) return fail(@"no Metal device");
        samples=[device supportsTextureSampleCount:4]?4:1;
        queue=[device newCommandQueue];
        if (!queue) return fail(@"command queue");
        NSError* error=nil;
        auto source=[NSString stringWithUTF8String:landscapeMetal];
        id<MTLLibrary> library=[device newLibraryWithSource:source options:nil error:&error];
        if (!library) return fail(@"shader compilation",error);
        background=pipeline(library,@"skyVertex",@"skyFragment",false);
        stars=pipeline(library,@"starVertex",@"starFragment",true);
        weatherPass=pipeline(library,@"skyVertex",@"weatherFragment",true,true);
        flame=pipeline(library,@"faceVertex",@"faceFragment",true,false,true);
        surface=pipeline(library,@"faceVertex",@"faceFragment",true);
        if (failed) return false;
        skyDepth=depthState(false,false);
        solidDepth=depthState(true,true);
        terrainDepth=depthState(true,true,true);
        shadowDepth=depthState(true,false,false,true);
        emissionDepth=depthState(true,false);
        if (!emissionDepth || !skyDepth || !solidDepth || !terrainDepth || !shadowDepth) return fail(@"depth or stencil state");
        constexpr int side=Weather::tileSide;
        auto desc=[MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA8Unorm
                width:side height:side mipmapped:YES];
        desc.usage=MTLTextureUsageShaderRead;
        material=[device newTextureWithDescriptor:desc];
        if (!material) return fail(@"terrain detail texture");
        [material replaceRegion:MTLRegionMake2D(0,0,side,side) mipmapLevel:0
                      withBytes:Weather::surfaceTile().data() bytesPerRow:4*side];
        auto upload=[queue commandBuffer];
        auto blit=[upload blitCommandEncoder];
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
        // A padded stride works for discrete and unified-memory Mac GPUs.
        rowBytes=(w*4+255)&~NSUInteger(255);
        auto desc=[MTLTextureDescriptor texture2DDescriptorWithPixelFormat:colorFormat width:w height:h mipmapped:NO];
        desc.storageMode=MTLStorageModePrivate;
        desc.usage=MTLTextureUsageRenderTarget;
        color=[device newTextureWithDescriptor:desc];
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
        pixels=[device newBufferWithLength:rowBytes*h options:MTLResourceStorageModeShared];
        if (!color || !depth || !pixels) return fail(@"render targets");
        return true;
    }

    bool start(int w,int h,Lens camera,Sky atmosphere) {
        complete=false;
        if (failed || w<1 || h<1 || w>16384 || h>16384 || !(camera.focal>0)) return false;
        if (!device && !initialize()) return false;
        if (!resize(w,h)) return false;
        lens=camera;
        scene=uniforms(w,h,camera,atmosphere);
        offset=0;
        auto pass=[MTLRenderPassDescriptor renderPassDescriptor];
        pass.colorAttachments[0].texture=samples>1?multisample:color;
        if (samples>1) pass.colorAttachments[0].resolveTexture=color;
        pass.colorAttachments[0].loadAction=MTLLoadActionDontCare;
        pass.colorAttachments[0].storeAction=samples>1?MTLStoreActionMultisampleResolve:MTLStoreActionStore;
        pass.depthAttachment.texture=depth;
        pass.depthAttachment.loadAction=MTLLoadActionClear;
        pass.depthAttachment.clearDepth=0;
        pass.depthAttachment.storeAction=MTLStoreActionDontCare;
        pass.stencilAttachment.texture=depth;
        pass.stencilAttachment.loadAction=MTLLoadActionClear;
        pass.stencilAttachment.clearStencil=0;
        pass.stencilAttachment.storeAction=MTLStoreActionDontCare;
        command=[queue commandBuffer];
        command.label=@"Perihelion surface";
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
        [encoder setStencilReferenceValue:1];
        return true;
    }

    void draw(const Mesh& mesh,const Transform& pose,Paint mode) {
        if (!encoder || failed || mesh.faces.empty()) return;
        if (mode==Paint::shadow && (scene.sun.y<=.025f || scene.sun.w<=0)) return;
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
        [encoder setRenderPipelineState:mode==Paint::exhaust?flame:surface];
        [encoder setDepthStencilState:mode==Paint::exhaust?emissionDepth:mode==Paint::shadow?shadowDepth:
            mode==Paint::terrain?terrainDepth:solidDepth];
        [encoder setVertexBytes:&obj length:sizeof(obj) atIndex:1];
        [encoder setVertexBuffer:triangles offset:offset atIndex:2];
        [encoder drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3*mesh.faces.size()];
        offset+=(bytes+255)&~NSUInteger(255);
    }

    void weather(const Weather& layer) {
        if (!encoder || failed || !layer.width) return;
        if (clouds.width!=NSUInteger(layer.width) || clouds.height!=NSUInteger(layer.height)) {
            auto desc=[MTLTextureDescriptor texture2DDescriptorWithPixelFormat:colorFormat
                width:layer.width height:layer.height mipmapped:NO];
            desc.usage=MTLTextureUsageShaderRead;
            clouds=[device newTextureWithDescriptor:desc];
            if (!clouds) { fail(@"weather layer"); return; }
        }
        [clouds replaceRegion:MTLRegionMake2D(0,0,layer.width,layer.height) mipmapLevel:0
                   withBytes:layer.pixels.data() bytesPerRow:4*layer.width];
        const float inverseSize[]={1.f/width,1.f/height};
        [encoder setRenderPipelineState:weatherPass];
        [encoder setDepthStencilState:skyDepth];
        [encoder setFragmentTexture:clouds atIndex:0];
        [encoder setFragmentBytes:inverseSize length:sizeof(inverseSize) atIndex:1];
        [encoder drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
        [encoder setRenderPipelineState:surface];
    }

    bool finish() {
        if (!encoder) return false;
        [encoder endEncoding];
        encoder=nil;
        if (failed) return false;
        auto transfer=[command blitCommandEncoder];
        if (!transfer) return fail(@"readback encoder");
        [transfer copyFromTexture:color sourceSlice:0 sourceLevel:0 sourceOrigin:MTLOriginMake(0,0,0)
                       sourceSize:MTLSizeMake(width,height,1) toBuffer:pixels destinationOffset:0
           destinationBytesPerRow:rowBytes destinationBytesPerImage:rowBytes*height];
        [transfer endEncoding];
        [command commit];
        [command waitUntilCompleted];
        if (command.status!=MTLCommandBufferStatusCompleted) return fail(@"frame execution",command.error);
        command=nil;

        // AppKit consumes tightly packed BGRA rows, even at odd window sizes.
        if (rowBytes!=4*width) {
            auto* p=static_cast<unsigned char*>(pixels.contents);
            for (NSUInteger y=1;y<height;++y)
                std::memmove(p+y*4*width,p+y*rowBytes,4*width);
        }
        complete=true;
        return true;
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

bool GPU::finish() {
    @autoreleasepool { return impl->finish(); }
}

const unsigned* GPU::data() const {
    return impl->complete?static_cast<const unsigned*>(impl->pixels.contents):nullptr;
}
} // namespace viewer::three
