// Vulkan 1.3 driving renderer. All handles and mapped storage belong to one SDL window.
#include <vulkan/vulkan.h>
#include <SDL.h>
#include <SDL_vulkan.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <deque>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
#include "scene_vertex.h"
#include "shadow_vertex.h"
#include "scene_fragment.h"
#include "cutout_fragment.h"
#include "shadow_fragment.h"

namespace {
using namespace std;
using Matrix = array<float, 16>;
using Vec4 = array<float, 4>;
constexpr Matrix identity{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
constexpr auto colorFormat = VK_FORMAT_B8G8R8A8_UNORM;
constexpr auto depthFormat = VK_FORMAT_D32_SFLOAT;
constexpr auto sampled = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
constexpr auto transferSrc = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
constexpr auto transferDst = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
constexpr auto depthTarget = VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL;
constexpr auto colorTarget = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
constexpr auto graphics = VK_PIPELINE_BIND_POINT_GRAPHICS;
constexpr auto shaderStages = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;

void require(bool ok, const char *message) {
    if (!ok)
        throw runtime_error(message);
}
void check(VkResult result, const char *call) {
    if (result != VK_SUCCESS)
        throw runtime_error(string(call) + " returned VkResult " + to_string(result));
}
#define VK_CHECK(call) check((call), #call)

struct Buffer {
    VkBuffer handle{};
    VkDeviceMemory memory{};
    void *mapped{};
    VkDeviceSize capacity{};
};

struct Image {
    VkImage handle{};
    VkDeviceMemory memory{};
    VkImageView view{};
    VkDescriptorSet descriptor{};
    VkExtent2D size{};
    VkImageLayout layout{};
    VkImageAspectFlags aspect{};
    uint32_t levels{};
};

// Binary layouts shared with vulkan_view.py and frame.glsl.
struct Vertex {
    float xyz[3], normal[3], uv[2];
    uint32_t rgba;
};
struct Range {
    uint32_t first, count, texture, blend;
    Vec4 response, emissiveCutoff;
};
struct Frame {
    Matrix projection, light, shadowFromEye, worldFromEye;
    Vec4 sunEye, sunWorld, extents;
};
struct Push {
    Matrix transform = identity;
    Vec4 response{}, emissiveCutoff{0, 0, 0, -1}, tint{1, 1, 1, 1};
    int kind{};
};
static_assert(sizeof(Vertex) == 36 && sizeof(Range) == 48 && sizeof(Frame) == 304 && sizeof(Push) == 116);

struct Mesh {
    Buffer vertices, indices;
    uint32_t indexCount{};
};
struct Panel {
    Image image;
    Buffer staging;
    Matrix transform;
};

enum Pass { Opaque, Cutout, Blend, BlendCutout, Shadow, Sky, Overlay, Line, Marker, PassCount };
enum Kind { LitMesh, SkinMesh, Unlit, HudQuad, SkyQuad };

class Renderer {
  public:
    SDL_Window *window{};
    VkInstance instance{};
    VkSurfaceKHR surface{};
    VkPhysicalDevice physical{};
    VkPhysicalDeviceProperties properties{};
    VkPhysicalDeviceFeatures features{};
    VkDevice device{};
    uint32_t family{};
    VkQueue queue{};
    VkCommandPool pool{};
    VkCommandBuffer cmd{}, copyCmd{};
    VkFence rendered{}, copied{};
    VkSemaphore acquired{};
    VkSwapchainKHR swapchain{};
    VkExtent2D swapSize{};
    vector<VkImage> swapImages;
    vector<VkSemaphore> ready;
    bool outdated{true};
    VkDescriptorPool descriptors{};
    VkDescriptorSetLayout frameLayout{}, textureLayout{};
    VkDescriptorSet frameSet{};
    VkPipelineLayout layout{};
    VkPipeline pipelines[PassCount]{};
    VkSampler linear{}, nearest{};
    Buffer uniforms, staging, influences, palette, glyphs;
    Image depth, color, full, shadow, staticShadow;
    deque<Image> textures;
    deque<Mesh> meshes;
    deque<Panel> panels;
    uint32_t panelCount{}, glyphCount{};
    Pass bound{PassCount};
    VkDescriptorSet boundTexture{};
    bool casting{};
    bool scaled{};

    ~Renderer() {
        if (device) {
            vkDeviceWaitIdle(device);
            destroySwapchain();
            vkDestroyCommandPool(device, pool, nullptr);
            for (auto pipeline : pipelines)
                vkDestroyPipeline(device, pipeline, nullptr);
            vkDestroyPipelineLayout(device, layout, nullptr);
            vkDestroyDescriptorPool(device, descriptors, nullptr);
            vkDestroyDescriptorSetLayout(device, textureLayout, nullptr);
            vkDestroyDescriptorSetLayout(device, frameLayout, nullptr);
            vkDestroySampler(device, linear, nullptr);
            vkDestroySampler(device, nearest, nullptr);
            for (auto &panel : panels) {
                release(panel.image);
                release(panel.staging);
            }
            for (auto &image : textures)
                release(image);
            for (auto &mesh : meshes) {
                release(mesh.vertices);
                release(mesh.indices);
            }
            for (auto *image : {&color, &depth, &full, &shadow, &staticShadow})
                release(*image);
            for (auto *b : {&uniforms, &staging, &influences, &palette, &glyphs})
                release(*b);
            vkDestroySemaphore(device, acquired, nullptr);
            vkDestroyFence(device, rendered, nullptr);
            vkDestroyFence(device, copied, nullptr);
            vkDestroyDevice(device, nullptr);
        }
        if (surface)
            vkDestroySurfaceKHR(instance, surface, nullptr);
        if (instance)
            vkDestroyInstance(instance, nullptr);
    }

    void init(SDL_Window *target, uint32_t shadowSize) {
        window = target;
        unsigned count = 0;
        if (!SDL_Vulkan_GetInstanceExtensions(window, &count, nullptr))
            throw runtime_error(SDL_GetError());
        vector<const char *> names(count);
        if (!SDL_Vulkan_GetInstanceExtensions(window, &count, names.data()))
            throw runtime_error(SDL_GetError());
        VkApplicationInfo app{VK_STRUCTURE_TYPE_APPLICATION_INFO};
        app.pApplicationName = "Driving Lab";
        app.apiVersion = VK_API_VERSION_1_3;
        VkInstanceCreateInfo info{VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO};
        info.pApplicationInfo = &app;
        info.enabledExtensionCount = count;
        info.ppEnabledExtensionNames = names.data();
        VK_CHECK(vkCreateInstance(&info, nullptr, &instance));
        if (!SDL_Vulkan_CreateSurface(window, instance, &surface))
            throw runtime_error(SDL_GetError());
        selectDevice();
        VkCommandPoolCreateInfo poolInfo{VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
        poolInfo.queueFamilyIndex = family;
        poolInfo.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
        VK_CHECK(vkCreateCommandPool(device, &poolInfo, nullptr, &pool));
        VkCommandBufferAllocateInfo allocate{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
        allocate.commandPool = pool;
        allocate.commandBufferCount = 1;
        VK_CHECK(vkAllocateCommandBuffers(device, &allocate, &cmd));
        VK_CHECK(vkAllocateCommandBuffers(device, &allocate, &copyCmd));
        VkFenceCreateInfo fence{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
        fence.flags = VK_FENCE_CREATE_SIGNALED_BIT;
        VK_CHECK(vkCreateFence(device, &fence, nullptr, &rendered));
        VK_CHECK(vkCreateFence(device, &fence, nullptr, &copied));
        VkSemaphoreCreateInfo sem{VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO};
        VK_CHECK(vkCreateSemaphore(device, &sem, nullptr, &acquired));
        makeDescriptors();
        makePipelines();
        VkExtent2D size{max(1u, shadowSize), max(1u, shadowSize)};
        makeImage(staticShadow, size, depthFormat,
                  VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
        makeImage(shadow, size, depthFormat,
                  VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT |
                      VK_IMAGE_USAGE_SAMPLED_BIT);
        makeBuffer(uniforms, sizeof(Frame), VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT);
        makeBuffer(glyphs, 1024 * 1024, VK_BUFFER_USAGE_VERTEX_BUFFER_BIT);
        makeBuffer(influences, 32, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT);
        makeBuffer(palette, 96, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT);
        updateFrameSet();
        uint32_t white = 0xffffffff;
        uploadTexture({1, 1}, &white);
        const Vertex quad[] = {{{0, 0, 0}, {}, {0, 0}, white},
                               {{1, 0, 0}, {}, {1, 0}, white},
                               {{0, 1, 0}, {}, {0, 1}, white},
                               {{1, 1, 0}, {}, {1, 1}, white}};
        const uint32_t indices[] = {0, 1, 2, 1, 3, 2};
        uploadMesh(quad, 4, indices, 6);
    }

    void selectDevice() {
        uint32_t count = 0;
        VK_CHECK(vkEnumeratePhysicalDevices(instance, &count, nullptr));
        vector<VkPhysicalDevice> devices(count);
        VK_CHECK(vkEnumeratePhysicalDevices(instance, &count, devices.data()));
        int best = -1;
        for (auto gpu : devices) {
            VkPhysicalDeviceProperties props;
            vkGetPhysicalDeviceProperties(gpu, &props);
            if (props.apiVersion < VK_API_VERSION_1_3)
                continue;
            VkPhysicalDeviceVulkan13Features vulkan13{
                VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_3_FEATURES};
            VkPhysicalDeviceFeatures2 query{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2, &vulkan13};
            vkGetPhysicalDeviceFeatures2(gpu, &query);
            if (!vulkan13.dynamicRendering)
                continue;
            uint32_t n = 0;
            vkGetPhysicalDeviceQueueFamilyProperties(gpu, &n, nullptr);
            vector<VkQueueFamilyProperties> families(n);
            vkGetPhysicalDeviceQueueFamilyProperties(gpu, &n, families.data());
            for (uint32_t i = 0; i < n; ++i) {
                VkBool32 present = 0;
                VK_CHECK(vkGetPhysicalDeviceSurfaceSupportKHR(gpu, i, surface, &present));
                if (!present || !(families[i].queueFlags & VK_QUEUE_GRAPHICS_BIT))
                    continue;
                int score = props.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU     ? 2
                            : props.deviceType == VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU ? 1
                                                                                         : 0;
                if (score > best) {
                    physical = gpu;
                    properties = props;
                    family = i;
                    best = score;
                    features.wideLines = query.features.wideLines;
                }
            }
        }
        require(physical, "No Vulkan 1.3 graphics queue supporting presentation and dynamic rendering");
        float priority = 1;
        VkDeviceQueueCreateInfo q{VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO};
        q.queueFamilyIndex = family;
        q.queueCount = 1;
        q.pQueuePriorities = &priority;
        VkPhysicalDeviceVulkan13Features enabled{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_3_FEATURES};
        enabled.dynamicRendering = true;
        VkDeviceCreateInfo info{VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO, &enabled};
        info.pEnabledFeatures = &features;
        const char *extension = VK_KHR_SWAPCHAIN_EXTENSION_NAME;
        info.queueCreateInfoCount = 1;
        info.pQueueCreateInfos = &q;
        info.enabledExtensionCount = 1;
        info.ppEnabledExtensionNames = &extension;
        VK_CHECK(vkCreateDevice(physical, &info, nullptr, &device));
        vkGetDeviceQueue(device, family, 0, &queue);
    }

    VkDeviceMemory allocate(VkMemoryRequirements req, VkMemoryPropertyFlags flags) {
        VkPhysicalDeviceMemoryProperties props;
        vkGetPhysicalDeviceMemoryProperties(physical, &props);
        for (uint32_t i = 0; i < props.memoryTypeCount; ++i) {
            if ((req.memoryTypeBits & (1u << i)) && (props.memoryTypes[i].propertyFlags & flags) == flags) {
                VkMemoryAllocateInfo info{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
                info.memoryTypeIndex = i;
                info.allocationSize = req.size;
                VkDeviceMemory mem;
                VK_CHECK(vkAllocateMemory(device, &info, nullptr, &mem));
                return mem;
            }
        }
        throw runtime_error("Incompatible Vulkan memory type");
    }
    void release(Buffer &b) {
        if (b.mapped)
            vkUnmapMemory(device, b.memory);
        vkDestroyBuffer(device, b.handle, nullptr);
        vkFreeMemory(device, b.memory, nullptr);
        b = {};
    }
    void makeBuffer(Buffer &b, VkDeviceSize size, VkBufferUsageFlags usage, bool host = true) {
        if (b.capacity >= size)
            return;
        release(b);
        VkBufferCreateInfo info{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
        info.size = size;
        info.usage = usage;
        VK_CHECK(vkCreateBuffer(device, &info, nullptr, &b.handle));
        VkMemoryRequirements req;
        vkGetBufferMemoryRequirements(device, b.handle, &req);
        b.memory =
            allocate(req, host ? VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT
                               : VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
        VK_CHECK(vkBindBufferMemory(device, b.handle, b.memory, 0));
        if (host)
            VK_CHECK(vkMapMemory(device, b.memory, 0, size, 0, &b.mapped));
        b.capacity = size;
    }
    void release(Image &im) {
        vkDestroyImageView(device, im.view, nullptr);
        vkDestroyImage(device, im.handle, nullptr);
        vkFreeMemory(device, im.memory, nullptr);
        auto descriptor = im.descriptor;
        im = {};
        im.descriptor = descriptor;
    }
    void makeImage(Image &im, VkExtent2D size, VkFormat format, VkImageUsageFlags usage,
                   uint32_t levels = 1) {
        if (im.size.width == size.width && im.size.height == size.height)
            return;
        release(im);
        im.size = size;
        im.levels = levels;
        im.aspect = format == depthFormat ? VK_IMAGE_ASPECT_DEPTH_BIT : VK_IMAGE_ASPECT_COLOR_BIT;
        VkImageCreateInfo info{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
        info.imageType = VK_IMAGE_TYPE_2D;
        info.format = format;
        info.extent = {size.width, size.height, 1};
        info.mipLevels = levels;
        info.arrayLayers = 1;
        info.samples = VK_SAMPLE_COUNT_1_BIT;
        info.usage = usage;
        VK_CHECK(vkCreateImage(device, &info, nullptr, &im.handle));
        VkMemoryRequirements req;
        vkGetImageMemoryRequirements(device, im.handle, &req);
        im.memory = allocate(req, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
        VK_CHECK(vkBindImageMemory(device, im.handle, im.memory, 0));
        VkImageViewCreateInfo view{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
        view.image = im.handle;
        view.viewType = VK_IMAGE_VIEW_TYPE_2D;
        view.format = format;
        view.subresourceRange = {im.aspect, 0, levels, 0, 1};
        VK_CHECK(vkCreateImageView(device, &view, nullptr, &im.view));
    }

    VkDescriptorSet descriptorSet(VkDescriptorSetLayout setLayout) {
        VkDescriptorSetAllocateInfo info{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
        info.descriptorPool = descriptors;
        info.descriptorSetCount = 1;
        info.pSetLayouts = &setLayout;
        VkDescriptorSet result;
        VK_CHECK(vkAllocateDescriptorSets(device, &info, &result));
        return result;
    }
    void makeDescriptors() {
        VkDescriptorPoolSize sizes[] = {{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 4096},
                                        {VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1},
                                        {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 2}};
        VkDescriptorPoolCreateInfo info{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
        info.maxSets = 4096;
        info.poolSizeCount = 3;
        info.pPoolSizes = sizes;
        VK_CHECK(vkCreateDescriptorPool(device, &info, nullptr, &descriptors));
        VkDescriptorSetLayoutBinding bindings[] = {
            {0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, shaderStages, nullptr},
            {1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr},
            {2, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_VERTEX_BIT, nullptr},
            {3, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_VERTEX_BIT, nullptr}};
        VkDescriptorSetLayoutCreateInfo set{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
        set.bindingCount = 4;
        set.pBindings = bindings;
        VK_CHECK(vkCreateDescriptorSetLayout(device, &set, nullptr, &frameLayout));
        set.bindingCount = 1;
        bindings[0] = bindings[1];
        bindings[0].binding = 0;
        VK_CHECK(vkCreateDescriptorSetLayout(device, &set, nullptr, &textureLayout));
        frameSet = descriptorSet(frameLayout);
        VkDescriptorSetLayout sets[] = {frameLayout, textureLayout};
        VkPushConstantRange push{shaderStages, 0, sizeof(Push)};
        VkPipelineLayoutCreateInfo pipeline{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
        pipeline.setLayoutCount = 2;
        pipeline.pSetLayouts = sets;
        pipeline.pushConstantRangeCount = 1;
        pipeline.pPushConstantRanges = &push;
        VK_CHECK(vkCreatePipelineLayout(device, &pipeline, nullptr, &layout));
        VkSamplerCreateInfo sampler{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
        sampler.maxLod = VK_LOD_CLAMP_NONE;
        sampler.magFilter = sampler.minFilter = VK_FILTER_LINEAR;
        sampler.mipmapMode = VK_SAMPLER_MIPMAP_MODE_LINEAR;
        VK_CHECK(vkCreateSampler(device, &sampler, nullptr, &linear));
        sampler.magFilter = sampler.minFilter = VK_FILTER_NEAREST;
        sampler.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
        sampler.addressModeU = sampler.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
        VK_CHECK(vkCreateSampler(device, &sampler, nullptr, &nearest));
    }
    void bindImage(Image &image, VkDescriptorSet set, uint32_t slot, VkSampler sampler) {
        VkDescriptorImageInfo source{sampler, image.view, sampled};
        VkWriteDescriptorSet write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
        write.dstSet = set;
        write.dstBinding = slot;
        write.descriptorCount = 1;
        write.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        write.pImageInfo = &source;
        vkUpdateDescriptorSets(device, 1, &write, 0, nullptr);
    }
    void updateFrameSet() {
        bindImage(shadow, frameSet, 1, nearest);
        for (auto [buffer, slot] : {pair{&uniforms, 0}, pair{&influences, 2}, pair{&palette, 3}}) {
            VkDescriptorBufferInfo info{buffer->handle, 0, buffer->capacity};
            VkWriteDescriptorSet write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
            write.dstSet = frameSet;
            write.dstBinding = slot;
            write.descriptorCount = 1;
            write.descriptorType =
                slot ? VK_DESCRIPTOR_TYPE_STORAGE_BUFFER : VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
            write.pBufferInfo = &info;
            vkUpdateDescriptorSets(device, 1, &write, 0, nullptr);
        }
    }

    void makePipelines() {
        struct Shader {
            VkDevice device;
            VkShaderModule module{};
            Shader(VkDevice device, const uint32_t *code, size_t size) : device(device) {
                VkShaderModuleCreateInfo info{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
                info.pCode = code;
                info.codeSize = size;
                VK_CHECK(vkCreateShaderModule(device, &info, nullptr, &module));
            }
            ~Shader() { vkDestroyShaderModule(device, module, nullptr); }
        };
        Shader vert(device, sceneVertex, sizeof(sceneVertex)),
            frag(device, sceneFragment, sizeof(sceneFragment));
        Shader shadowVert(device, shadowVertex, sizeof(shadowVertex)),
            shadowFrag(device, shadowFragment, sizeof(shadowFragment));
        Shader clip(device, cutoutFragment, sizeof(cutoutFragment));
        VkVertexInputBindingDescription binding{0, sizeof(Vertex), VK_VERTEX_INPUT_RATE_VERTEX};
        VkVertexInputAttributeDescription attributes[] = {
            {0, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(Vertex, xyz)},
            {1, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(Vertex, normal)},
            {2, 0, VK_FORMAT_R32G32_SFLOAT, offsetof(Vertex, uv)},
            {3, 0, VK_FORMAT_R8G8B8A8_UNORM, offsetof(Vertex, rgba)}};
        VkPipelineVertexInputStateCreateInfo input{
            VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO};
        input.vertexBindingDescriptionCount = 1;
        input.pVertexBindingDescriptions = &binding;
        input.vertexAttributeDescriptionCount = 4;
        input.pVertexAttributeDescriptions = attributes;
        VkPipelineInputAssemblyStateCreateInfo assembly{
            VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO};
        VkPipelineViewportStateCreateInfo viewport{VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO};
        viewport.viewportCount = viewport.scissorCount = 1;
        VkPipelineRasterizationStateCreateInfo raster{
            VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO};
        raster.lineWidth = 1;
        VkPipelineMultisampleStateCreateInfo samples{
            VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO};
        samples.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;
        VkPipelineDepthStencilStateCreateInfo z{VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO};
        z.depthCompareOp = VK_COMPARE_OP_LESS_OR_EQUAL;
        VkPipelineColorBlendAttachmentState blend{};
        blend.colorWriteMask = 15;
        blend.srcColorBlendFactor = blend.srcAlphaBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA;
        blend.dstColorBlendFactor = blend.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
        VkPipelineColorBlendStateCreateInfo colors{
            VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO};
        colors.pAttachments = &blend;
        VkDynamicState dynamic[] = {VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR};
        VkPipelineDynamicStateCreateInfo state{VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO};
        state.dynamicStateCount = 2;
        state.pDynamicStates = dynamic;
        VkPipelineRenderingCreateInfo render{VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO};
        render.pColorAttachmentFormats = &colorFormat;
        VkPipelineShaderStageCreateInfo stages[] = {
            {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, nullptr, 0, VK_SHADER_STAGE_VERTEX_BIT,
             vert.module, "main"},
            {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, nullptr, 0, VK_SHADER_STAGE_FRAGMENT_BIT,
             frag.module, "main"}};
        VkGraphicsPipelineCreateInfo info{VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO, &render};
        info.stageCount = 2;
        info.pStages = stages;
        info.pVertexInputState = &input;
        info.pInputAssemblyState = &assembly;
        info.pViewportState = &viewport;
        info.pRasterizationState = &raster;
        info.pMultisampleState = &samples;
        info.pDepthStencilState = &z;
        info.pColorBlendState = &colors;
        info.pDynamicState = &state;
        info.layout = layout;
        for (int i = 0; i < PassCount; ++i) {
            raster.lineWidth =
                i == Line && features.wideLines ? min(2.f, properties.limits.lineWidthRange[1]) : 1.f;
            assembly.topology =
                i == Line ? VK_PRIMITIVE_TOPOLOGY_LINE_STRIP : VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
            stages[0].module = i == Shadow ? shadowVert.module : vert.module;
            stages[1].module = i == Shadow ? shadowFrag.module
                                           : (i == Cutout || i == BlendCutout ? clip.module : frag.module);
            render.depthAttachmentFormat = i == Overlay ? VK_FORMAT_UNDEFINED : depthFormat;
            render.colorAttachmentCount = colors.attachmentCount = i == Shadow ? 0 : 1;
            z.depthTestEnable = i <= Shadow;
            z.depthWriteEnable = i == Opaque || i == Cutout || i == Shadow;
            blend.blendEnable = i == Blend || i == BlendCutout || i == Overlay;
            VK_CHECK(vkCreateGraphicsPipelines(device, VK_NULL_HANDLE, 1, &info, nullptr, &pipelines[i]));
        }
    }

    // Associate each layout with the accesses used by this renderer. Keep
    // texture uploads independent of vertex processing in other passes.
    struct Access {
        VkPipelineStageFlags stages;
        VkAccessFlags mask;
    };
    static Access access(VkImageLayout layout) {
        switch (layout) {
        case sampled:
            return {VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, VK_ACCESS_SHADER_READ_BIT};
        case depthTarget:
            return {VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT,
                    VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_READ_BIT |
                        VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT};
        case colorTarget:
            return {VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,
                    VK_ACCESS_COLOR_ATTACHMENT_READ_BIT | VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT};
        case transferSrc:
            return {VK_PIPELINE_STAGE_TRANSFER_BIT, VK_ACCESS_TRANSFER_READ_BIT};
        case transferDst:
            return {VK_PIPELINE_STAGE_TRANSFER_BIT, VK_ACCESS_TRANSFER_WRITE_BIT};
        case VK_IMAGE_LAYOUT_PRESENT_SRC_KHR:
            return {VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, 0};
        default:
            return {VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, 0};
        }
    }
    static void barrier(VkCommandBuffer buffer, VkImage image, VkImageAspectFlags aspect,
                        VkImageLayout oldLayout, VkImageLayout newLayout, uint32_t mip = 0,
                        uint32_t levels = 1) {
        VkImageMemoryBarrier b{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
        const auto src = access(oldLayout), dst = access(newLayout);
        b.srcAccessMask = src.mask;
        b.dstAccessMask = dst.mask;
        b.oldLayout = oldLayout;
        b.newLayout = newLayout;
        b.srcQueueFamilyIndex = b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        b.image = image;
        b.subresourceRange = {aspect, mip, levels, 0, 1};
        vkCmdPipelineBarrier(buffer, src.stages, dst.stages, 0, 0, nullptr, 0, nullptr, 1, &b);
    }
    void transition(Image &image, VkImageLayout next) {
        barrier(cmd, image.handle, image.aspect, image.layout, next, 0, image.levels);
        image.layout = next;
    }
    static void record(VkCommandBuffer buffer) {
        VkCommandBufferBeginInfo begin{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
        begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
        VK_CHECK(vkBeginCommandBuffer(buffer, &begin));
    }
    void wait(VkFence fence) { VK_CHECK(vkWaitForFences(device, 1, &fence, true, UINT64_MAX)); }
    void submit(bool sync = false) {
        VK_CHECK(vkEndCommandBuffer(cmd));
        VK_CHECK(vkResetFences(device, 1, &rendered));
        VkSubmitInfo submit{VK_STRUCTURE_TYPE_SUBMIT_INFO};
        submit.commandBufferCount = 1;
        submit.pCommandBuffers = &cmd;
        VK_CHECK(vkQueueSubmit(queue, 1, &submit, rendered));
        if (sync)
            wait(rendered);
    }
    void uploadPixels(Image &im, Buffer &source, VkExtent2D size, const void *pixels, bool mips) {
        uint32_t levels = mips ? 1 + uint32_t(log2(max(size.width, size.height))) : 1;
        if (im.size.width != size.width || im.size.height != size.height) {
            makeImage(im, size, VK_FORMAT_R8G8B8A8_UNORM,
                      VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT |
                          VK_IMAGE_USAGE_SAMPLED_BIT,
                      levels);
            if (!im.descriptor)
                im.descriptor = descriptorSet(textureLayout);
            bindImage(im, im.descriptor, 0, linear);
        }
        size_t bytes = size_t(size.width) * size.height * 4;
        makeBuffer(source, bytes, VK_BUFFER_USAGE_TRANSFER_SRC_BIT);
        memcpy(source.mapped, pixels, bytes);
        transition(im, transferDst);
        VkBufferImageCopy copy{};
        copy.imageSubresource = {im.aspect, 0, 0, 1};
        copy.imageExtent = {size.width, size.height, 1};
        vkCmdCopyBufferToImage(cmd, source.handle, im.handle, transferDst, 1, &copy);
        int w = size.width, h = size.height;
        for (uint32_t i = 1; i < levels; ++i) {
            barrier(cmd, im.handle, im.aspect, transferDst, transferSrc, i - 1);
            VkImageBlit blit{};
            blit.srcSubresource = {im.aspect, i - 1, 0, 1};
            blit.srcOffsets[1] = {w, h, 1};
            w = max(1, w / 2);
            h = max(1, h / 2);
            blit.dstSubresource = {im.aspect, i, 0, 1};
            blit.dstOffsets[1] = {w, h, 1};
            vkCmdBlitImage(cmd, im.handle, transferSrc, im.handle, transferDst, 1, &blit, VK_FILTER_LINEAR);
        }
        if (levels > 1)
            barrier(cmd, im.handle, im.aspect, transferSrc, sampled, 0, levels - 1);
        barrier(cmd, im.handle, im.aspect, transferDst, sampled, levels - 1);
        im.layout = sampled;
    }
    int uploadTexture(VkExtent2D size, const void *pixels) {
        record(cmd);
        textures.emplace_back();
        uploadPixels(textures.back(), staging, size, pixels, true);
        submit(true);
        return int(textures.size() - 1);
    }
    int uploadMesh(const Vertex *vertices, uint32_t count, const uint32_t *indices, uint32_t indexCount) {
        meshes.emplace_back();
        auto &mesh = meshes.back();
        mesh.indexCount = indexCount;
        size_t vb = sizeof(Vertex) * count, ib = sizeof(uint32_t) * indexCount;
        makeBuffer(staging, vb + ib, VK_BUFFER_USAGE_TRANSFER_SRC_BIT);
        memcpy(staging.mapped, vertices, vb);
        memcpy(static_cast<char *>(staging.mapped) + vb, indices, ib);
        makeBuffer(mesh.vertices, vb, VK_BUFFER_USAGE_VERTEX_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                   false);
        makeBuffer(mesh.indices, ib, VK_BUFFER_USAGE_INDEX_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                   false);
        record(cmd);
        VkBufferCopy copy{0, 0, vb};
        vkCmdCopyBuffer(cmd, staging.handle, mesh.vertices.handle, 1, &copy);
        copy = {vb, 0, ib};
        vkCmdCopyBuffer(cmd, staging.handle, mesh.indices.handle, 1, &copy);
        VkMemoryBarrier b{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
        b.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
        b.dstAccessMask = VK_ACCESS_VERTEX_ATTRIBUTE_READ_BIT | VK_ACCESS_INDEX_READ_BIT;
        vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_VERTEX_INPUT_BIT, 0, 1,
                             &b, 0, nullptr, 0, nullptr);
        submit(true);
        return int(meshes.size() - 1);
    }

    void beginFrame(VkExtent2D size, VkExtent2D scene, const Frame &frame) {
        wait(rendered);
        wait(copied);
        release(staging);
        if (output().size.width != size.width || output().size.height != size.height)
            outdated = true;
        scaled = scene.width != size.width || scene.height != size.height;
        auto usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
        makeImage(color, scene, colorFormat, usage);
        if (scaled)
            makeImage(full, size, colorFormat, usage | VK_IMAGE_USAGE_TRANSFER_DST_BIT);
        makeImage(depth, scene, depthFormat, VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT);
        memcpy(uniforms.mapped, &frame, sizeof(frame));
        glyphCount = panelCount = 0;
        bound = PassCount;
        boundTexture = VK_NULL_HANDLE;
        record(cmd);
        vkCmdBindDescriptorSets(cmd, graphics, layout, 0, 1, &frameSet, 0, nullptr);
    }
    void beginPass(Image *rgb, Image *z, bool clear) {
        casting = !rgb;
        auto size = rgb ? rgb->size : z->size;
        VkRenderingAttachmentInfo c{VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
        c.loadOp = clear ? VK_ATTACHMENT_LOAD_OP_CLEAR : VK_ATTACHMENT_LOAD_OP_LOAD;
        c.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
        VkRenderingAttachmentInfo d = c;
        if (rgb) {
            transition(*rgb, colorTarget);
            c.imageView = rgb->view;
            c.imageLayout = colorTarget;
            c.clearValue.color = {{.63f, .74f, .79f, 1.f}};
        }
        if (z) {
            transition(*z, depthTarget);
            d.imageView = z->view;
            d.imageLayout = depthTarget;
            d.clearValue.depthStencil = {1.f, 0};
        }
        VkRenderingInfo info{VK_STRUCTURE_TYPE_RENDERING_INFO};
        info.renderArea.extent = size;
        info.layerCount = 1;
        if (rgb) {
            info.colorAttachmentCount = 1;
            info.pColorAttachments = &c;
        }
        if (z)
            info.pDepthAttachment = &d;
        vkCmdBeginRendering(cmd, &info);
        VkViewport viewport{0, 0, float(size.width), float(size.height), 0, 1};
        vkCmdSetViewport(cmd, 0, 1, &viewport);
        vkCmdSetScissor(cmd, 0, 1, &info.renderArea);
    }
    void dynamicShadow(bool refresh) {
        if (refresh) {
            vkCmdEndRendering(cmd);
            transition(staticShadow, transferSrc);
        }
        transition(shadow, transferDst);
        VkImageCopy copy{};
        copy.srcSubresource = copy.dstSubresource = {VK_IMAGE_ASPECT_DEPTH_BIT, 0, 0, 1};
        copy.extent = {shadow.size.width, shadow.size.height, 1};
        vkCmdCopyImage(cmd, staticShadow.handle, transferSrc, shadow.handle, transferDst, 1, &copy);
        beginPass(nullptr, &shadow, false);
    }
    void drawState(Pass pass, VkDescriptorSet texture, const Push &push) {
        if (bound != pass) {
            vkCmdBindPipeline(cmd, graphics, pipelines[pass]);
            bound = pass;
        }
        if (texture != boundTexture) {
            vkCmdBindDescriptorSets(cmd, graphics, layout, 1, 1, &texture, 0, nullptr);
            boundTexture = texture;
        }
        vkCmdPushConstants(cmd, layout, shaderStages, 0, sizeof(push), &push);
    }
    void bindMesh(const Mesh &mesh) {
        VkDeviceSize offset = 0;
        vkCmdBindVertexBuffers(cmd, 0, 1, &mesh.vertices.handle, &offset);
        vkCmdBindIndexBuffer(cmd, mesh.indices.handle, 0, VK_INDEX_TYPE_UINT32);
    }
    void quad(Kind kind, VkDescriptorSet texture, const Matrix &matrix) {
        Push p;
        p.kind = kind;
        p.transform = matrix;
        bindMesh(meshes[0]);
        drawState(kind == SkyQuad ? Sky : Overlay, texture, p);
        vkCmdDrawIndexed(cmd, 6, 1, 0, 0, 0);
    }
    void scene(bool shadows, bool sky) {
        if (shadows)
            vkCmdEndRendering(cmd);
        if (shadow.layout != sampled)
            transition(shadow, sampled);
        beginPass(&color, &depth, true);
        if (sky)
            quad(SkyQuad, textures[0].descriptor, {2, 0, 0, 0, 0, -2, 0, 0, 0, 0, 1, 0, -1, 1, 0, 1});
    }
    void draw(uint32_t id, const Range *ranges, uint32_t count, const Matrix &transform, int kind) {
        const auto &mesh = meshes.at(id);
        bindMesh(mesh);
        Push p;
        p.transform = transform;
        p.kind = kind >= Unlit ? Unlit : kind;
        for (uint32_t i = 0; i < count; ++i) {
            const Range &range = ranges[i];
            require(uint64_t(range.first) + range.count <= mesh.indexCount, "Invalid draw range");
            bool cut = range.emissiveCutoff[3] >= 0;
            Pass pass = range.blend ? (cut ? BlendCutout : Blend) : (cut ? Cutout : Opaque);
            if (casting)
                pass = Shadow;
            else if (kind == 3)
                pass = Line;
            else if (kind == 4)
                pass = Marker;
            p.response = range.response;
            p.emissiveCutoff = range.emissiveCutoff;
            drawState(pass, textures.at(casting && !cut ? 0 : range.texture).descriptor, p);
            // Neighbouring visible tiles often occupy one contiguous section
            // of the same index buffer. Merge only consecutive equal materials.
            uint32_t length = range.count;
            while (i + 1 < count) {
                const Range &next = ranges[i + 1];
                if (next.first != range.first + length || next.texture != range.texture ||
                    next.blend != range.blend || next.response != range.response ||
                    next.emissiveCutoff != range.emissiveCutoff)
                    break;
                require(uint64_t(next.first) + next.count <= mesh.indexCount, "Invalid draw range");
                length += next.count;
                ++i;
            }
            vkCmdDrawIndexed(cmd, length, 1, range.first, 0, 0);
        }
    }
    void instrument(const Matrix &matrix, const float *quads, uint32_t count, uint32_t texture,
                    const Vec4 &tint) {
        require(count % 4 == 0 &&
                    (glyphCount + uint64_t(count) * 3 / 2) * sizeof(Vertex) <= glyphs.capacity,
                "Instrument vertex limit");
        auto dst = static_cast<Vertex *>(glyphs.mapped);
        uint32_t first = glyphCount;
        for (uint32_t i = 0; i < count; i += 4) {
            for (int corner : {0, 1, 2, 0, 2, 3}) {
                const auto v = quads + (i + corner) * 5;
                dst[glyphCount++] = {{v[0], v[1], v[2]}, {}, {v[3], v[4]}, 0xffffffff};
            }
        }
        Push p;
        p.transform = matrix;
        p.tint = tint;
        p.kind = Unlit;
        drawState(Blend, textures.at(texture).descriptor, p);
        VkDeviceSize offset = 0;
        vkCmdBindVertexBuffers(cmd, 0, 1, &glyphs.handle, &offset);
        vkCmdDraw(cmd, glyphCount - first, 1, first, 0);
    }
    Image &output() { return scaled ? full : color; }
    void beginHud() {
        vkCmdEndRendering(cmd);
        if (!scaled)
            return;
        transition(color, transferSrc);
        transition(full, transferDst);
        VkImageBlit blit{};
        blit.srcSubresource = blit.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
        blit.srcOffsets[1] = {int(color.size.width), int(color.size.height), 1};
        blit.dstOffsets[1] = {int(full.size.width), int(full.size.height), 1};
        vkCmdBlitImage(cmd, color.handle, transferSrc, full.handle, transferDst, 1, &blit,
                       VK_FILTER_LINEAR);
    }
    void panel(VkExtent2D size, const void *pixels, float x, float y, float w, float h) {
        if (panelCount == panels.size())
            panels.emplace_back();
        Panel &p = panels[panelCount++];
        if (pixels)
            uploadPixels(p.image, p.staging, size, pixels, false);
        auto extent = output().size;
        p.transform = {2 * w / extent.width,
                       0,
                       0,
                       0,
                       0,
                       -2 * h / extent.height,
                       0,
                       0,
                       0,
                       0,
                       1,
                       0,
                       2 * x / extent.width - 1,
                       1 - 2 * y / extent.height,
                       0,
                       1};
    }
    void endFrame() {
        beginPass(&output(), nullptr, false);
        for (uint32_t i = 0; i < panelCount; ++i)
            quad(HudQuad, panels[i].image.descriptor, panels[i].transform);
        vkCmdEndRendering(cmd);
        transition(output(), transferSrc);
        submit();
    }
    void readback(void *pixels) {
        wait(rendered);
        wait(copied);
        const auto &image = output();
        auto size = image.size;
        size_t length = size_t(size.width) * size.height * 4;
        makeBuffer(staging, length, VK_BUFFER_USAGE_TRANSFER_DST_BIT);
        record(cmd);
        VkBufferImageCopy region{};
        region.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
        region.imageExtent = {size.width, size.height, 1};
        vkCmdCopyImageToBuffer(cmd, image.handle, transferSrc, staging.handle, 1, &region);
        submit(true);
        memcpy(pixels, staging.mapped, length);
    }

    void destroySwapchain() {
        for (auto sem : ready)
            vkDestroySemaphore(device, sem, nullptr);
        ready.clear();
        vkDestroySwapchainKHR(device, swapchain, nullptr);
        swapchain = VK_NULL_HANDLE;
    }
    void recreate() {
        VK_CHECK(vkDeviceWaitIdle(device));
        destroySwapchain();
        VkSurfaceCapabilitiesKHR caps;
        VK_CHECK(vkGetPhysicalDeviceSurfaceCapabilitiesKHR(physical, surface, &caps));
        require(caps.supportedUsageFlags & VK_IMAGE_USAGE_TRANSFER_DST_BIT,
                "Surface cannot accept Vulkan transfers");
        uint32_t n = 0;
        VK_CHECK(vkGetPhysicalDeviceSurfaceFormatsKHR(physical, surface, &n, nullptr));
        vector<VkSurfaceFormatKHR> formats(n);
        VK_CHECK(vkGetPhysicalDeviceSurfaceFormatsKHR(physical, surface, &n, formats.data()));
        auto format =
            find_if(formats.begin(), formats.end(), [](auto f) { return f.format == colorFormat; });
        require(format != formats.end(), "Surface requires BGRA8 UNORM support");
        VK_CHECK(vkGetPhysicalDeviceSurfacePresentModesKHR(physical, surface, &n, nullptr));
        vector<VkPresentModeKHR> modes(n);
        VK_CHECK(vkGetPhysicalDeviceSurfacePresentModesKHR(physical, surface, &n, modes.data()));
        VkSwapchainCreateInfoKHR info{VK_STRUCTURE_TYPE_SWAPCHAIN_CREATE_INFO_KHR};
        info.surface = surface;
        info.minImageCount = caps.minImageCount + 1;
        if (caps.maxImageCount)
            info.minImageCount = min(info.minImageCount, caps.maxImageCount);
        info.imageFormat = format->format;
        info.imageColorSpace = format->colorSpace;
        info.imageArrayLayers = 1;
        info.imageUsage = VK_IMAGE_USAGE_TRANSFER_DST_BIT;
        info.preTransform = caps.currentTransform;
        info.compositeAlpha = static_cast<VkCompositeAlphaFlagBitsKHR>(caps.supportedCompositeAlpha &
                                                                       -caps.supportedCompositeAlpha);
        info.presentMode = VK_PRESENT_MODE_FIFO_KHR;
        for (auto mode : {VK_PRESENT_MODE_MAILBOX_KHR, VK_PRESENT_MODE_IMMEDIATE_KHR})
            if (find(modes.begin(), modes.end(), mode) != modes.end())
                info.presentMode = mode;
        info.clipped = true;
        swapSize = caps.currentExtent.width == UINT32_MAX ? output().size : caps.currentExtent;
        if (!swapSize.width || !swapSize.height)
            return;
        info.imageExtent = swapSize;
        VK_CHECK(vkCreateSwapchainKHR(device, &info, nullptr, &swapchain));
        VK_CHECK(vkGetSwapchainImagesKHR(device, swapchain, &n, nullptr));
        swapImages.resize(n);
        VK_CHECK(vkGetSwapchainImagesKHR(device, swapchain, &n, swapImages.data()));
        ready.resize(n);
        VkSemaphoreCreateInfo sem{VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO};
        for (auto &s : ready)
            VK_CHECK(vkCreateSemaphore(device, &sem, nullptr, &s));
        outdated = false;
    }
    void present() {
        if (outdated)
            recreate();
        if (!swapchain)
            return;
        uint32_t index;
        auto result =
            vkAcquireNextImageKHR(device, swapchain, UINT64_MAX, acquired, VK_NULL_HANDLE, &index);
        if (result == VK_ERROR_OUT_OF_DATE_KHR) {
            outdated = true;
            return;
        }
        if (result == VK_SUBOPTIMAL_KHR)
            outdated = true;
        else
            VK_CHECK(result);
        record(copyCmd);
        auto image = swapImages[index];
        barrier(copyCmd, image, VK_IMAGE_ASPECT_COLOR_BIT, VK_IMAGE_LAYOUT_UNDEFINED, transferDst);
        auto src = output().size;
        if (src.width == swapSize.width && src.height == swapSize.height) {
            VkImageCopy copy{};
            copy.srcSubresource = copy.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
            copy.extent = {src.width, src.height, 1};
            vkCmdCopyImage(copyCmd, output().handle, transferSrc, image, transferDst, 1, &copy);
        } else {
            VkImageBlit blit{};
            blit.srcSubresource = blit.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
            blit.srcOffsets[1] = {int(src.width), int(src.height), 1};
            blit.dstOffsets[1] = {int(swapSize.width), int(swapSize.height), 1};
            vkCmdBlitImage(copyCmd, output().handle, transferSrc, image, transferDst, 1, &blit,
                           VK_FILTER_NEAREST);
        }
        barrier(copyCmd, image, VK_IMAGE_ASPECT_COLOR_BIT, transferDst, VK_IMAGE_LAYOUT_PRESENT_SRC_KHR);
        VK_CHECK(vkEndCommandBuffer(copyCmd));
        VK_CHECK(vkResetFences(device, 1, &copied));
        // The initial UNDEFINED -> TRANSFER_DST barrier must also wait for
        // acquisition. This submission contains only the presentation copy.
        VkPipelineStageFlags stage = VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT;
        VkSubmitInfo submit{VK_STRUCTURE_TYPE_SUBMIT_INFO};
        submit.waitSemaphoreCount = 1;
        submit.pWaitSemaphores = &acquired;
        submit.pWaitDstStageMask = &stage;
        submit.commandBufferCount = 1;
        submit.pCommandBuffers = &copyCmd;
        submit.signalSemaphoreCount = 1;
        submit.pSignalSemaphores = &ready[index];
        VK_CHECK(vkQueueSubmit(queue, 1, &submit, copied));
        VkPresentInfoKHR show{VK_STRUCTURE_TYPE_PRESENT_INFO_KHR};
        show.waitSemaphoreCount = 1;
        show.pWaitSemaphores = &ready[index];
        show.swapchainCount = 1;
        show.pSwapchains = &swapchain;
        show.pImageIndices = &index;
        result = vkQueuePresentKHR(queue, &show);
        if (result == VK_ERROR_OUT_OF_DATE_KHR || result == VK_SUBOPTIMAL_KHR)
            outdated = true;
        else
            VK_CHECK(result);
    }
};

thread_local string error;
template <typename F> int invoke(F fn) noexcept {
    try {
        return fn();
    } catch (const exception &e) {
        error = e.what();
        return -1;
    }
}
} // namespace

// The Python owner uses one context per view. Every throwing call is checked
// before the next command, so partially recorded frames can be safely torn down.
extern "C" {
const char *dl_vk_error() {
    return error.c_str();
}
Renderer *dl_vk_create(SDL_Window *window, uint32_t size) {
    try {
        auto renderer = make_unique<Renderer>();
        renderer->init(window, size);
        return renderer.release();
    } catch (const exception &e) {
        error = e.what();
        return nullptr;
    }
}
void dl_vk_destroy(Renderer *r) {
    delete r;
}
const char *dl_vk_name(Renderer *r) {
    return r->properties.deviceName;
}
void dl_vk_size(Renderer *r, int *w, int *h) {
    SDL_Vulkan_GetDrawableSize(r->window, w, h);
}
int dl_vk_texture(Renderer *r, uint32_t w, uint32_t h, const void *pixels) {
    return invoke([&] { return r->uploadTexture({w, h}, pixels); });
}
int dl_vk_mesh(Renderer *r, const Vertex *vertices, uint32_t count, const uint32_t *indices,
               uint32_t indexCount) {
    return invoke([&] { return r->uploadMesh(vertices, count, indices, indexCount); });
}
int dl_vk_skin(Renderer *r, const void *data, uint32_t vertices, uint32_t bones) {
    return invoke([&] {
        r->makeBuffer(r->influences, size_t(vertices) * 32, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT);
        memcpy(r->influences.mapped, data, size_t(vertices) * 32);
        r->makeBuffer(r->palette, size_t(bones) * 96, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT);
        r->updateFrameSet();
        return 0;
    });
}
int dl_vk_palette(Renderer *r, const void *data, size_t bytes) {
    return invoke([&] {
        require(bytes <= r->palette.capacity, "Invalid bone palette");
        memcpy(r->palette.mapped, data, bytes);
        return 0;
    });
}
int dl_vk_begin(Renderer *r, uint32_t w, uint32_t h, uint32_t rw, uint32_t rh, const Frame *frame) {
    return invoke([&] {
        r->beginFrame({w, h}, {rw, rh}, *frame);
        return 0;
    });
}
int dl_vk_static_shadow(Renderer *r) {
    return invoke([&] {
        r->beginPass(nullptr, &r->staticShadow, true);
        return 0;
    });
}
int dl_vk_dynamic_shadow(Renderer *r, int refresh) {
    return invoke([&] {
        r->dynamicShadow(refresh);
        return 0;
    });
}
int dl_vk_scene(Renderer *r, int shadow, int sky) {
    return invoke([&] {
        r->scene(shadow, sky);
        return 0;
    });
}
int dl_vk_draw(Renderer *r, uint32_t mesh, const Range *ranges, uint32_t count, const Matrix *matrix,
               int kind) {
    return invoke([&] {
        r->draw(mesh, ranges, count, *matrix, kind);
        return 0;
    });
}
int dl_vk_instrument(Renderer *r, const Matrix *matrix, const float *quads, uint32_t count,
                     uint32_t texture, const Vec4 *tint) {
    return invoke([&] {
        r->instrument(*matrix, quads, count, texture, *tint);
        return 0;
    });
}
int dl_vk_hud(Renderer *r) {
    return invoke([&] {
        r->beginHud();
        return 0;
    });
}
int dl_vk_panel(Renderer *r, uint32_t w, uint32_t h, const void *pixels, float x, float y, float width,
                float height) {
    return invoke([&] {
        r->panel({w, h}, pixels, x, y, width, height);
        return 0;
    });
}
int dl_vk_end(Renderer *r) {
    return invoke([&] {
        r->endFrame();
        return 0;
    });
}
int dl_vk_wait(Renderer *r) {
    return invoke([&] {
        r->wait(r->rendered);
        return 0;
    });
}
int dl_vk_read(Renderer *r, void *pixels) {
    return invoke([&] {
        r->readback(pixels);
        return 0;
    });
}
int dl_vk_present(Renderer *r) {
    return invoke([&] {
        r->present();
        return 0;
    });
}
}
