#include "engine.hpp"

#define GLM_FORCE_RADIANS
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

#include <algorithm>
#include <chrono>
#include <filesystem>

namespace
{
    std::string resolveShaderPath(const std::string &filename)
    {
        if (std::filesystem::exists(filename))
            return filename;
#ifdef SHADER_DIR
        std::filesystem::path fallback = std::filesystem::path(SHADER_DIR) / filename;
        if (std::filesystem::exists(fallback))
            return fallback.string();
#endif
        return filename;
    }
}

struct PushConstantData
{
    glm::mat4 model;
};
struct UniformBufferObject
{
    glm::vec3 lightPos;
    float _pad0;
    glm::vec3 cameraPos;
    float _pad1;
    glm::mat4 view;
    glm::mat4 proj;
};

EngineApplication::EngineApplication()
{

    createUniformBuffers();
    createDescriptorSetLayout();
    createDescriptorPool();
    createPipelineLayout();

    pipeline = std::make_unique<PipeLine>(
        device,
        renderer.getSwapChainRenderPass(),
        pipelineLayout,
        resolveShaderPath("vert.spv"),
        resolveShaderPath("frag.spv"));
    swapChainExtent = renderer.getSwapChainExtent();
}

EngineApplication::~EngineApplication()
{
    daemon_running.store(false, std::memory_order_release);
    if (daemon.joinable())
        daemon.join();
    vkDeviceWaitIdle(device.getDevice());

    model.reset();
    pipeline.reset();

    for (size_t i = 0; i < SwapChain::MAX_FRAMES_IN_FLIGHT; i++)
    {
        vkDestroyBuffer(device.getDevice(), uniformBuffers[i], nullptr);
        vkFreeMemory(device.getDevice(), uniformBuffersMemory[i], nullptr);
    }
    vkDestroyDescriptorPool(device.getDevice(), descriptorPool, nullptr);
    vkDestroyDescriptorSetLayout(device.getDevice(), descriptorSetLayout, nullptr);
}
void EngineApplication::run()
{
    daemon_running.store(true, std::memory_order_release);
    daemon = std::thread(&EngineApplication::daemon_run, this);
}
void EngineApplication::renderFrame()
{
    glfwPollEvents();
    if (!model)
        return;

    const glm::vec3 camera_pos = {1.15f, 0.75f, 0.65f};
    const glm::vec3 light_pos = {0.5f, 0.5f, 2.0f};
    UniformBufferObject ubo{};

    ubo.view = glm::lookAt(camera_pos, glm::vec3(0.08f, 0.20f, -0.15f), glm::vec3(0.0f, 0.0f, 1.0f));
    ubo.proj = glm::perspective(glm::radians(45.0f), swapChainExtent.width / (float)swapChainExtent.height, 0.1f, 10.0f);
    ubo.proj[1][1] *= -1;
    ubo.cameraPos = camera_pos;
    ubo.lightPos = light_pos;

    std::vector<glm::mat4> localPose;
    {
        std::lock_guard<std::mutex> lock(m);
        localPose = pose;
    }

    if (auto commandBuffer = renderer.beginFrame())
    {
        int frameIndex = renderer.getFrameIndex();
        memcpy(uniformBuffersMapped[frameIndex], &ubo, sizeof(ubo));
        renderer.beginSwapChainRenderPass(commandBuffer);
        pipeline->bind(commandBuffer);
        model->bind(commandBuffer);
        vkCmdBindDescriptorSets(commandBuffer, VK_PIPELINE_BIND_POINT_GRAPHICS, pipelineLayout, 0, 1,
                                &descriptorSets[frameIndex], 0, nullptr);

        const uint32_t drawCount = std::min<uint32_t>(
            objCount,
            static_cast<uint32_t>(std::min(localPose.size(), drawRanges.size())));
        for (uint32_t i = 0; i < drawCount; i++)
        {
            if (drawRanges[i].indexCount == 0)
                continue;
            PushConstantData push{};
            push.model = localPose[i];

            vkCmdPushConstants(commandBuffer,
                               pipelineLayout,
                               VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                               0,
                               sizeof(PushConstantData),
                               &push);
            model->draw(commandBuffer, drawRanges[i].indexCount, drawRanges[i].firstIndex);
        }

        PushConstantData axisPush{};
        axisPush.model = glm::mat4(1.0f);
        vkCmdPushConstants(commandBuffer,
                           pipelineLayout,
                           VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                           0,
                           sizeof(PushConstantData),
                           &axisPush);

        model->draw(commandBuffer, 6, axisFirstIndex);
        model->draw(commandBuffer, 6, axisFirstIndex + 6);
        model->draw(commandBuffer, 6, axisFirstIndex + 12);

        renderer.endSwapChainRenderPass(commandBuffer);
        renderer.endFrame();
    }
}
void EngineApplication::daemon_run()
{
    while ((!window.shouldClose()) && daemon_running.load(std::memory_order_acquire))
    {
        renderFrame();
    }

    vkDeviceWaitIdle(device.getDevice());
}

void EngineApplication::update(std::vector<Engine::Matrix<float, 4, 4>> &mpose)
{
    std::lock_guard<std::mutex> lock(m);
    const size_t n = std::min<size_t>(mpose.size(), pose.size());
    for (size_t i = 0; i < n; i++)
        pose[i] = glm::transpose(glm::make_mat4(mpose[i].data));
    for (size_t i = n; i < pose.size(); i++)
        pose[i] = glm::mat4(1.0f);
}
void EngineApplication::loadWorld(const std::vector<Engine::Link *> links)
{
    std::vector<Model::Vertex> vertices;
    std::vector<INDICES_TYPE> indices;
    std::vector<DrawRange> ranges;
    ranges.reserve(links.size());

    for (size_t i = 0; i < links.size(); i++)
    {
        std::vector<Model::Vertex> vert;
        std::vector<INDICES_TYPE> ind;
        const uint32_t firstIndex = static_cast<uint32_t>(indices.size());
        const uint32_t vertexOffset = static_cast<uint32_t>(vertices.size());
        parseLink(links[i], vert, ind, vertexOffset);
        vertices.insert(vertices.end(), vert.begin(), vert.end());
        indices.insert(indices.end(), ind.begin(), ind.end());
        ranges.push_back(DrawRange{firstIndex, static_cast<uint32_t>(ind.size())});
    }

    const uint32_t axisStart = static_cast<uint32_t>(indices.size());
    // y axis
    INDICES_TYPE bias = static_cast<INDICES_TYPE>(vertices.size());
    vertices.push_back({{0, 0, 0}, {0, 1, 0}, {0, 0, 1}});
    vertices.push_back({{LINE_WIDTH, 0, 0}, {0, 1, 0}, {0, 0, 1}});
    vertices.push_back({{0, 0.5, 0}, {0, 1, 0}, {0, 0, 1}});
    vertices.push_back({{LINE_WIDTH, 0.5, 0}, {0, 1, 0}, {0, 0, 1}});
    indices.push_back(bias + 0);
    indices.push_back(bias + 1);
    indices.push_back(bias + 2);
    indices.push_back(bias + 1);
    indices.push_back(bias + 3);
    indices.push_back(bias + 2);

    // x axis
    bias = static_cast<INDICES_TYPE>(vertices.size());
    vertices.push_back({{0, 0, 0}, {1, 0, 0}, {0, 0, 1}});
    vertices.push_back({{0, LINE_WIDTH, 0}, {1, 0, 0}, {0, 0, 1}});
    vertices.push_back({{0.5, 0, 0}, {1, 0, 0}, {0, 0, 1}});
    vertices.push_back({{0.5, LINE_WIDTH, 0}, {1, 0, 0}, {0, 0, 1}});
    indices.push_back(bias + 2);
    indices.push_back(bias + 1);
    indices.push_back(bias + 0);
    indices.push_back(bias + 2);
    indices.push_back(bias + 3);
    indices.push_back(bias + 1);

    // z axis
    bias = static_cast<INDICES_TYPE>(vertices.size());
    vertices.push_back({{0, 0, 0}, {0, 0, 1}, {1, 0, 0}});
    vertices.push_back({{0, LINE_WIDTH, 0}, {0, 0, 1}, {1, 0, 0}});
    vertices.push_back({{0, 0, 0.5}, {0, 0, 1}, {1, 0, 0}});
    vertices.push_back({{0, LINE_WIDTH, 0.5}, {0, 0, 1}, {1, 0, 0}});
    indices.push_back(bias + 0);
    indices.push_back(bias + 1);
    indices.push_back(bias + 2);
    indices.push_back(bias + 1);
    indices.push_back(bias + 3);
    indices.push_back(bias + 2);

    {
        std::lock_guard<std::mutex> lock(m);
        objCount = static_cast<uint32_t>(links.size());
        pose.assign(links.size(), glm::mat4(1.0f));
        drawRanges = std::move(ranges);
        axisFirstIndex = axisStart;
    }

    model = std::make_unique<Model>(device, vertices, indices);
}

void EngineApplication::createDescriptorSetLayout()
{
    VkDescriptorSetLayoutBinding uboLayoutBinding{};
    uboLayoutBinding.binding = 0;
    uboLayoutBinding.descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
    uboLayoutBinding.descriptorCount = 1;
    uboLayoutBinding.stageFlags = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
    uboLayoutBinding.pImmutableSamplers = nullptr;

    VkDescriptorSetLayoutCreateInfo layoutInfo{};
    layoutInfo.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    layoutInfo.bindingCount = 1;
    layoutInfo.pBindings = &uboLayoutBinding;

    if (vkCreateDescriptorSetLayout(device.getDevice(), &layoutInfo, nullptr, &descriptorSetLayout) != VK_SUCCESS)
    {
        throw std::runtime_error("failed to create descriptor set layout");
    }
}

void EngineApplication::createPipelineLayout()
{
    VkPushConstantRange pushConstantRange{};
    pushConstantRange.stageFlags = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
    pushConstantRange.offset = 0;
    pushConstantRange.size = sizeof(PushConstantData);
    VkPipelineLayoutCreateInfo pipelineLayoutInfo{};
    pipelineLayoutInfo.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    pipelineLayoutInfo.setLayoutCount = 1;
    pipelineLayoutInfo.pSetLayouts = &descriptorSetLayout;
    pipelineLayoutInfo.pushConstantRangeCount = 1;
    pipelineLayoutInfo.pPushConstantRanges = &pushConstantRange;

    if (vkCreatePipelineLayout(device.getDevice(), &pipelineLayoutInfo, nullptr, &pipelineLayout) !=
        VK_SUCCESS)
    {
        throw std::runtime_error("failed to create pipeline layout!");
    }
}

void EngineApplication::createUniformBuffers()
{
    VkDeviceSize bufferSize = sizeof(UniformBufferObject);
    uniformBuffers.resize(SwapChain::MAX_FRAMES_IN_FLIGHT);
    uniformBuffersMemory.resize(SwapChain::MAX_FRAMES_IN_FLIGHT);
    uniformBuffersMapped.resize(SwapChain::MAX_FRAMES_IN_FLIGHT);

    for (size_t i = 0; i < SwapChain::MAX_FRAMES_IN_FLIGHT; i++)
    {
        device.createBuffer(bufferSize, VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT,
                            VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
                            uniformBuffers[i], uniformBuffersMemory[i]);
        vkMapMemory(device.getDevice(), uniformBuffersMemory[i], 0, bufferSize, 0, &uniformBuffersMapped[i]);
    }
}

void EngineApplication::createDescriptorPool()
{
    VkDescriptorPoolSize poolSize{};
    poolSize.type = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
    poolSize.descriptorCount = static_cast<uint32_t>(SwapChain::MAX_FRAMES_IN_FLIGHT);

    VkDescriptorPoolCreateInfo poolInfo{};
    poolInfo.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    poolInfo.poolSizeCount = 1;
    poolInfo.pPoolSizes = &poolSize;
    poolInfo.maxSets = static_cast<uint32_t>(SwapChain::MAX_FRAMES_IN_FLIGHT);
    if (vkCreateDescriptorPool(device.getDevice(), &poolInfo, nullptr, &descriptorPool) != VK_SUCCESS)
    {
        throw std::runtime_error("failed to create descriptor pool!");
    }

    std::vector<VkDescriptorSetLayout> layouts(SwapChain::MAX_FRAMES_IN_FLIGHT, descriptorSetLayout);
    VkDescriptorSetAllocateInfo allocInfo{};
    allocInfo.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
    allocInfo.descriptorPool = descriptorPool;
    allocInfo.descriptorSetCount = static_cast<uint32_t>(SwapChain::MAX_FRAMES_IN_FLIGHT);
    allocInfo.pSetLayouts = layouts.data();
    descriptorSets.resize(SwapChain::MAX_FRAMES_IN_FLIGHT);
    if (vkAllocateDescriptorSets(device.getDevice(), &allocInfo, descriptorSets.data()) != VK_SUCCESS)
    {
        throw std::runtime_error("failed to allocate descriptor sets!");
    }

    for (size_t i = 0; i < SwapChain::MAX_FRAMES_IN_FLIGHT; i++)
    {
        VkDescriptorBufferInfo bufferInfo{};
        bufferInfo.buffer = uniformBuffers[i];
        bufferInfo.offset = 0;
        bufferInfo.range = sizeof(UniformBufferObject);

        VkWriteDescriptorSet descriptorWrite{};
        descriptorWrite.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        descriptorWrite.dstSet = descriptorSets[i];
        descriptorWrite.dstBinding = 0;
        descriptorWrite.dstArrayElement = 0;
        descriptorWrite.descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
        descriptorWrite.descriptorCount = 1;
        descriptorWrite.pBufferInfo = &bufferInfo;
        descriptorWrite.pImageInfo = nullptr; // Optional
        descriptorWrite.pTexelBufferView = nullptr;
        vkUpdateDescriptorSets(device.getDevice(), 1, &descriptorWrite, 0, nullptr);
    }
}

void EngineApplication::parseLink(Engine::Link *link,
                                  std::vector<Model::Vertex> &vertices,
                                  std::vector<INDICES_TYPE> &indices,
                                  uint32_t vertexOffset)
{
    const auto &meshes = link->get_render_meshes();
    for (const auto &mesh : meshes)
    {
        const glm::vec3 color(mesh.color[0], mesh.color[1], mesh.color[2]);
        const bool hasSmoothNormals = (!mesh.normals.empty() && mesh.normals.size() == mesh.vertices.size());

        if (hasSmoothNormals)
        {
            const uint32_t baseVertex = vertexOffset + static_cast<uint32_t>(vertices.size());
            for (size_t i = 0; i < mesh.vertices.size(); ++i)
            {
                const auto &v = mesh.vertices[i];
                const auto &n = mesh.normals[i];
                vertices.push_back({
                    glm::vec3(static_cast<float>(v[0]), static_cast<float>(v[1]), static_cast<float>(v[2])),
                    color,
                    glm::vec3(static_cast<float>(n[0]), static_cast<float>(n[1]), static_cast<float>(n[2]))});
            }
            for (const auto &tri : mesh.tInd)
            {
                indices.push_back(baseVertex + static_cast<INDICES_TYPE>(tri[0]));
                indices.push_back(baseVertex + static_cast<INDICES_TYPE>(tri[1]));
                indices.push_back(baseVertex + static_cast<INDICES_TYPE>(tri[2]));
            }
        }
        else
        {
            for (const auto &tri : mesh.tInd)
            {
                const auto &v0 = mesh.vertices[tri[0]];
                const auto &v1 = mesh.vertices[tri[1]];
                const auto &v2 = mesh.vertices[tri[2]];

                const glm::vec3 p0(static_cast<float>(v0[0]), static_cast<float>(v0[1]), static_cast<float>(v0[2]));
                const glm::vec3 p1(static_cast<float>(v1[0]), static_cast<float>(v1[1]), static_cast<float>(v1[2]));
                const glm::vec3 p2(static_cast<float>(v2[0]), static_cast<float>(v2[1]), static_cast<float>(v2[2]));

                glm::vec3 faceNormal = glm::cross(p1 - p0, p2 - p0);
                const float len = glm::length(faceNormal);
                faceNormal = (len > 1e-7f) ? (faceNormal / len) : glm::vec3(0.0f, 0.0f, 1.0f);

                const uint32_t baseVertex = vertexOffset + static_cast<uint32_t>(vertices.size());
                vertices.push_back({p0, color, faceNormal});
                vertices.push_back({p1, color, faceNormal});
                vertices.push_back({p2, color, faceNormal});

                indices.push_back(baseVertex + 0);
                indices.push_back(baseVertex + 1);
                indices.push_back(baseVertex + 2);
            }
        }
    }
}