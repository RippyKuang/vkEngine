#pragma once
#include "device.hpp"
#include "swap_chain.hpp"
#include "pipeline.hpp"
#include "model.hpp"
#include "items.h"
#include <atomic>
#include <memory>
#include <array>
#include <thread>
#include <mutex>
class EngineApplication
{
public:
    static constexpr int WIDTH = 1280;
    static constexpr int HEIGHT = 1024;
    static constexpr float LINE_WIDTH = 0.0005;
    EngineApplication();
    ~EngineApplication();

    EngineApplication(const EngineApplication &) = delete;
    EngineApplication &operator=(const EngineApplication &) = delete;
    void run();
    bool shouldClose() { return window.shouldClose(); }
    void renderFrame();
    void update(std::vector<Engine::Matrix<float, 4, 4>> &pose);
    void loadWorld(const std::vector<Engine::Link *>);

private:
    std::thread daemon;
    std::atomic<bool> daemon_running{false};
    std::mutex m;
    Window window{WIDTH, HEIGHT, "vkEngine"};
    Device device{window};
    Renderer renderer{window, device};
    VkExtent2D swapChainExtent;

    VkDescriptorSetLayout descriptorSetLayout;
    VkDescriptorPool descriptorPool;
    std::vector<VkDescriptorSet> descriptorSets;
    VkPipelineLayout pipelineLayout;

    std::unique_ptr<PipeLine> pipeline;
    std::unique_ptr<Model> model;

    std::vector<VkBuffer> uniformBuffers;
    std::vector<VkDeviceMemory> uniformBuffersMemory;
    std::vector<glm::mat4> pose;
    std::vector<void *> uniformBuffersMapped;
    struct DrawRange
    {
        uint32_t firstIndex = 0;
        uint32_t indexCount = 0;
    };
    std::vector<DrawRange> drawRanges;
    uint32_t axisFirstIndex = 0;
    uint32_t objCount = 0;


    void createDescriptorSetLayout();
    void createPipelineLayout();
    void createUniformBuffers();
    void createDescriptorPool();
    void daemon_run();
    void parseLink(Engine::Link *link, std::vector<Model::Vertex>&, std::vector<INDICES_TYPE>& indices,uint32_t offset = 0);
};
