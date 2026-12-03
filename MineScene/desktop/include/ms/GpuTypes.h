#pragma once

#include "ms/CoreTypes.h"

#include <glad/gl.h>

#include <cstdint>
#include <vector>

namespace ms
{

struct PngImage
{
    int width{ 0 };
    int height{ 0 };
    std::vector<unsigned char> pixels;
};

struct IconTexture
{
    GLuint texture{ 0 };
    ImVec2 size{ 0.0f, 0.0f };
};

struct Vertex
{
    glm::vec3 position{ 0.0f };
    glm::vec3 normal{ 0.0f, 0.0f, 1.0f };
    glm::vec4 color{ 1.0f };
};

struct TexturedVertex
{
    glm::vec3 position{ 0.0f };
    glm::vec3 normal{ 0.0f, 0.0f, 1.0f };
    glm::vec2 uv{ 0.0f };
};

struct ControllerVertex
{
    glm::vec3 position{ 0.0f };
    glm::vec2 uv{ 0.0f };
    int textureSlot{ 0 };
};

struct GpuMesh
{
    GLuint vao{ 0 };
    GLuint vbo{ 0 };
    GLuint ebo{ 0 };
    GLsizei indexCount{ 0 };
};

struct PointChunkGpu
{
    GpuMesh gpu;
    std::size_t uploadedStride{ 0 };
    std::size_t uploadedPointCount{ 0 };
    std::size_t gpuBytes{ 0 };
    std::uint64_t lastTouchedTick{ 0 };
};

struct ControllerMeshData
{
    std::vector<glm::vec3> points;
    std::vector<glm::uvec3> triangles;
    std::vector<glm::vec2> uvs;
    std::vector<int> faceRegionIds;
};

struct ColoredMeshData
{
    std::vector<Vertex> vertices;
    std::vector<uint32_t> indices;
};

struct TexturedMeshData
{
    std::vector<TexturedVertex> vertices;
    std::vector<uint32_t> indices;
};

struct GpuTexturedMesh
{
    GLuint vao{ 0 };
    GLuint vbo{ 0 };
    GLuint ebo{ 0 };
    GLuint texture{ 0 };
    GLsizei indexCount{ 0 };
};

struct ControllerGpu
{
    GLuint vao{ 0 };
    GLuint vbo{ 0 };
    GLuint ebo{ 0 };
    GLuint textures[3]{ 0, 0, 0 };
    GLsizei indexCount{ 0 };
};

} // namespace ms
