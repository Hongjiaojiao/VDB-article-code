#pragma once

#include "ms/CoreTypes.h"
#include "ms/GpuTypes.h"

#include <filesystem>
#include <string>
#include <vector>

namespace ms
{

struct PointChunk
{
    std::size_t begin{ 0 };
    std::size_t end{ 0 };
    Bounds bounds;

    std::size_t size() const
    {
        return end > begin ? ( end - begin ) : 0;
    }
};

struct MeshBvhNode
{
    Bounds bounds;
    uint32_t first{ 0 };
    uint32_t second{ 0 };
    uint32_t count{ 0 };

    bool leaf() const
    {
        return count > 0;
    }
};

struct TexturedSubmesh
{
    std::filesystem::path texturePath;
    TexturedMeshData mesh;
    PngImage decodedTexture;
    GpuTexturedMesh gpu;
    Bounds bounds;
    std::vector<uint32_t> meshBvhTriangles;
    std::vector<MeshBvhNode> meshBvhNodes;
    std::size_t textureBytes{ 0 };
    std::size_t gpuBytes{ 0 };
    std::uint64_t lastTouchedTick{ 0 };
};

struct SceneObject
{
    std::string name;
    std::filesystem::path sourcePath;
    DataKind kind{ DataKind::Mesh };
    std::vector<Vertex> vertices;
    std::vector<glm::vec3> pointPositions;
    std::vector<glm::u8vec4> pointColors;
    std::vector<PointChunk> pointChunks;
    std::vector<PointChunkGpu> pointChunkGpus;
    std::vector<std::size_t> activePointChunks;
    std::vector<uint32_t> indices;
    std::vector<TexturedSubmesh> texturedSubmeshes;
    std::vector<uint32_t> meshBvhTriangles;
    std::vector<MeshBvhNode> meshBvhNodes;
    Bounds bounds;
    Bounds localBounds;
    glm::dvec3 sourceCenterD{ 0.0 };
    glm::vec3 renderTranslation{ 0.0f };
    std::size_t renderDiscretization{ 1 };
    std::size_t renderedPointCount{ 0 };
    std::size_t renderedChunkCount{ 0 };
    std::size_t activePointCount{ 0 };
    bool visible{ true };
    bool selected{ false };
    bool gpuUploadPending{ false };
    GpuMesh gpu;
    std::size_t rawPointCount{ 0 };
    std::size_t rawVertexCount{ 0 };
    std::size_t rawFaceCount{ 0 };
};

struct FileDialogState
{
    bool openRequested{ false };
    bool visible{ false };
    std::filesystem::path currentDir = std::filesystem::current_path();
    std::filesystem::path selectedPath;
    std::string pathInput;
    std::vector<std::filesystem::path> navigationHistory;
    std::size_t navigationIndex{ 0 };
};

struct ControllerRegionView
{
    glm::vec3 dir;
    glm::vec3 up;
};

} // namespace ms
