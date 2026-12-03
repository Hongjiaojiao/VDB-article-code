#pragma once

#include "ms/GpuTypes.h"

#include <cstddef>
#include <memory>

namespace ms
{

class MineSceneApp;
struct ColoredMeshData;
struct ControllerMeshData;
struct PngImage;
struct SceneObject;

class RenderBackend
{
public:
    virtual ~RenderBackend() = default;

    virtual bool initWindow( MineSceneApp& app ) = 0;
    virtual bool initRenderer( MineSceneApp& app ) = 0;
    virtual void initImGui( MineSceneApp& app ) = 0;
    virtual void shutdown( MineSceneApp& app ) = 0;

    virtual void beginFrame( MineSceneApp& app ) = 0;
    virtual void endFrame( MineSceneApp& app ) = 0;
    virtual void renderScene( MineSceneApp& app ) = 0;

    virtual GLuint uploadTexture( const PngImage& image ) = 0;
    virtual bool uploadColoredMesh( const ColoredMeshData& mesh, GpuMesh& gpu ) = 0;
    virtual bool uploadControllerMesh( const ControllerMeshData& mesh, const std::vector<int>& slots, ControllerGpu& gpu ) = 0;
    virtual bool ensurePointChunkGpu( SceneObject& object, std::size_t chunkIndex, std::size_t stride ) = 0;
    virtual bool uploadSceneObject( SceneObject& object, std::size_t maxTexturedSubmeshes = SIZE_MAX ) = 0;
    virtual void deleteSceneObjectGpu( SceneObject& object ) = 0;
};

std::unique_ptr<RenderBackend> CreateOpenGLRenderBackend();

} // namespace ms
