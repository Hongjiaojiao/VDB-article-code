#include "ms/MineSceneApp.h"

#include "ms/DesktopSupport.h"
#include "ms/ViewportController.h"

#include <GLFW/glfw3.h>

#include <imgui.h>

#include <filesystem>

namespace fs = std::filesystem;

namespace ms
{

int MineSceneApp::run()
{
    controllerPixelSize_ = 128;
    controllerPixelXoffset_ = -18;
    controllerPixelYoffset_ = -18;
    if ( resourceRoot_.empty() )
        resourceRoot_ = resolveResourceRoot_();
    loadSettings_();
    renderBackend_ = CreateOpenGLRenderBackend();

    if ( !initWindow_() )
        return 1;
    if ( !initOpenGL_() )
        return 1;
    initImGui_();
    if ( !initResources_() )
        return 1;
    mainLoop_();
    shutdown_();
    return 0;
}

bool MineSceneApp::initWindow_()
{
    return renderBackend_ ? renderBackend_->initWindow( *this ) : false;
}

bool MineSceneApp::initOpenGL_()
{
    return renderBackend_ ? renderBackend_->initRenderer( *this ) : false;
}

void MineSceneApp::initImGui_()
{
    if ( renderBackend_ )
        renderBackend_->initImGui( *this );
}

bool MineSceneApp::initResources_()
{
    const fs::path textureDir = resolveResourceRoot_() / "textures";
    if ( cornerViewCubeEnabled_ )
    {
        const std::array<fs::path, 3> controllerTextures{
            textureDir / "controller_cube_default.png",
            textureDir / "controller_cube_sides.png",
            textureDir / "controller_cube_edges.png"
        };

        for ( std::size_t i = 0; i < controllerTextures.size(); ++i )
        {
            PngImage image;
            std::string error;
            if ( !LoadPngRgba( controllerTextures[i], image, error ) )
            {
                statusMessage_ = error;
                return false;
            }
            controllerGpu_.textures[i] = renderBackend_->uploadTexture( image );
        }

        controllerMesh_ = BuildControllerMeshData();
        renderBackend_->uploadControllerMesh( controllerMesh_, ControllerTextureSlotsForHover( controllerMesh_, -1 ), controllerGpu_ );
        renderBackend_->uploadColoredMesh( BuildControllerCubeEdgeMeshData( controllerMesh_, { 0.78f, 0.81f, 0.86f, 1.0f } ), controllerCubeEdgeGpu_ );
        refreshControllerArrowMeshes_();
        const float axisBase = 0.5f * kControllerCubeSizeLocal_;
        const glm::vec3 axisOrigin( -axisBase, -axisBase, -axisBase );
        renderBackend_->uploadColoredMesh( BuildControllerAxisMeshData( axisOrigin, { 1.0f, 0.0f, 0.0f }, 0.95f, 0.028f, { 0.95f, 0.38f, 0.43f, 1.0f } ), controllerAxisGpus_[0] );
        renderBackend_->uploadColoredMesh( BuildControllerAxisMeshData( axisOrigin, { 0.0f, 1.0f, 0.0f }, 0.95f, 0.028f, { 0.36f, 0.84f, 0.47f, 1.0f } ), controllerAxisGpus_[1] );
        renderBackend_->uploadColoredMesh( BuildControllerAxisMeshData( axisOrigin, { 0.0f, 0.0f, 1.0f }, 0.95f, 0.028f, { 0.26f, 0.57f, 0.98f, 1.0f } ), controllerAxisGpus_[2] );
    }

    const std::array<std::pair<std::string, fs::path>, 27> icons{
        std::pair{ "open", resourcePath_( "icons/X1/Open files.png" ) },
        { "open_dir", resourcePath_( "icons/X1/Open directory.png" ) },
        { "fit", resourcePath_( "icons/X1/Fit data.png" ) },
        { "front", resourcePath_( "icons/X1/Front View.png" ) },
        { "back", resourcePath_( "icons/X1/Back View.png" ) },
        { "left", resourcePath_( "icons/X1/Left View.png" ) },
        { "right", resourcePath_( "icons/X1/Right View.png" ) },
        { "top", resourcePath_( "icons/X1/Top View.png" ) },
        { "bottom", resourcePath_( "icons/X1/Bottom View.png" ) },
        { "iso", resourcePath_( "icons/X1/Isometric View.png" ) },
        { "iso2", resourcePath_( "icons/X1/Invert View.png" ) },
        { "select", resourcePath_( "icons/X1/Select objects.png" ) },
        { "sort", resourcePath_( "icons/X1/Ribbon Scene Sort by name.png" ) },
        { "show_all", resourcePath_( "icons/X1/Ribbon Scene Show all.png" ) },
        { "hide_all", resourcePath_( "icons/X1/Ribbon Scene Hide all.png" ) },
        { "show_prev", resourcePath_( "icons/X1/Ribbon Scene Show only previous.png" ) },
        { "show_next", resourcePath_( "icons/X1/Ribbon Scene Show only next.png" ) },
        { "rename", resourcePath_( "icons/X1/Ribbon Scene Rename.png" ) },
        { "remove", resourcePath_( "icons/X1/Ribbon Scene Remove selected objects.png" ) },
        { "select_all", resourcePath_( "icons/X1/Ribbon Scene Select all.png" ) },
        { "unselect_all", resourcePath_( "icons/X1/Ribbon Scene Unselect all.png" ) },
        { "projection_p", resourcePath_( "independent_icons/X1/Viewport projection perspective.png" ) },
        { "projection_o", resourcePath_( "independent_icons/X1/Viewport projection orthographic.png" ) },
        { "basis", resourcePath_( "independent_icons/X1/Viewport basis.png" ) },
        { "camera", resourcePath_( "icons/X1/Camera.png" ) },
        { "settings", resourcePath_( "icons/X1/Viewer settings.png" ) },
        { "info", resourcePath_( "icons/X1/Object Info.png" ) }
    };

    for ( const auto& [key, path] : icons )
    {
        PngImage image;
        std::string error;
        if ( !LoadPngRgba( path, image, error ) )
        {
            statusMessage_ = error;
            return false;
        }
        iconTextures_[key] = { renderBackend_->uploadTexture( image ), ImVec2( float( image.width ), float( image.height ) ) };
    }

    return true;
}

void MineSceneApp::shutdown_()
{
    cancelVdbQuery_();
    cancelInitialMapBuild_();
    if ( vdbQueryFuture_.valid() )
        vdbQueryFuture_.wait();
    if ( vdbMapCatalogFuture_.valid() )
        vdbMapCatalogFuture_.wait();
    if ( initialMapBuildFuture_.valid() )
        initialMapBuildFuture_.wait();
    if ( terrainMeshFuture_.valid() )
        terrainMeshFuture_.wait();
    saveSettings_();
    if ( renderBackend_ )
        renderBackend_->shutdown( *this );
}

void MineSceneApp::mainLoop_()
{
    while ( !glfwWindowShouldClose( window_ ) )
    {
        glfwPollEvents();
        beginFrame_();
        pollLoadingJob_();
        pollVdbMapCatalog_();
        pollUpdateWindowSettings_();
        pollBackendStatus_();
        pollVdbQueryJob_();
        pollInitialMapBuildJob_();
        pollTerrainMeshJob_();
        updateLayout_();
        invalidateViewProjectionCache_();
        handleViewportInteraction_();
        invalidateViewProjectionCache_();
        updateDynamicPointCloudLod_();
        processPendingTexturedMeshUploads_();
        renderScene_();
        drawUi_();
        endFrame_();
    }
}

void MineSceneApp::beginFrame_()
{
    const double now = window_ ? glfwGetTime() : 0.0;
    if ( lastFrameStartTime_ >= 0.0 )
    {
        frameTimeMs_ = std::max( 0.0, now - lastFrameStartTime_ ) * 1000.0;
        if ( smoothedFrameTimeMs_ <= 0.0 )
            smoothedFrameTimeMs_ = frameTimeMs_;
        else
            smoothedFrameTimeMs_ = smoothedFrameTimeMs_ * 0.85 + frameTimeMs_ * 0.15;
    }
    lastFrameStartTime_ = now;
    if ( renderBackend_ )
        renderBackend_->beginFrame( *this );
}

void MineSceneApp::endFrame_()
{
    if ( renderBackend_ )
        renderBackend_->endFrame( *this );
}

void MineSceneApp::updateLayout_()
{
    const float bottomReserved = std::min( kConsoleHeight_, std::max( 0.0f, float( windowHeight_ ) - kRibbonHeight_ - 220.0f ) );
    const float rightReserved = kGlFilterToolbarWidth_;
    viewportRect_.pos = ImVec2( panelDockOnRight_ ? 0.0f : panelWidth_, kRibbonHeight_ );
    viewportRect_.size = ImVec2(
        std::max( float( windowWidth_ ) - panelWidth_ - rightReserved, 200.0f ),
        std::max( float( windowHeight_ ) - kRibbonHeight_ - bottomReserved, 200.0f ) );

    controllerRect_.size = ImVec2( float( controllerPixelSize_ ), float( controllerPixelSize_ ) );
    const float controllerX = controllerPixelXoffset_ < 0
        ? viewportRect_.pos.x + viewportRect_.size.x + float( controllerPixelXoffset_ ) - controllerRect_.size.x
        : viewportRect_.pos.x + float( controllerPixelXoffset_ );
    const float controllerY = controllerPixelYoffset_ < 0
        ? viewportRect_.pos.y + viewportRect_.size.y + float( controllerPixelYoffset_ ) - controllerRect_.size.y
        : viewportRect_.pos.y + float( controllerPixelYoffset_ );
    controllerRect_.pos = ImVec2( controllerX, controllerY );
}

void MineSceneApp::pollLoadingJob_()
{
    if ( !loadFuture_.valid() )
        return;

    if ( loadFuture_.wait_for( std::chrono::milliseconds( 0 ) ) != std::future_status::ready )
        return;

    auto result = loadFuture_.get();
    if ( loadProgress_ )
    {
        std::scoped_lock lock( loadProgress_->mutex );
        loadProgress_->active = false;
        loadProgress_->progress = 1.0f;
    }

    if ( result.loadedCount > 0 )
    {
        bool loadedPointCloud = false;
        for ( auto& object : result.objects )
        {
            loadedPointCloud = loadedPointCloud || object.kind == DataKind::PointCloud;
            rebaseSceneObject_( object );
            updatePointCloudRenderBudget_( object );
            if ( object.kind == DataKind::TexturedMesh && texturedMeshUploadMode_ == TexturedMeshUploadMode::Progressive )
                object.gpuUploadPending = true;
            else
                renderBackend_->uploadSceneObject( object );
            object.selected = false;
            objects_.push_back( std::move( object ) );
        }
        if ( loadedPointCloud )
        {
            pointColorMode_ = PointColorMode::SourceRgb;
            edlNeutralPointColor_ = false;
        }
        updateSceneOrigin_( false );
        camera_.fitToBounds( combinedBounds_() );
        invalidateViewProjectionCache_();
        refreshPointCloudRenderBudget_();
    }

    if ( result.canceled )
    {
        statusMessage_ = trc( "已取消加载。", "Loading canceled." );
    }
    else if ( !result.errorSummary.empty() )
    {
        statusMessage_ = result.errorSummary;
    }
    else if ( result.loadedCount > 0 )
    {
        statusMessage_ = language_ == UiLanguage::SimplifiedChinese
            ? "已加载 " + HumanCount( result.loadedCount ) + " 个数据项"
            : "Loaded " + HumanCount( result.loadedCount ) + " item(s)";
        if ( !result.warningSummary.empty() )
            statusMessage_ += "\n" + result.warningSummary;
    }

    loadProgress_.reset();
}

void MineSceneApp::processPendingTexturedMeshUploads_()
{
    if ( !renderBackend_ || texturedMeshUploadMode_ != TexturedMeshUploadMode::Progressive )
        return;

    std::size_t remainingUploads = std::max<std::size_t>( texturedMeshUploadsPerFrame_, 1u );
    for ( auto& object : objects_ )
    {
        if ( remainingUploads == 0 )
            break;
        if ( object.kind != DataKind::TexturedMesh || !object.gpuUploadPending )
            continue;

        const std::size_t before = object.renderedPointCount;
        renderBackend_->uploadSceneObject( object, remainingUploads );
        const std::size_t uploadedNow = object.renderedPointCount > before ? ( object.renderedPointCount - before ) : 0u;
        if ( uploadedNow >= remainingUploads )
            break;
        remainingUploads -= uploadedNow;

        if ( uploadedNow == 0 && object.gpuUploadPending )
            break;
    }
}

} // namespace ms
