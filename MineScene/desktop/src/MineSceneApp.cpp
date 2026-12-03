#include "ms/MineSceneApp.h"

#include "ms/DesktopSupport.h"
#include "ms/SceneLoaders.h"

#include <GLFW/glfw3.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <utility>
#include <vector>

namespace fs = std::filesystem;

namespace ms
{

namespace
{

fs::path NormalizePath( fs::path path )
{
    if ( path.empty() )
        return path;

    std::error_code ec;
    const fs::path absolute = path.is_absolute() ? path : fs::absolute( path, ec );
    if ( ec )
        return path.lexically_normal();

    const fs::path canonical = fs::weakly_canonical( absolute, ec );
    return ec ? absolute.lexically_normal() : canonical;
}

bool UpdateLoadingProgress( const std::shared_ptr<MineSceneApp::LoadingProgressState>& state, float progress, std::string detail = {} )
{
    if ( !state )
        return true;

    std::scoped_lock lock( state->mutex );
    state->progress = std::max( state->progress, std::clamp( progress, 0.0f, 1.0f ) );
    if ( !detail.empty() )
        state->detail = std::move( detail );
    return !state->cancelRequested;
}

void PredecodeSceneObjectTextures( SceneObject& object )
{
    if ( object.kind != DataKind::TexturedMesh )
        return;

    for ( auto& submesh : object.texturedSubmeshes )
    {
        if ( !submesh.decodedTexture.pixels.empty() || submesh.texturePath.empty() )
            continue;

        PngImage image;
        std::string error;
        if ( LoadImageRgba( submesh.texturePath, image, error ) )
            submesh.decodedTexture = std::move( image );
    }
}

} // namespace

bool MineSceneApp::allowDevelopmentResourceFallback_() const
{
    if ( executableDir_.empty() )
        return false;

    const fs::path projectRoot = NormalizePath( fs::path( kProjectRoot_ ) );
    const fs::path relative = NormalizePath( executableDir_ ).lexically_relative( projectRoot );
    if ( relative.empty() || *relative.begin() == ".." )
        return false;

    const std::string firstSegment = relative.begin()->string();
    return firstSegment.rfind( "build", 0 ) == 0;
}

void MineSceneApp::setExecutablePath_( const fs::path& executablePath )
{
    if ( executablePath.empty() )
        return;

    executablePath_ = NormalizePath( executablePath );
    executableDir_ = executablePath_.has_parent_path() ? executablePath_.parent_path() : fs::path{};
    resourceRoot_ = resolveResourceRoot_();
}

std::vector<fs::path> MineSceneApp::resourceRootCandidates_() const
{
    std::vector<fs::path> candidates;

    auto appendCandidate = [&]( fs::path candidate )
    {
        if ( candidate.empty() )
            return;

        candidate = NormalizePath( std::move( candidate ) );
        if ( std::find( candidates.begin(), candidates.end(), candidate ) == candidates.end() )
            candidates.push_back( std::move( candidate ) );
    };

    if ( !resourceRoot_.empty() )
        appendCandidate( resourceRoot_ );

    if ( !executableDir_.empty() )
    {
        appendCandidate( executableDir_ / "resource" );
        appendCandidate( executableDir_.parent_path() / "resource" );
        appendCandidate( executableDir_.parent_path() / "Resources" / "resource" );
        appendCandidate( executableDir_.parent_path() / "Resources" );
    }

    if ( allowDevelopmentResourceFallback_() )
    {
        appendCandidate( fs::path( kProjectRoot_ ) / "resource" );

        std::error_code ec;
        appendCandidate( fs::current_path( ec ) / "resource" );
    }
    return candidates;
}

fs::path MineSceneApp::resolveResourceRoot_() const
{
    const auto candidates = resourceRootCandidates_();
    for ( const auto& candidate : candidates )
    {
        if ( fs::exists( candidate / "textures" ) &&
             fs::exists( candidate / "icons" ) &&
             fs::exists( candidate / "independent_icons" ) )
            return candidate;
    }

    return !candidates.empty() ? candidates.front() : NormalizePath( fs::path( kProjectRoot_ ) / "resource" );
}

fs::path MineSceneApp::resourcePath_( const fs::path& relativePath ) const
{
    const fs::path primaryRoot = resolveResourceRoot_();
    const fs::path primaryPath = primaryRoot / relativePath;
    if ( fs::exists( primaryPath ) || !allowDevelopmentResourceFallback_() )
        return primaryPath;

    const auto candidates = resourceRootCandidates_();
    for ( const auto& candidate : candidates )
    {
        if ( candidate == primaryRoot )
            continue;

        const fs::path path = candidate / relativePath;
        if ( fs::exists( path ) )
            return path;
    }

    return primaryPath;
}

void MineSceneApp::rebaseSceneObject_( SceneObject& object )
{
    if ( !object.localBounds.valid && !object.bounds.valid )
        return;

    const glm::dvec3 objectCenter = object.sourceCenterD;
    if ( !sceneOriginInitialized_ )
    {
        sceneOrigin_ = objectCenter;
        sceneOriginInitialized_ = true;
    }

    object.renderTranslation = glm::vec3( objectCenter - sceneOrigin_ );
    const Bounds& localBounds = object.localBounds.valid ? object.localBounds : object.bounds;
    object.bounds = localBounds;
    object.bounds.min += object.renderTranslation;
    object.bounds.max += object.renderTranslation;
}

void MineSceneApp::updateSceneOrigin_( bool preserveCamera )
{
    if ( objects_.empty() )
        return;

    glm::dvec3 minD( std::numeric_limits<double>::max() );
    glm::dvec3 maxD( std::numeric_limits<double>::lowest() );
    bool hasVisibleBounds = false;

    for ( const auto& object : objects_ )
    {
        if ( !object.visible )
            continue;

        const Bounds& localBounds = object.localBounds.valid ? object.localBounds : object.bounds;
        if ( !localBounds.valid )
            continue;

        minD = glm::min( minD, object.sourceCenterD + glm::dvec3( localBounds.min ) );
        maxD = glm::max( maxD, object.sourceCenterD + glm::dvec3( localBounds.max ) );
        hasVisibleBounds = true;
    }

    if ( !hasVisibleBounds )
        return;

    const glm::dvec3 newOrigin = ( minD + maxD ) * 0.5;
    if ( !sceneOriginInitialized_ )
    {
        sceneOrigin_ = newOrigin;
        sceneOriginInitialized_ = true;
    }

    const glm::dvec3 oldOrigin = sceneOrigin_;
    const glm::dvec3 originDeltaD = oldOrigin - newOrigin;
    const double shiftDistance2 = glm::dot( originDeltaD, originDeltaD );
    if ( shiftDistance2 <= 1e-8 )
        return;

    sceneOrigin_ = newOrigin;
    for ( auto& object : objects_ )
        rebaseSceneObject_( object );

    if ( preserveCamera )
    {
        camera_.translate( glm::vec3( originDeltaD ) );
        invalidateViewProjectionCache_();
    }
}

void MineSceneApp::invalidateViewProjectionCache_()
{
    viewProjectionCacheValid_ = false;
}

void MineSceneApp::refreshViewProjectionCache_() const
{
    if ( viewProjectionCacheValid_ )
        return;

    const float aspect = viewportRect_.size.x / std::max( viewportRect_.size.y, 1.0f );
    cachedViewMatrix_ = camera_.viewMatrix();
    cachedProjectionMatrix_ = camera_.projectionMatrix( aspect );
    cachedViewProjectionMatrix_ = cachedProjectionMatrix_ * cachedViewMatrix_;
    viewProjectionCacheValid_ = true;
}

void MineSceneApp::openFiles_( const std::vector<fs::path>& paths )
{
    if ( isLoading_() )
    {
        statusMessage_ = trc( "已有装载任务正在进行，请稍候。", "A loading task is already running." );
        return;
    }
    if ( isVdbQueryRunning_() )
    {
        statusMessage_ = trc( "已有 VDB 查询正在进行，请稍候。", "A VDB query is already running." );
        return;
    }

    std::vector<fs::path> validPaths;
    validPaths.reserve( paths.size() );
    for ( const auto& path : paths )
    {
        if ( fs::exists( path ) && ( !fs::is_directory( path ) || IsTerraPlyDirectory( path ) ) )
            validPaths.push_back( path );
    }
    if ( validPaths.empty() )
        return;

    const UiLanguage languageSnapshot = language_;
    auto tr = [languageSnapshot]( const char* zh, const char* en )
    {
        return languageSnapshot == UiLanguage::SimplifiedChinese ? zh : en;
    };

    loadProgress_ = std::make_shared<LoadingProgressState>();
    {
        std::scoped_lock lock( loadProgress_->mutex );
        loadProgress_->active = true;
        loadProgress_->progress = 0.0f;
        loadProgress_->title = tr( "打开数据", "Open data" );
        loadProgress_->detail = tr( "正在准备加载任务...", "Preparing loading task..." );
    }

    statusMessage_ = tr( "正在后台加载数据...", "Loading data in background..." );
    const std::size_t pointBudget = maxRenderedPoints_;
    loadFuture_ = std::async( std::launch::async, [paths = std::move( validPaths ), state = loadProgress_, tr, pointBudget]() -> LoadJobResult
    {
        LoadJobResult result;
        result.objects.reserve( paths.size() );
        const float fileCount = std::max<float>( float( paths.size() ), 1.0f );

        for ( std::size_t i = 0; i < paths.size(); ++i )
        {
            const auto& path = paths[i];
            if ( !UpdateLoadingProgress( state, float( i ) / fileCount, std::string( tr( "正在加载: ", "Loading: " ) ) + path.filename().string() ) )
            {
                result.canceled = true;
                break;
            }

            std::string error;
            const std::string extension = ToLowerCopy( path.extension().string() );
            const auto subprogress = [i, fileCount, state]( float localProgress )
            {
                return UpdateLoadingProgress( state, ( float( i ) + std::clamp( localProgress, 0.0f, 1.0f ) ) / fileCount );
            };

            bool ok = false;
            std::vector<SceneObject> loadedObjects;
            if ( fs::is_directory( path ) && IsTerraPlyDirectory( path ) )
            {
                ok = LoadTerraPlyDirectory( path, loadedObjects, error, subprogress );
            }
            else if ( extension == ".obj" )
            {
                SceneObject object;
                ok = LoadObjFile( path, object, error, subprogress );
                if ( ok )
                    loadedObjects.push_back( std::move( object ) );
            }
            else if ( extension == ".las" || extension == ".laz" )
            {
                SceneObject object;
                ok = LoadLasFile( path, object, error, subprogress );
                if ( ok )
                    loadedObjects.push_back( std::move( object ) );
            }
            else if ( extension == ".ply" )
            {
                SceneObject object;
                ok = LoadPlyPointCloudFile( path, object, error, subprogress );
                if ( ok )
                    loadedObjects.push_back( std::move( object ) );
            }
            else if ( extension == ".pcd" )
            {
                SceneObject object;
                ok = LoadPcdPointCloudFile( path, object, error, subprogress );
                if ( ok )
                    loadedObjects.push_back( std::move( object ) );
            }
            else
                error = tr( "仅支持打开 .obj、.las、.laz、.ply、.pcd，以及 Terra PLY 目录", "Only .obj, .las, .laz, .ply, .pcd, and Terra PLY directories are supported" );

            if ( ok )
            {
                for ( auto& object : loadedObjects )
                {
                    if ( object.kind == DataKind::TexturedMesh )
                    {
                        UpdateLoadingProgress(
                            state,
                            float( i ) / fileCount,
                            std::string( tr( "正在解码纹理: ", "Decoding textures: " ) ) + object.name );
                        PredecodeSceneObjectTextures( object );
                    }

                    if ( object.kind == DataKind::PointCloud && object.rawPointCount > 0 )
                    {
                        object.renderDiscretization = std::max<std::size_t>(
                            1u,
                            ( object.rawPointCount + pointBudget - 1u ) / pointBudget );
                        if ( object.renderDiscretization > 1 )
                        {
                            if ( !result.warningSummary.empty() )
                                result.warningSummary += '\n';
                            result.warningSummary += std::string( tr( "点云 ", "Point cloud " ) ) + object.name +
                                tr( " 点数过多，当前采用抽样渲染以保证流畅显示。", " has many points; sampled rendering is enabled for smooth display." );
                        }
                    }

                    result.objects.push_back( std::move( object ) );
                    ++result.loadedCount;
                }
            }
            else if ( error == "Loading canceled" )
            {
                result.canceled = true;
                break;
            }
            else
            {
                if ( !result.errorSummary.empty() )
                    result.errorSummary += '\n';
                result.errorSummary += path.filename().string() + ": " + error;
            }
        }

        UpdateLoadingProgress( state, 1.0f, result.canceled ? tr( "已取消。", "Canceled." ) : tr( "正在整理结果...", "Finalizing results..." ) );
        return result;
    } );
}

Bounds MineSceneApp::combinedBounds_() const
{
    Bounds bounds;
    for ( const auto& object : objects_ )
        if ( object.visible )
            bounds.include( object.bounds );
    return bounds;
}

Bounds MineSceneApp::selectedBounds_() const
{
    Bounds bounds;
    for ( const auto& object : objects_ )
    {
        if ( object.visible && object.selected )
            bounds.include( object.bounds );
    }
    return bounds;
}

std::size_t MineSceneApp::selectedCount_() const
{
    std::size_t count = 0;
    for ( const auto& object : objects_ )
        count += object.selected ? 1u : 0u;
    return count;
}

void MineSceneApp::clearSelection_()
{
    for ( auto& object : objects_ )
        object.selected = false;
    lastLayerSelectionIndex_ = -1;
    viewOrbiting_ = false;
    orbitPivotVisible_ = false;
}

void MineSceneApp::resetView_()
{
    camera_ = OrbitCamera{};
    camera_.fitToBounds( combinedBounds_() );
    invalidateViewProjectionCache_();
    lastNavigationInputTime_ = window_ ? glfwGetTime() : -1.0;
    if ( renderBackend_ )
        refreshPointCloudRenderBudget_();
    boxSelecting_ = false;
    viewOrbiting_ = false;
    orbitPivotVisible_ = false;
    dragMoved_ = false;
    statusMessage_ = trc( "视图已复位", "View reset" );
}

void MineSceneApp::setViewPreset_( ViewPreset preset )
{
    const char* status = "";
    switch ( preset )
    {
    case ViewPreset::Front:
        camera_.lookAlong( { 0.0f, 0.0f, -1.0f }, { 0.0f, 1.0f, 0.0f } );
        status = trc( "已切换到前视图", "Front view" );
        break;
    case ViewPreset::Back:
        camera_.lookAlong( { 0.0f, 0.0f, 1.0f }, { 0.0f, 1.0f, 0.0f } );
        status = trc( "已切换到后视图", "Back view" );
        break;
    case ViewPreset::Left:
        camera_.lookAlong( { 1.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 1.0f } );
        status = trc( "已切换到左视图", "Left view" );
        break;
    case ViewPreset::Right:
        camera_.lookAlong( { -1.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, 1.0f } );
        status = trc( "已切换到右视图", "Right view" );
        break;
    case ViewPreset::Top:
        camera_.lookAlong( { 0.0f, -1.0f, 0.0f }, { 0.0f, 0.0f, 1.0f } );
        status = trc( "已切换到顶视图", "Top view" );
        break;
    case ViewPreset::Bottom:
        camera_.lookAlong( { 0.0f, 1.0f, 0.0f }, { 0.0f, 0.0f, -1.0f } );
        status = trc( "已切换到底视图", "Bottom view" );
        break;
    case ViewPreset::Isometric:
        camera_.lookAlong( { -1.0f, -1.0f, -1.0f }, { -1.0f, -1.0f, 2.0f } );
        status = trc( "已切换到等轴测视图 1", "Isometric view 1" );
        break;
    case ViewPreset::IsometricOpposite:
        camera_.lookAlong( { 1.0f, 1.0f, -1.0f }, { 1.0f, 1.0f, 2.0f } );
        status = trc( "已切换到等轴测视图 2", "Isometric view 2" );
        break;
    }

    invalidateViewProjectionCache_();
    lastNavigationInputTime_ = window_ ? glfwGetTime() : -1.0;
    if ( renderBackend_ )
        refreshPointCloudRenderBudget_();
    viewOrbiting_ = false;
    orbitPivotVisible_ = false;
    statusMessage_ = status;
}

ViewRect MineSceneApp::controllerWidgetRect_() const
{
    if ( !cornerViewCubeEnabled_ )
        return {};

    ViewRect rect;
    const float padX = std::max( controllerRect_.size.x * 0.10f, 24.0f );
    const float padTop = std::max( controllerRect_.size.y * 0.12f, 28.0f );
    const float padRight = std::max( controllerRect_.size.x * 0.08f, 20.0f );
    const float padBottom = std::max( controllerRect_.size.y * 0.03f, 8.0f );
    rect.pos = ImVec2( controllerRect_.pos.x - padX, controllerRect_.pos.y - padTop );
    rect.size = ImVec2( controllerRect_.size.x + padX + padRight, controllerRect_.size.y + padTop + padBottom );
    return rect;
}

int MineSceneApp::controllerArrowHit_( const ImVec2& mousePos ) const
{
    if ( !cornerViewCubeEnabled_ )
        return -1;

    const glm::mat4 arrowModel = glm::scale( glm::mat4( 1.0f ), glm::vec3( kControllerContentScale_ ) );
    const glm::mat4 view = glm::lookAt( glm::vec3( 0.0f, 0.0f, 4.0f ), glm::vec3( 0.0f ), glm::vec3( 0.0f, 1.0f, 0.0f ) );
    const glm::mat4 projection = glm::ortho(
        kControllerProjLeft_,
        kControllerProjRight_,
        kControllerProjBottom_,
        kControllerProjTop_,
        0.1f,
        10.0f );
    auto projectPoint = [&]( const glm::vec3& localPoint ) -> ImVec2
    {
        const glm::vec4 clip = projection * view * arrowModel * glm::vec4( localPoint, 1.0f );
        const glm::vec3 ndc = glm::vec3( clip ) / std::max( clip.w, 1e-6f );
        return ImVec2(
            controllerRect_.pos.x + ( ndc.x * 0.5f + 0.5f ) * controllerRect_.size.x,
            controllerRect_.pos.y + ( -ndc.y * 0.5f + 0.5f ) * controllerRect_.size.y );
    };
    const float arrowZ = -2.0f * kControllerArrowSizeLocal_;
    const ImVec2 centers[2]{
        projectPoint( glm::vec3( 1.1f, 0.1f, arrowZ ) ),
        projectPoint( glm::vec3( 1.1f, 0.0f, arrowZ ) )
    };
    const float hitRadius = controllerRect_.size.x * 0.14f;

    for ( int i = 0; i < 2; ++i )
    {
        const float dx = mousePos.x - centers[i].x;
        const float dy = mousePos.y - centers[i].y;
        if ( std::sqrt( dx * dx + dy * dy ) <= hitRadius )
            return i;
    }
    return -1;
}

int RunMineSceneDesktop( int argc, char** argv )
{
    MineSceneApp app;
    if ( argc > 0 && argv && argv[0] )
        app.setExecutablePath_( argv[0] );
    return app.run();
}

} // namespace ms
