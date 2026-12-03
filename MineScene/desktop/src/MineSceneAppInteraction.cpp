#include "ms/MineSceneApp.h"

#include "ms/DesktopSupport.h"
#include "ms/ViewportController.h"

#include <imgui.h>

#include <glm/gtc/constants.hpp>
#include <glm/gtc/matrix_inverse.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtx/quaternion.hpp>

#include <algorithm>
#include <limits>
#include <optional>

namespace ms
{

void MineSceneApp::refreshControllerArrowMeshes_()
{
    const glm::vec2 arrowShifts[2]{
        glm::vec2( 1.1f, 0.1f ),
        glm::vec2( 1.1f, 0.0f )
    };
    const bool arrowDirs[2]{ true, false };
    const glm::vec4 baseFillColor = controllerCubeBaseColor_();
    const glm::vec4 hoverFillColor( 0.14f, 0.46f, 0.92f, 1.0f );
    const glm::vec4 hoverEdgeColor( 0.90f, 0.95f, 1.00f, 1.0f );
    const glm::vec4 defaultEdgeColor( 0.60f, 0.63f, 0.69f, 1.0f );

    for ( int i = 0; i < 2; ++i )
    {
        const bool hovered = controllerHoveredArrow_ == i;
        const glm::vec4 fillColor = hovered ? hoverFillColor : baseFillColor;
        const glm::vec4 edgeColor = hovered ? hoverEdgeColor : defaultEdgeColor;
        const auto arrowMesh = BuildControllerArrowMeshData( kControllerArrowSizeLocal_, arrowShifts[i], arrowDirs[i], fillColor );
        renderBackend_->uploadColoredMesh( arrowMesh, controllerArrowGpus_[i] );
        renderBackend_->uploadColoredMesh( BuildBoundaryEdgeMeshData( arrowMesh, edgeColor ), controllerArrowEdgeGpus_[i] );
    }
}

void MineSceneApp::handleViewportInteraction_()
{
    ImGuiIO& io = ImGui::GetIO();
    const ImVec2 mousePos = io.MousePos;
    const bool viewportHovered = viewportRect_.contains( mousePos );
    const bool overControllerWidget = cornerViewCubeEnabled_ && controllerWidgetRect_().contains( mousePos );
    const bool overController = cornerViewCubeEnabled_ && controllerRect_.contains( mousePos );

    if ( viewOrbiting_ && !ImGui::IsMouseDown( ImGuiMouseButton_Left ) )
    {
        viewOrbiting_ = false;
        orbitPivotVisibleUntil_ = glfwGetTime() + 0.55;
    }

    if ( cornerViewCubeEnabled_ )
    {
        updateControllerArrowHover_( mousePos );
        updateControllerHover_( mousePos, overController );
    }
    else
    {
        controllerHoveredArrow_ = -1;
        controllerHoveredRegion_ = -1;
    }

    if ( isLoading_() || openDialog_.openRequested || io.WantCaptureKeyboard )
        return;

    if ( viewportHovered && controllerHoveredArrow_ >= 0 && ImGui::IsMouseReleased( ImGuiMouseButton_Left ) )
    {
        lastNavigationInputTime_ = glfwGetTime();
        rotateViewByControllerArrow_( controllerHoveredArrow_ == 1 );
        return;
    }

    if ( viewportHovered && overController && ImGui::IsMouseReleased( ImGuiMouseButton_Left ) && controllerHoveredRegion_ >= 0 )
    {
        const auto& views = ControllerViews();
        const auto it = views.find( controllerHoveredRegion_ );
        if ( it != views.end() )
        {
            lastNavigationInputTime_ = glfwGetTime();
            camera_.lookAlong( it->second.dir, it->second.up );
            invalidateViewProjectionCache_();
        }
        return;
    }

    if ( viewportHovered && !overControllerWidget && ImGui::IsMouseReleased( ImGuiMouseButton_Right ) )
    {
        contextMenuRequested_ = true;
        contextMenuPos_ = mousePos;
    }

    if ( !viewportHovered || overControllerWidget || io.WantCaptureMouse )
        return;

    if ( io.MouseWheel != 0.0f )
    {
        lastNavigationInputTime_ = glfwGetTime();
        camera_.zoom( io.MouseWheel );
        invalidateViewProjectionCache_();
    }

    if ( ImGui::IsMouseDoubleClicked( ImGuiMouseButton_Middle ) )
    {
        resetView_();
        return;
    }

    if ( ImGui::IsMouseDragging( ImGuiMouseButton_Middle ) )
    {
        lastNavigationInputTime_ = glfwGetTime();
        camera_.pan( ImVec2( mousePos.x - io.MouseDelta.x, mousePos.y - io.MouseDelta.y ), mousePos, viewportRect_ );
        invalidateViewProjectionCache_();
        dragMoved_ = true;
        return;
    }

    if ( interactionMode_ == InteractionMode::View )
    {
        boxSelecting_ = false;

        if ( ImGui::IsMouseClicked( ImGuiMouseButton_Left ) )
        {
            activeOrbitPivot_ = resolveOrbitPivot_();
            orbitPivotVisible_ = true;
            viewOrbiting_ = true;
            const ImVec2 pivotScreen(
                viewportRect_.pos.x + viewportRect_.size.x * 0.5f,
                viewportRect_.pos.y + viewportRect_.size.y * 0.5f );
            camera_.setOrbitPivot( activeOrbitPivot_, pivotScreen, viewportRect_ );
            invalidateViewProjectionCache_();
            dragMoved_ = false;
        }

        if ( ImGui::IsMouseDragging( ImGuiMouseButton_Left ) )
        {
            lastNavigationInputTime_ = glfwGetTime();
            const ImVec2 prevPos( mousePos.x - io.MouseDelta.x, mousePos.y - io.MouseDelta.y );
            camera_.orbit( prevPos, mousePos, viewportRect_ );
            invalidateViewProjectionCache_();
            dragMoved_ = true;
        }

        return;
    }

    if ( ImGui::IsMouseClicked( ImGuiMouseButton_Left ) )
    {
        dragMoved_ = false;
        clickStart_ = mousePos;
        selectionStart_ = mousePos;
        selectionEnd_ = mousePos;
    }

    if ( ImGui::IsMouseDragging( ImGuiMouseButton_Left ) )
    {
        if ( !boxSelecting_ )
        {
            ImVec2 dragStart( mousePos.x - io.MouseDelta.x, mousePos.y - io.MouseDelta.y );
            dragStart.x = std::clamp( dragStart.x, viewportRect_.pos.x, viewportRect_.pos.x + viewportRect_.size.x );
            dragStart.y = std::clamp( dragStart.y, viewportRect_.pos.y, viewportRect_.pos.y + viewportRect_.size.y );
            clickStart_ = dragStart;
            selectionStart_ = dragStart;
        }
        boxSelecting_ = true;
        selectionEnd_ = mousePos;
        dragMoved_ = true;
        return;
    }

    if ( boxSelecting_ && ImGui::IsMouseReleased( ImGuiMouseButton_Left ) )
    {
        performBoxSelection_();
        boxSelecting_ = false;
        return;
    }

    if ( ImGui::IsMouseReleased( ImGuiMouseButton_Left ) && !dragMoved_ )
        pickObjectAt_( mousePos, io.KeyCtrl );
}

void MineSceneApp::updateControllerHover_( const ImVec2& mousePos, bool overController )
{
    const int previous = controllerHoveredRegion_;
    controllerHoveredRegion_ = -1;
    if ( overController && controllerHoveredArrow_ < 0 )
    {
        const glm::mat4 model = glm::scale( glm::mat4_cast( glm::conjugate( camera_.orientation() ) ), glm::vec3( 0.82f ) );
        const glm::mat4 view = glm::lookAt( glm::vec3( 0.0f, 0.0f, 3.0f ), glm::vec3( 0.0f ), glm::vec3( 0.0f, 1.0f, 0.0f ) );
        const glm::mat4 projection = glm::perspective( glm::radians( 30.0f ), 1.0f, 0.1f, 10.0f );

        const float ndcX = ( ( mousePos.x - controllerRect_.pos.x ) / controllerRect_.size.x ) * 2.0f - 1.0f;
        const float ndcY = 1.0f - ( ( mousePos.y - controllerRect_.pos.y ) / controllerRect_.size.y ) * 2.0f;
        const glm::mat4 inv = glm::inverse( projection * view );
        const glm::vec4 nearPoint = inv * glm::vec4( ndcX, ndcY, -1.0f, 1.0f );
        const glm::vec4 farPoint = inv * glm::vec4( ndcX, ndcY, 1.0f, 1.0f );
        const Ray ray{
            glm::vec3( nearPoint ) / nearPoint.w,
            glm::normalize( glm::vec3( farPoint ) / farPoint.w - glm::vec3( nearPoint ) / nearPoint.w )
        };

        float bestT = std::numeric_limits<float>::max();
        for ( std::size_t i = 0; i < controllerMesh_.triangles.size(); ++i )
        {
            const auto& tri = controllerMesh_.triangles[i];
            const glm::vec3 a = glm::vec3( model * glm::vec4( controllerMesh_.points[tri.x], 1.0f ) );
            const glm::vec3 b = glm::vec3( model * glm::vec4( controllerMesh_.points[tri.y], 1.0f ) );
            const glm::vec3 c = glm::vec3( model * glm::vec4( controllerMesh_.points[tri.z], 1.0f ) );
            float t = 0.0f;
            if ( IntersectRayTriangle( ray, a, b, c, t ) && t < bestT )
            {
                bestT = t;
                controllerHoveredRegion_ = controllerMesh_.faceRegionIds[i];
            }
        }
    }

    if ( previous != controllerHoveredRegion_ )
        UploadControllerMesh( controllerMesh_, ControllerTextureSlotsForHover( controllerMesh_, controllerHoveredRegion_ ), controllerGpu_ );
}

void MineSceneApp::updateControllerArrowHover_( const ImVec2& mousePos )
{
    const int previous = controllerHoveredArrow_;
    controllerHoveredArrow_ = controllerArrowHit_( mousePos );
    if ( previous == controllerHoveredArrow_ )
        return;
    refreshControllerArrowMeshes_();
}

std::optional<ImVec2> MineSceneApp::projectToViewport_( const glm::vec3& worldPoint ) const
{
    refreshViewProjectionCache_();
    const glm::vec4 clip = cachedViewProjectionMatrix_ * glm::vec4( worldPoint, 1.0f );
    if ( clip.w <= 0.0f )
        return std::nullopt;

    const glm::vec3 ndc = glm::vec3( clip ) / clip.w;
    return ImVec2(
        viewportRect_.pos.x + ( ndc.x * 0.5f + 0.5f ) * viewportRect_.size.x,
        viewportRect_.pos.y + ( -ndc.y * 0.5f + 0.5f ) * viewportRect_.size.y );
}

std::optional<int> MineSceneApp::pickObjectIndexAt_( const ImVec2& mousePos, glm::vec3* hitPoint, bool allowBoundsFallback ) const
{
    const Ray ray = camera_.screenRay( mousePos, viewportRect_ );
    refreshViewProjectionCache_();
    constexpr float kPickRadiusExtra = 6.0f;
    const float pointPickRadius = std::max( std::clamp( pointCloudPointSize_, 1.0f, 12.0f ) + kPickRadiusExtra, 8.0f );
    const float pointPickRadiusSq = pointPickRadius * pointPickRadius;

    int bestIndex = -1;
    float bestT = std::numeric_limits<float>::max();
    float bestScreenDistance2 = std::numeric_limits<float>::max();
    glm::vec3 bestPoint = combinedBounds_().valid ? combinedBounds_().center() : camera_.target();

    int fallbackIndex = -1;
    float fallbackT = std::numeric_limits<float>::max();
    glm::vec3 fallbackPoint = bestPoint;

    for ( int objectIndex = 0; objectIndex < int( objects_.size() ); ++objectIndex )
    {
        const auto& object = objects_[std::size_t( objectIndex )];
        if ( !object.visible || !object.bounds.valid )
            continue;

        float boxT = 0.0f;
        const bool boxHit = IntersectRayAabb( ray, object.bounds, boxT );
        if ( boxHit && boxT < fallbackT )
        {
            fallbackT = boxT;
            fallbackIndex = objectIndex;
            fallbackPoint = ray.origin + ray.dir * boxT;
        }

        if ( object.kind == DataKind::Mesh && !object.indices.empty() )
        {
            if ( !boxHit )
                continue;
            float triT = 0.0f;
            glm::vec3 triPoint{};
            if ( PickMeshTriangle( object, ray, triT, nullptr, &triPoint ) && triT < bestT )
            {
                bestIndex = objectIndex;
                bestT = triT;
                bestPoint = triPoint;
                bestScreenDistance2 = 0.0f;
            }
        }
        else if ( object.kind == DataKind::TexturedMesh && !object.texturedSubmeshes.empty() )
        {
            if ( !boxHit )
                continue;
            float triT = 0.0f;
            glm::vec3 triPoint{};
            if ( PickTexturedMeshTriangle( object, ray, triT, &triPoint ) && triT < bestT )
            {
                bestIndex = objectIndex;
                bestT = triT;
                bestPoint = triPoint;
                bestScreenDistance2 = 0.0f;
            }
        }
        else if ( object.kind == DataKind::PointCloud && !object.pointPositions.empty() )
        {
            bool couldProjectBounds = false;
            ImVec2 boundsMin( std::numeric_limits<float>::max(), std::numeric_limits<float>::max() );
            ImVec2 boundsMax( std::numeric_limits<float>::lowest(), std::numeric_limits<float>::lowest() );
            for ( const auto& corner : object.bounds.corners() )
            {
                const auto projectedCorner = projectToViewport_( corner );
                if ( !projectedCorner.has_value() )
                    continue;
                couldProjectBounds = true;
                boundsMin.x = std::min( boundsMin.x, projectedCorner->x );
                boundsMin.y = std::min( boundsMin.y, projectedCorner->y );
                boundsMax.x = std::max( boundsMax.x, projectedCorner->x );
                boundsMax.y = std::max( boundsMax.y, projectedCorner->y );
            }

            if ( couldProjectBounds )
            {
                if ( mousePos.x < boundsMin.x - pointPickRadius || mousePos.x > boundsMax.x + pointPickRadius ||
                    mousePos.y < boundsMin.y - pointPickRadius || mousePos.y > boundsMax.y + pointPickRadius )
                {
                    continue;
                }
            }
            else if ( !boxHit )
            {
                continue;
            }

            const std::size_t sourcePointCount = object.activePointCount > 0 ? object.activePointCount : object.pointPositions.size();
            const std::size_t stride = std::max<std::size_t>( 1u, sourcePointCount / 600000u );
            if ( !object.activePointChunks.empty() && !object.pointChunks.empty() )
            {
                for ( const std::size_t chunkIndex : object.activePointChunks )
                {
                    if ( chunkIndex >= object.pointChunks.size() )
                        continue;
                    const auto& chunk = object.pointChunks[chunkIndex];
                    for ( std::size_t i = chunk.begin; i < chunk.end; i += stride )
                    {
                        const glm::vec3 worldPos = object.pointPositions[i] + object.renderTranslation;
                        const glm::vec4 clip = cachedViewProjectionMatrix_ * glm::vec4( worldPos, 1.0f );
                        if ( clip.w <= 0.0f )
                            continue;
                        const glm::vec3 ndc = glm::vec3( clip ) / clip.w;
                        const ImVec2 screenPos(
                            viewportRect_.pos.x + ( ndc.x * 0.5f + 0.5f ) * viewportRect_.size.x,
                            viewportRect_.pos.y + ( -ndc.y * 0.5f + 0.5f ) * viewportRect_.size.y );
                        const float dx = screenPos.x - mousePos.x;
                        const float dy = screenPos.y - mousePos.y;
                        const float distance2 = dx * dx + dy * dy;
                        if ( distance2 > pointPickRadiusSq )
                            continue;

                        const float pointT = glm::dot( worldPos - ray.origin, ray.dir );
                        if ( pointT <= 0.0f )
                            continue;

                        if ( pointT < bestT || ( std::abs( pointT - bestT ) < 1e-4f && distance2 < bestScreenDistance2 ) )
                        {
                            bestIndex = objectIndex;
                            bestT = pointT;
                            bestScreenDistance2 = distance2;
                            bestPoint = worldPos;
                        }
                    }
                }
            }
            else
            {
                for ( std::size_t i = 0; i < object.pointPositions.size(); i += stride )
                {
                    const glm::vec3 worldPos = object.pointPositions[i] + object.renderTranslation;
                    const glm::vec4 clip = cachedViewProjectionMatrix_ * glm::vec4( worldPos, 1.0f );
                    if ( clip.w <= 0.0f )
                        continue;
                    const glm::vec3 ndc = glm::vec3( clip ) / clip.w;
                    const ImVec2 screenPos(
                        viewportRect_.pos.x + ( ndc.x * 0.5f + 0.5f ) * viewportRect_.size.x,
                        viewportRect_.pos.y + ( -ndc.y * 0.5f + 0.5f ) * viewportRect_.size.y );
                    const float dx = screenPos.x - mousePos.x;
                    const float dy = screenPos.y - mousePos.y;
                    const float distance2 = dx * dx + dy * dy;
                    if ( distance2 > pointPickRadiusSq )
                        continue;

                    const float pointT = glm::dot( worldPos - ray.origin, ray.dir );
                    if ( pointT <= 0.0f )
                        continue;

                    if ( pointT < bestT || ( std::abs( pointT - bestT ) < 1e-4f && distance2 < bestScreenDistance2 ) )
                    {
                        bestIndex = objectIndex;
                        bestT = pointT;
                        bestScreenDistance2 = distance2;
                        bestPoint = worldPos;
                    }
                }
            }
        }
    }

    if ( bestIndex >= 0 )
    {
        if ( hitPoint )
            *hitPoint = bestPoint;
        return bestIndex;
    }

    if ( allowBoundsFallback && fallbackIndex >= 0 )
    {
        if ( hitPoint )
            *hitPoint = fallbackPoint;
        return fallbackIndex;
    }

    return std::nullopt;
}

glm::vec3 MineSceneApp::resolveOrbitPivot_() const
{
    const ImVec2 viewportCenter(
        viewportRect_.pos.x + viewportRect_.size.x * 0.5f,
        viewportRect_.pos.y + viewportRect_.size.y * 0.5f );
    glm::vec3 surfacePoint{};
    if ( pickObjectIndexAt_( viewportCenter, &surfacePoint, false ).has_value() )
    {
        // Keep the pivot exactly on the center ray while retaining the picked surface depth.
        const Ray centerRay = camera_.screenRay( viewportCenter, viewportRect_ );
        const float depth = glm::dot( surfacePoint - centerRay.origin, centerRay.dir );
        if ( std::isfinite( depth ) && depth > 0.0f )
            return centerRay.origin + centerRay.dir * depth;
    }

    return camera_.target();
}

void MineSceneApp::pickObjectAt_( const ImVec2& mousePos, bool toggleSelection )
{
    const auto pickedIndex = pickObjectIndexAt_( mousePos, nullptr, false );
    if ( !pickedIndex.has_value() )
    {
        if ( !toggleSelection )
            clearSelection_();
        return;
    }

    if ( !toggleSelection )
        clearSelection_();

    objects_[std::size_t( *pickedIndex )].selected = toggleSelection ? !objects_[std::size_t( *pickedIndex )].selected : true;
    statusMessage_ = std::string( trc( "已点选数据项: ", "Picked item: " ) ) + objects_[std::size_t( *pickedIndex )].name;
}

void MineSceneApp::performBoxSelection_()
{
    ImVec2 minP( std::min( selectionStart_.x, selectionEnd_.x ), std::min( selectionStart_.y, selectionEnd_.y ) );
    ImVec2 maxP( std::max( selectionStart_.x, selectionEnd_.x ), std::max( selectionStart_.y, selectionEnd_.y ) );

    if ( maxP.x - minP.x < 2.0f || maxP.y - minP.y < 2.0f )
        return;

    clearSelection_();
    refreshViewProjectionCache_();

    auto project = [&]( const glm::vec3& p ) -> std::optional<ImVec2>
    {
        const glm::vec4 clip = cachedViewProjectionMatrix_ * glm::vec4( p, 1.0f );
        if ( clip.w <= 0.0f )
            return std::nullopt;
        const glm::vec3 ndc = glm::vec3( clip ) / clip.w;
        ImVec2 screen;
        screen.x = viewportRect_.pos.x + ( ndc.x * 0.5f + 0.5f ) * viewportRect_.size.x;
        screen.y = viewportRect_.pos.y + ( -ndc.y * 0.5f + 0.5f ) * viewportRect_.size.y;
        return screen;
    };

    std::size_t selectedCount = 0;
    for ( auto& object : objects_ )
    {
        if ( !object.visible || !object.bounds.valid )
            continue;

        bool overlaps = false;
        if ( object.kind == DataKind::Mesh && !object.indices.empty() )
        {
            overlaps = MeshIntersectsScreenRect( object, cachedViewProjectionMatrix_, viewportRect_, minP, maxP );
        }
        else if ( object.kind == DataKind::TexturedMesh && !object.texturedSubmeshes.empty() )
        {
            overlaps = TexturedMeshIntersectsScreenRect( object, cachedViewProjectionMatrix_, viewportRect_, minP, maxP );
        }
        else
        {
            bool hasProjectedCorner = false;
            ImVec2 objMin( std::numeric_limits<float>::max(), std::numeric_limits<float>::max() );
            ImVec2 objMax( std::numeric_limits<float>::lowest(), std::numeric_limits<float>::lowest() );
            for ( const auto& corner : object.bounds.corners() )
            {
                const auto projected = project( corner );
                if ( !projected.has_value() )
                    continue;
                hasProjectedCorner = true;
                objMin.x = std::min( objMin.x, projected->x );
                objMin.y = std::min( objMin.y, projected->y );
                objMax.x = std::max( objMax.x, projected->x );
                objMax.y = std::max( objMax.y, projected->y );
            }

            overlaps = hasProjectedCorner &&
                objMax.x >= minP.x && objMin.x <= maxP.x &&
                objMax.y >= minP.y && objMin.y <= maxP.y;
        }
        object.selected = overlaps;
        if ( overlaps )
            ++selectedCount;
    }

    statusMessage_ = language_ == UiLanguage::SimplifiedChinese
        ? "框选完成，选中 " + HumanCount( selectedCount ) + " 个数据项"
        : "Box selection finished, " + HumanCount( selectedCount ) + " item(s) selected";
}

void MineSceneApp::rotateViewByControllerArrow_( bool clockwise )
{
    camera_.roll( clockwise ? -glm::half_pi<float>() : glm::half_pi<float>() );
    invalidateViewProjectionCache_();
    statusMessage_ = clockwise
        ? trc( "控制器顺时针旋转视图", "Rotated view clockwise" )
        : trc( "控制器逆时针旋转视图", "Rotated view counterclockwise" );
}

} // namespace ms
