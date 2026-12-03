#include "ms/MineSceneApp.h"

#include "ms/DesktopSupport.h"

#include <GLFW/glfw3.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace ms
{

namespace
{

constexpr double kPointBudgetRefreshIntervalSeconds = 0.08;
constexpr double kPointBudgetRefreshRelativeDelta = 0.12;
constexpr std::size_t kPointBudgetRefreshAbsoluteDelta = 75000u;

} // namespace

void MineSceneApp::updatePointCloudRenderBudget_( SceneObject& object ) const
{
    if ( object.kind != DataKind::PointCloud || object.rawPointCount == 0 )
        return;

    object.activePointChunks.clear();
    object.activePointCount = 0;
    const bool objectVisible = objectIntersectsView_( object );
    if ( !objectVisible )
    {
        object.renderDiscretization = std::max<std::size_t>( 1u, object.rawPointCount );
        return;
    }

    if ( object.pointChunks.empty() )
    {
        object.activePointChunks.push_back( 0 );
        object.activePointCount = object.rawPointCount;
    }
    else if ( pointCloudInteractiveBudgetActive_ ||
              ( smoothPointCloudTransitions_ &&
                ( pointCloudRecoveryBudgetActive_ || pointCloudSettleBudgetActive_ ) ) )
    {
        object.activePointChunks.reserve( object.pointChunks.size() );
        for ( std::size_t chunkIndex = 0; chunkIndex < object.pointChunks.size(); ++chunkIndex )
            object.activePointChunks.push_back( chunkIndex );
        object.activePointCount = object.rawPointCount;
    }
    else
    {
        for ( std::size_t chunkIndex = 0; chunkIndex < object.pointChunks.size(); ++chunkIndex )
        {
            Bounds worldBounds = object.pointChunks[chunkIndex].bounds;
            const glm::vec3 expand = glm::max( object.pointChunks[chunkIndex].bounds.size() * 0.06f, glm::vec3( 0.05f ) );
            worldBounds.min -= expand;
            worldBounds.max += expand;
            worldBounds.min += object.renderTranslation;
            worldBounds.max += object.renderTranslation;
            if ( boundsIntersectsView_( worldBounds ) )
            {
                object.activePointChunks.push_back( chunkIndex );
                object.activePointCount += object.pointChunks[chunkIndex].size();
            }
        }

        if ( object.activePointChunks.empty() && objectVisible )
        {
            std::vector<std::pair<float, std::size_t>> chunkDistances;
            chunkDistances.reserve( object.pointChunks.size() );
            const glm::vec3 focus = camera_.target();
            for ( std::size_t chunkIndex = 0; chunkIndex < object.pointChunks.size(); ++chunkIndex )
            {
                const glm::vec3 center = object.pointChunks[chunkIndex].bounds.center() + object.renderTranslation;
                const glm::vec3 delta = center - focus;
                chunkDistances.emplace_back( glm::dot( delta, delta ), chunkIndex );
            }
            std::sort( chunkDistances.begin(), chunkDistances.end(), []( const auto& a, const auto& b )
            {
                return a.first < b.first;
            } );

            const std::size_t fallbackChunkCount = std::min<std::size_t>( 2u, chunkDistances.size() );
            for ( std::size_t i = 0; i < fallbackChunkCount; ++i )
            {
                object.activePointChunks.push_back( chunkDistances[i].second );
                object.activePointCount += object.pointChunks[chunkDistances[i].second].size();
            }
        }
    }

    const std::size_t budget = std::max<std::size_t>( currentPointRenderBudget_(), 1u );
    object.renderDiscretization = std::max<std::size_t>(
        1u,
        ( std::max<std::size_t>( object.activePointCount, 1u ) + budget - 1u ) / budget );
}

void MineSceneApp::handleObjectVisibilityChanged_()
{
    boxSelecting_ = false;
    viewOrbiting_ = false;
    orbitPivotVisible_ = false;
    invalidateViewProjectionCache_();
    if ( renderBackend_ )
        refreshPointCloudRenderBudget_();
}

void MineSceneApp::setObjectVisible_( std::size_t objectIndex, bool visible )
{
    if ( objectIndex >= objects_.size() || objects_[objectIndex].visible == visible )
        return;

    objects_[objectIndex].visible = visible;
    handleObjectVisibilityChanged_();
}

void MineSceneApp::setAllObjectsVisible_( bool visible )
{
    bool changed = false;
    for ( auto& object : objects_ )
    {
        if ( object.visible == visible )
            continue;
        object.visible = visible;
        changed = true;
    }

    if ( changed )
        handleObjectVisibilityChanged_();
}

void MineSceneApp::setOnlyObjectVisible_( std::size_t objectIndex )
{
    if ( objectIndex >= objects_.size() )
        return;

    bool changed = false;
    for ( std::size_t i = 0; i < objects_.size(); ++i )
    {
        const bool shouldBeVisible = i == objectIndex;
        if ( objects_[i].visible == shouldBeVisible )
            continue;
        objects_[i].visible = shouldBeVisible;
        changed = true;
    }

    if ( changed )
        handleObjectVisibilityChanged_();
}

void MineSceneApp::refreshPointCloudRenderBudget_()
{
    const std::size_t appliedBudget = currentPointRenderBudget_();
    std::vector<std::size_t> pointCloudIndices;
    std::vector<std::size_t> visiblePointCloudIndices;
    pointCloudIndices.reserve( objects_.size() );
    visiblePointCloudIndices.reserve( objects_.size() );
    std::size_t totalRawPoints = 0;
    for ( std::size_t i = 0; i < objects_.size(); ++i )
    {
        if ( objects_[i].kind != DataKind::PointCloud || objects_[i].rawPointCount == 0 )
            continue;
        updatePointCloudRenderBudget_( objects_[i] );
        pointCloudIndices.push_back( i );
        if ( objectIntersectsView_( objects_[i] ) )
            visiblePointCloudIndices.push_back( i );
        totalRawPoints += std::max<std::size_t>( objects_[i].activePointCount, 1u );
    }

    if ( pointCloudIndices.empty() )
    {
        appliedPointRenderBudget_ = appliedBudget;
        lastPointBudgetRefreshTime_ = window_ ? glfwGetTime() : 0.0;
        return;
    }

    const auto& activePointCloudIndices = visiblePointCloudIndices.empty() ? pointCloudIndices : visiblePointCloudIndices;
    std::vector<bool> activePointCloudMask( objects_.size(), false );
    for ( const std::size_t index : activePointCloudIndices )
        activePointCloudMask[index] = true;

    const std::size_t totalBudget = std::max<std::size_t>( currentPointRenderBudget_(), 1u );
    if ( totalRawPoints <= totalBudget )
    {
        for ( const std::size_t index : pointCloudIndices )
        {
            auto& object = objects_[index];
            object.renderDiscretization = 1;
            renderBackend_->uploadSceneObject( object );
        }
        warmPointChunkGpuCache_();
        trimPointChunkGpuCache_();
        appliedPointRenderBudget_ = appliedBudget;
        lastPointBudgetRefreshTime_ = window_ ? glfwGetTime() : 0.0;
        return;
    }

    std::vector<float> weights( activePointCloudIndices.size(), 1.0f );
    float totalWeight = 0.0f;
    for ( std::size_t i = 0; i < activePointCloudIndices.size(); ++i )
    {
        weights[i] = std::max( pointCloudViewWeight_( objects_[activePointCloudIndices[i]] ), 0.05f );
        totalWeight += weights[i];
    }
    totalWeight = std::max( totalWeight, 1e-5f );

    const std::size_t cloudCount = activePointCloudIndices.size();
    const std::size_t basePerCloud = std::max<std::size_t>(
        1u,
        std::min<std::size_t>( kMinRenderedPointsPerCloud_, totalBudget / cloudCount ) );

    std::vector<std::size_t> targetPoints( activePointCloudIndices.size(), 1u );
    std::size_t baseAssigned = 0;
    for ( std::size_t i = 0; i < activePointCloudIndices.size(); ++i )
    {
        const auto& object = objects_[activePointCloudIndices[i]];
        const std::size_t cappedPointCount = std::max<std::size_t>( object.activePointCount, 1u );
        targetPoints[i] = std::min<std::size_t>( cappedPointCount, basePerCloud );
        baseAssigned += targetPoints[i];
    }

    const std::size_t remainingBudget = totalBudget > baseAssigned ? ( totalBudget - baseAssigned ) : 0u;
    for ( std::size_t i = 0; i < activePointCloudIndices.size(); ++i )
    {
        auto& object = objects_[activePointCloudIndices[i]];
        const std::size_t cappedPointCount = std::max<std::size_t>( object.activePointCount, 1u );
        if ( remainingBudget > 0 && cappedPointCount > targetPoints[i] )
        {
            const std::size_t remainingCapacity = cappedPointCount - targetPoints[i];
            const std::size_t extra = std::min<std::size_t>(
                remainingCapacity,
                std::size_t( std::llround( double( remainingBudget ) * double( weights[i] / totalWeight ) ) ) );
            targetPoints[i] += extra;
        }
    }

    for ( const std::size_t index : pointCloudIndices )
    {
        auto& object = objects_[index];
        if ( activePointCloudMask[index] )
            continue;
        object.activePointChunks.clear();
        object.activePointCount = 0;
        object.renderDiscretization = std::max<std::size_t>( 1u, object.rawPointCount );
        renderBackend_->uploadSceneObject( object );
    }

    for ( std::size_t i = 0; i < activePointCloudIndices.size(); ++i )
    {
        auto& object = objects_[activePointCloudIndices[i]];
        updatePointCloudRenderBudget_( object );
        const std::size_t target = std::max<std::size_t>( targetPoints[i], 1u );
        object.renderDiscretization = std::max<std::size_t>(
            1u,
            ( std::max<std::size_t>( object.activePointCount, 1u ) + target - 1u ) / target );
        renderBackend_->uploadSceneObject( object );
    }

    warmPointChunkGpuCache_();
    trimPointChunkGpuCache_();
    appliedPointRenderBudget_ = appliedBudget;
    lastPointBudgetRefreshTime_ = window_ ? glfwGetTime() : 0.0;
}

void MineSceneApp::warmPointChunkGpuCache_()
{
    constexpr std::size_t kPrefetchPerObjectLimit = 6;

    for ( auto& object : objects_ )
    {
        if ( object.kind != DataKind::PointCloud || object.pointChunks.empty() || !objectIntersectsView_( object ) )
            continue;

        const std::size_t stride = std::max<std::size_t>( object.renderDiscretization, 1u );
        if ( object.activePointChunks.empty() )
            continue;

        Bounds activeBounds;
        std::vector<bool> alreadyActive( object.pointChunks.size(), false );
        for ( const std::size_t chunkIndex : object.activePointChunks )
        {
            if ( chunkIndex < alreadyActive.size() )
            {
                alreadyActive[chunkIndex] = true;
                Bounds worldBounds = object.pointChunks[chunkIndex].bounds;
                worldBounds.min += object.renderTranslation;
                worldBounds.max += object.renderTranslation;
                activeBounds.include( worldBounds );
            }
        }

        struct PrefetchCandidate
        {
            float score{ 0.0f };
            std::size_t chunkIndex{ 0 };
        };

        std::vector<PrefetchCandidate> candidates;
        candidates.reserve( object.pointChunks.size() );
        const glm::vec3 focus = camera_.target();
        for ( std::size_t chunkIndex = 0; chunkIndex < object.pointChunks.size(); ++chunkIndex )
        {
            if ( alreadyActive[chunkIndex] )
                continue;

            Bounds worldBounds = object.pointChunks[chunkIndex].bounds;
            worldBounds.min += object.renderTranslation;
            worldBounds.max += object.renderTranslation;

            const glm::vec3 center = worldBounds.center();
            const glm::vec3 nearestToActive = glm::clamp( center, activeBounds.min, activeBounds.max );
            const glm::vec3 deltaToActive = center - nearestToActive;
            const glm::vec3 deltaToFocus = center - focus;
            const float score = glm::dot( deltaToActive, deltaToActive ) + glm::dot( deltaToFocus, deltaToFocus ) * 0.15f;
            candidates.push_back( PrefetchCandidate{ score, chunkIndex } );
        }

        std::sort( candidates.begin(), candidates.end(), []( const PrefetchCandidate& a, const PrefetchCandidate& b )
        {
            return a.score < b.score;
        } );

        const std::size_t prefetchCount = std::min<std::size_t>( kPrefetchPerObjectLimit, candidates.size() );
        for ( std::size_t i = 0; i < prefetchCount; ++i )
            renderBackend_->ensurePointChunkGpu( object, candidates[i].chunkIndex, stride );
    }
}

void MineSceneApp::trimPointChunkGpuCache_()
{
    struct EvictCandidate
    {
        std::size_t objectIndex{ 0 };
        std::size_t chunkIndex{ 0 };
        std::size_t bytes{ 0 };
        std::uint64_t tick{ 0 };
    };

    std::size_t totalBytes = 0;
    std::vector<EvictCandidate> candidates;
    for ( std::size_t objectIndex = 0; objectIndex < objects_.size(); ++objectIndex )
    {
        auto& object = objects_[objectIndex];
        if ( object.kind != DataKind::PointCloud || object.pointChunkGpus.empty() )
            continue;

        std::vector<bool> activeMask( object.pointChunkGpus.size(), false );
        for ( const std::size_t activeChunk : object.activePointChunks )
        {
            if ( activeChunk < activeMask.size() )
                activeMask[activeChunk] = true;
        }

        for ( std::size_t chunkIndex = 0; chunkIndex < object.pointChunkGpus.size(); ++chunkIndex )
        {
            const auto& chunkGpu = object.pointChunkGpus[chunkIndex];
            if ( !chunkGpu.gpu.vao || chunkGpu.gpuBytes == 0 )
                continue;
            totalBytes += chunkGpu.gpuBytes;
            if ( activeMask[chunkIndex] )
                continue;
            candidates.push_back( EvictCandidate{ objectIndex, chunkIndex, chunkGpu.gpuBytes, chunkGpu.lastTouchedTick } );
        }
    }

    if ( totalBytes <= pointChunkGpuCacheBudgetBytes_ )
        return;

    std::sort( candidates.begin(), candidates.end(), []( const EvictCandidate& a, const EvictCandidate& b )
    {
        return a.tick < b.tick;
    } );

    for ( const auto& candidate : candidates )
    {
        if ( totalBytes <= pointChunkGpuCacheBudgetBytes_ )
            break;

        auto& chunkGpu = objects_[candidate.objectIndex].pointChunkGpus[candidate.chunkIndex];
        if ( !chunkGpu.gpu.vao )
            continue;
        DeleteGpuMesh( chunkGpu.gpu );
        totalBytes = totalBytes > chunkGpu.gpuBytes ? ( totalBytes - chunkGpu.gpuBytes ) : 0u;
        chunkGpu.uploadedPointCount = 0;
        chunkGpu.gpuBytes = 0;
        chunkGpu.lastTouchedTick = 0;
    }
}

std::size_t MineSceneApp::currentPointRenderBudget_() const
{
    if ( !adaptivePointCloudLod_ )
        return maxRenderedPoints_;
    if ( !smoothPointCloudTransitions_ )
    {
        if ( pointCloudInteractiveBudgetActive_ )
        {
            return std::max<std::size_t>(
                100000u,
                std::size_t( double( maxRenderedPoints_ ) * double( kInteractivePointBudgetFactor_ ) ) );
        }
        return maxRenderedPoints_;
    }

    auto smooth01 = []( double t )
    {
        t = std::clamp( t, 0.0, 1.0 );
        return t * t * ( 3.0 - 2.0 * t );
    };

    double factor = 1.0;
    if ( lastNavigationInputTime_ >= 0.0 )
    {
        const double now = glfwGetTime();
        const double elapsed = std::max( 0.0, now - lastNavigationInputTime_ );
        if ( elapsed <= kInteractivePointBudgetHoldSeconds_ )
        {
            factor = kInteractivePointBudgetFactor_;
        }
        else if ( elapsed <= kRecoveryPointBudgetHoldSeconds_ )
        {
            const double span = std::max( kRecoveryPointBudgetHoldSeconds_ - kInteractivePointBudgetHoldSeconds_, 1e-5 );
            const double t = smooth01( ( elapsed - kInteractivePointBudgetHoldSeconds_ ) / span );
            factor = double( kInteractivePointBudgetFactor_ ) +
                ( double( kRecoveryPointBudgetFactor_ ) - double( kInteractivePointBudgetFactor_ ) ) * t;
        }
        else if ( elapsed <= kSettlePointBudgetHoldSeconds_ )
        {
            const double span = std::max( kSettlePointBudgetHoldSeconds_ - kRecoveryPointBudgetHoldSeconds_, 1e-5 );
            const double t = smooth01( ( elapsed - kRecoveryPointBudgetHoldSeconds_ ) / span );
            factor = double( kRecoveryPointBudgetFactor_ ) +
                ( double( kSettlePointBudgetFactor_ ) - double( kRecoveryPointBudgetFactor_ ) ) * t;
        }
    }

    const std::size_t minBudget = factor <= kInteractivePointBudgetFactor_
        ? 100000u
        : ( factor <= kRecoveryPointBudgetFactor_ ? 200000u : 300000u );
    return std::max<std::size_t>( minBudget, std::size_t( double( maxRenderedPoints_ ) * factor ) );
}

bool MineSceneApp::boundsIntersectsView_( const Bounds& bounds ) const
{
    if ( !bounds.valid || viewportRect_.size.x <= 1.0f || viewportRect_.size.y <= 1.0f )
        return false;

    refreshViewProjectionCache_();
    bool allBehind = true;
    bool outsideLeft = true;
    bool outsideRight = true;
    bool outsideBottom = true;
    bool outsideTop = true;
    bool outsideNear = true;
    bool outsideFar = true;

    for ( const glm::vec3& corner : bounds.corners() )
    {
        const glm::vec4 clip = cachedViewProjectionMatrix_ * glm::vec4( corner, 1.0f );
        allBehind = allBehind && clip.w <= 1e-5f;
        outsideLeft = outsideLeft && ( clip.x < -clip.w );
        outsideRight = outsideRight && ( clip.x > clip.w );
        outsideBottom = outsideBottom && ( clip.y < -clip.w );
        outsideTop = outsideTop && ( clip.y > clip.w );
        outsideNear = outsideNear && ( clip.z < -clip.w );
        outsideFar = outsideFar && ( clip.z > clip.w );
    }

    return !( allBehind || outsideLeft || outsideRight || outsideBottom || outsideTop || outsideNear || outsideFar );
}

bool MineSceneApp::boundsIntersectsView_( const Bounds& bounds, const glm::vec3& translation ) const
{
    if ( !bounds.valid )
        return false;

    Bounds translated = bounds;
    translated.min += translation;
    translated.max += translation;
    return boundsIntersectsView_( translated );
}

bool MineSceneApp::objectIntersectsView_( const SceneObject& object ) const
{
    return object.visible && boundsIntersectsView_( object.bounds );
}

float MineSceneApp::pointCloudViewWeight_( const SceneObject& object ) const
{
    if ( !objectIntersectsView_( object ) )
        return 0.0f;

    refreshViewProjectionCache_();
    const glm::vec4 viewCenter = cachedViewMatrix_ * glm::vec4( object.bounds.center(), 1.0f );
    const float depth = std::max( -viewCenter.z, 0.05f );

    bool anyFront = false;
    float minX = 1.0f;
    float minY = 1.0f;
    float maxX = -1.0f;
    float maxY = -1.0f;
    for ( const glm::vec3& corner : object.bounds.corners() )
    {
        const glm::vec4 clip = cachedViewProjectionMatrix_ * glm::vec4( corner, 1.0f );
        if ( clip.w <= 1e-5f )
            continue;

        anyFront = true;
        const glm::vec3 ndc = glm::vec3( clip ) / clip.w;
        minX = std::min( minX, std::clamp( ndc.x, -1.0f, 1.0f ) );
        minY = std::min( minY, std::clamp( ndc.y, -1.0f, 1.0f ) );
        maxX = std::max( maxX, std::clamp( ndc.x, -1.0f, 1.0f ) );
        maxY = std::max( maxY, std::clamp( ndc.y, -1.0f, 1.0f ) );
    }

    const float coverage = anyFront
        ? std::clamp( ( maxX - minX ) * ( maxY - minY ) * 0.25f, 0.0f, 1.0f )
        : 0.0f;
    const float distanceBoost = 1.0f / ( 0.5f + std::sqrt( depth ) );
    const float visibleBias = anyFront ? 1.0f : 0.15f;
    return visibleBias * ( 0.15f + coverage * 6.0f + distanceBoost * 0.7f );
}

void MineSceneApp::updateDynamicPointCloudLod_()
{
    if ( !adaptivePointCloudLod_ )
    {
        if ( pointCloudInteractiveBudgetActive_ || pointCloudRecoveryBudgetActive_ || pointCloudSettleBudgetActive_ )
        {
            pointCloudInteractiveBudgetActive_ = false;
            pointCloudRecoveryBudgetActive_ = false;
            pointCloudSettleBudgetActive_ = false;
            refreshPointCloudRenderBudget_();
        }
        return;
    }

    const double now = glfwGetTime();
    const bool shouldUseInteractiveBudget =
        lastNavigationInputTime_ >= 0.0 &&
        ( now - lastNavigationInputTime_ ) <= kInteractivePointBudgetHoldSeconds_;
    const bool shouldUseRecoveryBudget =
        smoothPointCloudTransitions_ &&
        !shouldUseInteractiveBudget &&
        lastNavigationInputTime_ >= 0.0 &&
        ( now - lastNavigationInputTime_ ) <= kRecoveryPointBudgetHoldSeconds_;
    const bool shouldUseSettleBudget =
        smoothPointCloudTransitions_ &&
        !shouldUseInteractiveBudget &&
        !shouldUseRecoveryBudget &&
        lastNavigationInputTime_ >= 0.0 &&
        ( now - lastNavigationInputTime_ ) <= kSettlePointBudgetHoldSeconds_;

    if ( shouldUseInteractiveBudget == pointCloudInteractiveBudgetActive_ &&
         shouldUseRecoveryBudget == pointCloudRecoveryBudgetActive_ &&
         shouldUseSettleBudget == pointCloudSettleBudgetActive_ )
    {
        if ( smoothPointCloudTransitions_ &&
             ( pointCloudRecoveryBudgetActive_ || pointCloudSettleBudgetActive_ ) )
        {
            const std::size_t targetBudget = currentPointRenderBudget_();
            const std::size_t appliedBudget = appliedPointRenderBudget_ > 0 ? appliedPointRenderBudget_ : targetBudget;
            const std::size_t delta = targetBudget > appliedBudget
                ? ( targetBudget - appliedBudget )
                : ( appliedBudget - targetBudget );
            const double relativeDelta = appliedBudget > 0
                ? double( delta ) / double( appliedBudget )
                : 0.0;
            const bool enoughTimePassed = lastPointBudgetRefreshTime_ < 0.0 ||
                ( now - lastPointBudgetRefreshTime_ ) >= kPointBudgetRefreshIntervalSeconds;
            if ( enoughTimePassed &&
                 ( delta >= kPointBudgetRefreshAbsoluteDelta ||
                   relativeDelta >= kPointBudgetRefreshRelativeDelta ) )
            {
                refreshPointCloudRenderBudget_();
            }
        }
        return;
    }

    pointCloudInteractiveBudgetActive_ = shouldUseInteractiveBudget;
    pointCloudRecoveryBudgetActive_ = shouldUseRecoveryBudget;
    pointCloudSettleBudgetActive_ = shouldUseSettleBudget;
    refreshPointCloudRenderBudget_();
}

} // namespace ms
