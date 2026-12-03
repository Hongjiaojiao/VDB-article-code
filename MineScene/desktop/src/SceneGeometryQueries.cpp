#include "ms/DesktopSupport.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numeric>
#include <stack>
#include <utility>

namespace ms
{

namespace
{

Bounds MakeTranslatedBounds_( const Bounds& bounds, const glm::vec3& translation )
{
    if ( !bounds.valid )
        return bounds;
    Bounds translated = bounds;
    translated.min += translation;
    translated.max += translation;
    return translated;
}

Bounds TriangleBounds_( const SceneObject& object, uint32_t triangleIndex )
{
    Bounds bounds;
    const std::size_t base = std::size_t( triangleIndex ) * 3u;
    if ( base + 2u >= object.indices.size() )
        return bounds;
    bounds.include( object.vertices[object.indices[base + 0u]].position );
    bounds.include( object.vertices[object.indices[base + 1u]].position );
    bounds.include( object.vertices[object.indices[base + 2u]].position );
    return bounds;
}

glm::vec3 TriangleCentroid_( const SceneObject& object, uint32_t triangleIndex )
{
    const std::size_t base = std::size_t( triangleIndex ) * 3u;
    return (
        object.vertices[object.indices[base + 0u]].position +
        object.vertices[object.indices[base + 1u]].position +
        object.vertices[object.indices[base + 2u]].position ) / 3.0f;
}

Bounds TriangleBounds_( const TexturedSubmesh& submesh, uint32_t triangleIndex )
{
    Bounds bounds;
    const std::size_t base = std::size_t( triangleIndex ) * 3u;
    if ( base + 2u >= submesh.mesh.indices.size() )
        return bounds;
    bounds.include( submesh.mesh.vertices[submesh.mesh.indices[base + 0u]].position );
    bounds.include( submesh.mesh.vertices[submesh.mesh.indices[base + 1u]].position );
    bounds.include( submesh.mesh.vertices[submesh.mesh.indices[base + 2u]].position );
    return bounds;
}

glm::vec3 TriangleCentroid_( const TexturedSubmesh& submesh, uint32_t triangleIndex )
{
    const std::size_t base = std::size_t( triangleIndex ) * 3u;
    return (
        submesh.mesh.vertices[submesh.mesh.indices[base + 0u]].position +
        submesh.mesh.vertices[submesh.mesh.indices[base + 1u]].position +
        submesh.mesh.vertices[submesh.mesh.indices[base + 2u]].position ) / 3.0f;
}

template<typename BoundsFn, typename CentroidFn>
void BuildTriangleBvh_( uint32_t triangleCount,
                        const BoundsFn& triangleBounds,
                        const CentroidFn& triangleCentroid,
                        std::vector<uint32_t>& triangleIds,
                        std::vector<MeshBvhNode>& nodes )
{
    triangleIds.clear();
    nodes.clear();

    if ( triangleCount == 0u )
        return;

    triangleIds.resize( triangleCount );
    std::iota( triangleIds.begin(), triangleIds.end(), 0u );

    struct TriangleBuildInfo
    {
        Bounds bounds;
        glm::vec3 centroid{ 0.0f };
    };

    std::vector<TriangleBuildInfo> infos( triangleCount );
    for ( uint32_t tri = 0; tri < triangleCount; ++tri )
    {
        infos[tri].bounds = triangleBounds( tri );
        infos[tri].centroid = triangleCentroid( tri );
    }

    nodes.reserve( std::size_t( triangleCount ) * 2u );

    auto buildNode = [&]( auto&& self, uint32_t begin, uint32_t end ) -> uint32_t
    {
        const uint32_t nodeIndex = uint32_t( nodes.size() );
        nodes.emplace_back();
        auto& node = nodes.back();

        Bounds nodeBounds;
        Bounds centroidBounds;
        for ( uint32_t i = begin; i < end; ++i )
        {
            const auto triId = triangleIds[i];
            nodeBounds.include( infos[triId].bounds );
            centroidBounds.include( infos[triId].centroid );
        }
        node.bounds = nodeBounds;

        constexpr uint32_t kLeafTriangleCount = 8u;
        const uint32_t count = end - begin;
        if ( count <= kLeafTriangleCount )
        {
            node.first = begin;
            node.count = count;
            return nodeIndex;
        }

        const glm::vec3 centroidSize = centroidBounds.size();
        int splitAxis = 0;
        if ( centroidSize.y > centroidSize.x && centroidSize.y >= centroidSize.z )
            splitAxis = 1;
        else if ( centroidSize.z > centroidSize.x && centroidSize.z >= centroidSize.y )
            splitAxis = 2;

        const uint32_t mid = begin + count / 2u;
        std::nth_element(
            triangleIds.begin() + begin,
            triangleIds.begin() + mid,
            triangleIds.begin() + end,
            [&]( uint32_t lhs, uint32_t rhs )
            {
                return infos[lhs].centroid[splitAxis] < infos[rhs].centroid[splitAxis];
            } );

        node.first = self( self, begin, mid );
        node.second = self( self, mid, end );
        node.count = 0;
        return nodeIndex;
    };

    buildNode( buildNode, 0u, triangleCount );
}

bool ProjectToScreen_( const glm::mat4& viewProj, const ViewRect& viewport, const glm::vec3& worldPoint, ImVec2& screenPoint )
{
    const glm::vec4 clip = viewProj * glm::vec4( worldPoint, 1.0f );
    if ( clip.w <= 1e-6f )
        return false;

    const glm::vec3 ndc = glm::vec3( clip ) / clip.w;
    screenPoint.x = viewport.pos.x + ( ndc.x * 0.5f + 0.5f ) * viewport.size.x;
    screenPoint.y = viewport.pos.y + ( -ndc.y * 0.5f + 0.5f ) * viewport.size.y;
    return true;
}

bool ProjectBoundsToScreenRect_( const Bounds& bounds, const glm::vec3& translation, const glm::mat4& viewProj, const ViewRect& viewport, ImVec2& screenMin, ImVec2& screenMax )
{
    if ( !bounds.valid )
        return false;

    bool hasProjectedPoint = false;
    screenMin = ImVec2( std::numeric_limits<float>::max(), std::numeric_limits<float>::max() );
    screenMax = ImVec2( std::numeric_limits<float>::lowest(), std::numeric_limits<float>::lowest() );

    for ( const glm::vec3& corner : bounds.corners() )
    {
        ImVec2 screenPoint;
        if ( !ProjectToScreen_( viewProj, viewport, corner + translation, screenPoint ) )
            continue;
        hasProjectedPoint = true;
        screenMin.x = std::min( screenMin.x, screenPoint.x );
        screenMin.y = std::min( screenMin.y, screenPoint.y );
        screenMax.x = std::max( screenMax.x, screenPoint.x );
        screenMax.y = std::max( screenMax.y, screenPoint.y );
    }

    return hasProjectedPoint;
}

bool ScreenRectsOverlap_( const ImVec2& aMin, const ImVec2& aMax, const ImVec2& bMin, const ImVec2& bMax )
{
    return aMax.x >= bMin.x && aMin.x <= bMax.x && aMax.y >= bMin.y && aMin.y <= bMax.y;
}

float Cross2_( const ImVec2& a, const ImVec2& b, const ImVec2& c )
{
    return ( b.x - a.x ) * ( c.y - a.y ) - ( b.y - a.y ) * ( c.x - a.x );
}

bool PointInRect_( const ImVec2& p, const ImVec2& rectMin, const ImVec2& rectMax )
{
    return p.x >= rectMin.x && p.x <= rectMax.x && p.y >= rectMin.y && p.y <= rectMax.y;
}

bool PointInTriangle2_( const ImVec2& p, const std::array<ImVec2, 3>& tri )
{
    const float c0 = Cross2_( tri[0], tri[1], p );
    const float c1 = Cross2_( tri[1], tri[2], p );
    const float c2 = Cross2_( tri[2], tri[0], p );
    const bool hasNeg = c0 < 0.0f || c1 < 0.0f || c2 < 0.0f;
    const bool hasPos = c0 > 0.0f || c1 > 0.0f || c2 > 0.0f;
    return !( hasNeg && hasPos );
}

bool OnSegment2_( const ImVec2& a, const ImVec2& b, const ImVec2& p )
{
    constexpr float kEps = 1e-4f;
    return p.x >= std::min( a.x, b.x ) - kEps && p.x <= std::max( a.x, b.x ) + kEps &&
        p.y >= std::min( a.y, b.y ) - kEps && p.y <= std::max( a.y, b.y ) + kEps;
}

bool SegmentsIntersect2_( const ImVec2& a0, const ImVec2& a1, const ImVec2& b0, const ImVec2& b1 )
{
    const float d0 = Cross2_( a0, a1, b0 );
    const float d1 = Cross2_( a0, a1, b1 );
    const float d2 = Cross2_( b0, b1, a0 );
    const float d3 = Cross2_( b0, b1, a1 );

    if ( ( d0 > 0.0f ) != ( d1 > 0.0f ) && ( d2 > 0.0f ) != ( d3 > 0.0f ) )
        return true;

    constexpr float kEps = 1e-4f;
    if ( std::abs( d0 ) <= kEps && OnSegment2_( a0, a1, b0 ) )
        return true;
    if ( std::abs( d1 ) <= kEps && OnSegment2_( a0, a1, b1 ) )
        return true;
    if ( std::abs( d2 ) <= kEps && OnSegment2_( b0, b1, a0 ) )
        return true;
    if ( std::abs( d3 ) <= kEps && OnSegment2_( b0, b1, a1 ) )
        return true;
    return false;
}

bool TriangleIntersectsScreenRect_( const std::array<ImVec2, 3>& tri, const ImVec2& rectMin, const ImVec2& rectMax )
{
    ImVec2 triMin( std::numeric_limits<float>::max(), std::numeric_limits<float>::max() );
    ImVec2 triMax( std::numeric_limits<float>::lowest(), std::numeric_limits<float>::lowest() );
    for ( const ImVec2& p : tri )
    {
        triMin.x = std::min( triMin.x, p.x );
        triMin.y = std::min( triMin.y, p.y );
        triMax.x = std::max( triMax.x, p.x );
        triMax.y = std::max( triMax.y, p.y );
        if ( PointInRect_( p, rectMin, rectMax ) )
            return true;
    }

    if ( !ScreenRectsOverlap_( triMin, triMax, rectMin, rectMax ) )
        return false;

    const std::array<ImVec2, 4> rectCorners{
        rectMin,
        ImVec2( rectMax.x, rectMin.y ),
        rectMax,
        ImVec2( rectMin.x, rectMax.y )
    };
    for ( const ImVec2& corner : rectCorners )
    {
        if ( PointInTriangle2_( corner, tri ) )
            return true;
    }

    const std::array<std::pair<ImVec2, ImVec2>, 3> triEdges{
        std::pair{ tri[0], tri[1] },
        { tri[1], tri[2] },
        { tri[2], tri[0] }
    };
    const std::array<std::pair<ImVec2, ImVec2>, 4> rectEdges{
        std::pair{ rectCorners[0], rectCorners[1] },
        { rectCorners[1], rectCorners[2] },
        { rectCorners[2], rectCorners[3] },
        { rectCorners[3], rectCorners[0] }
    };
    for ( const auto& triEdge : triEdges )
    {
        for ( const auto& rectEdge : rectEdges )
        {
            if ( SegmentsIntersect2_( triEdge.first, triEdge.second, rectEdge.first, rectEdge.second ) )
                return true;
        }
    }

    return false;
}

} // namespace

bool IntersectRayAabb( const Ray& ray, const Bounds& bounds, float& tNear )
{
    if ( !bounds.valid )
        return false;

    float tMin = 0.0f;
    float tMax = std::numeric_limits<float>::max();

    for ( int axis = 0; axis < 3; ++axis )
    {
        const float origin = ray.origin[axis];
        const float dir = ray.dir[axis];
        if ( std::abs( dir ) < 1e-8f )
        {
            if ( origin < bounds.min[axis] || origin > bounds.max[axis] )
                return false;
            continue;
        }

        const float invDir = 1.0f / dir;
        float t1 = ( bounds.min[axis] - origin ) * invDir;
        float t2 = ( bounds.max[axis] - origin ) * invDir;
        if ( t1 > t2 )
            std::swap( t1, t2 );
        tMin = std::max( tMin, t1 );
        tMax = std::min( tMax, t2 );
        if ( tMin > tMax )
            return false;
    }

    tNear = tMin;
    return true;
}

bool IntersectRayTriangle( const Ray& ray, const glm::vec3& a, const glm::vec3& b, const glm::vec3& c, float& t )
{
    constexpr float kEps = 1e-6f;
    const glm::vec3 ab = b - a;
    const glm::vec3 ac = c - a;
    const glm::vec3 p = glm::cross( ray.dir, ac );
    const float det = glm::dot( ab, p );
    if ( std::abs( det ) < kEps )
        return false;

    const float invDet = 1.0f / det;
    const glm::vec3 s = ray.origin - a;
    const float u = glm::dot( s, p ) * invDet;
    if ( u < 0.0f || u > 1.0f )
        return false;

    const glm::vec3 q = glm::cross( s, ab );
    const float v = glm::dot( ray.dir, q ) * invDet;
    if ( v < 0.0f || u + v > 1.0f )
        return false;

    const float tempT = glm::dot( ac, q ) * invDet;
    if ( tempT <= kEps )
        return false;

    t = tempT;
    return true;
}

void BuildMeshAcceleration( SceneObject& object )
{
    object.meshBvhTriangles.clear();
    object.meshBvhNodes.clear();

    if ( object.kind != DataKind::Mesh || object.indices.size() < 3u || object.vertices.empty() )
        return;

    const uint32_t triangleCount = uint32_t( object.indices.size() / 3u );
    BuildTriangleBvh_(
        triangleCount,
        [&]( uint32_t triId ) { return TriangleBounds_( object, triId ); },
        [&]( uint32_t triId ) { return TriangleCentroid_( object, triId ); },
        object.meshBvhTriangles,
        object.meshBvhNodes );
}

void BuildTexturedMeshAcceleration( SceneObject& object )
{
    if ( object.kind != DataKind::TexturedMesh )
        return;

    for ( auto& submesh : object.texturedSubmeshes )
    {
        submesh.meshBvhTriangles.clear();
        submesh.meshBvhNodes.clear();

        if ( submesh.mesh.indices.size() < 3u || submesh.mesh.vertices.empty() )
            continue;

        const uint32_t triangleCount = uint32_t( submesh.mesh.indices.size() / 3u );
        BuildTriangleBvh_(
            triangleCount,
            [&]( uint32_t triId ) { return TriangleBounds_( submesh, triId ); },
            [&]( uint32_t triId ) { return TriangleCentroid_( submesh, triId ); },
            submesh.meshBvhTriangles,
            submesh.meshBvhNodes );
    }
}

bool PickMeshTriangle( const SceneObject& object, const Ray& ray, float& t, uint32_t* triangleIndex, glm::vec3* hitPoint )
{
    if ( object.kind != DataKind::Mesh || object.indices.size() < 3u || object.vertices.empty() )
        return false;

    float bestT = std::numeric_limits<float>::max();
    uint32_t bestTriangle = uint32_t( -1 );
    std::vector<uint32_t> stack;

    if ( !object.meshBvhNodes.empty() )
        stack.push_back( 0u );

    while ( !stack.empty() )
    {
        const MeshBvhNode& node = object.meshBvhNodes[stack.back()];
        stack.pop_back();

        float nodeT = 0.0f;
        const Bounds worldBounds = MakeTranslatedBounds_( node.bounds, object.renderTranslation );
        if ( !IntersectRayAabb( ray, worldBounds, nodeT ) || nodeT > bestT )
            continue;

        if ( node.leaf() )
        {
            for ( uint32_t i = 0; i < node.count; ++i )
            {
                const uint32_t triId = object.meshBvhTriangles[node.first + i];
                const std::size_t base = std::size_t( triId ) * 3u;
                const glm::vec3 a = object.vertices[object.indices[base + 0u]].position + object.renderTranslation;
                const glm::vec3 b = object.vertices[object.indices[base + 1u]].position + object.renderTranslation;
                const glm::vec3 c = object.vertices[object.indices[base + 2u]].position + object.renderTranslation;
                float triT = 0.0f;
                if ( IntersectRayTriangle( ray, a, b, c, triT ) && triT < bestT )
                {
                    bestT = triT;
                    bestTriangle = triId;
                }
            }
        }
        else
        {
            float leftT = 0.0f;
            float rightT = 0.0f;
            const bool leftHit = IntersectRayAabb( ray, MakeTranslatedBounds_( object.meshBvhNodes[node.first].bounds, object.renderTranslation ), leftT );
            const bool rightHit = IntersectRayAabb( ray, MakeTranslatedBounds_( object.meshBvhNodes[node.second].bounds, object.renderTranslation ), rightT );
            if ( leftHit && rightHit )
            {
                if ( leftT < rightT )
                {
                    stack.push_back( node.second );
                    stack.push_back( node.first );
                }
                else
                {
                    stack.push_back( node.first );
                    stack.push_back( node.second );
                }
            }
            else if ( leftHit )
            {
                stack.push_back( node.first );
            }
            else if ( rightHit )
            {
                stack.push_back( node.second );
            }
        }
    }

    if ( bestTriangle == uint32_t( -1 ) )
    {
        for ( std::size_t i = 0; i + 2u < object.indices.size(); i += 3u )
        {
            const glm::vec3 a = object.vertices[object.indices[i + 0u]].position + object.renderTranslation;
            const glm::vec3 b = object.vertices[object.indices[i + 1u]].position + object.renderTranslation;
            const glm::vec3 c = object.vertices[object.indices[i + 2u]].position + object.renderTranslation;
            float triT = 0.0f;
            if ( IntersectRayTriangle( ray, a, b, c, triT ) && triT < bestT )
            {
                bestT = triT;
                bestTriangle = uint32_t( i / 3u );
            }
        }
    }

    if ( bestTriangle == uint32_t( -1 ) )
        return false;

    t = bestT;
    if ( triangleIndex )
        *triangleIndex = bestTriangle;
    if ( hitPoint )
        *hitPoint = ray.origin + ray.dir * bestT;
    return true;
}

bool PickTexturedMeshTriangle( const SceneObject& object, const Ray& ray, float& t, glm::vec3* hitPoint )
{
    if ( object.kind != DataKind::TexturedMesh || object.texturedSubmeshes.empty() )
        return false;

    float bestT = std::numeric_limits<float>::max();
    bool found = false;
    for ( const auto& submesh : object.texturedSubmeshes )
    {
        float submeshT = 0.0f;
        const Bounds worldBounds = MakeTranslatedBounds_( submesh.bounds, object.renderTranslation );
        if ( !IntersectRayAabb( ray, worldBounds, submeshT ) || submeshT > bestT )
            continue;

        const auto& vertices = submesh.mesh.vertices;
        const auto& indices = submesh.mesh.indices;
        std::vector<uint32_t> stack;
        if ( !submesh.meshBvhNodes.empty() )
            stack.push_back( 0u );

        while ( !stack.empty() )
        {
            const MeshBvhNode& node = submesh.meshBvhNodes[stack.back()];
            stack.pop_back();

            float nodeT = 0.0f;
            const Bounds nodeBounds = MakeTranslatedBounds_( node.bounds, object.renderTranslation );
            if ( !IntersectRayAabb( ray, nodeBounds, nodeT ) || nodeT > bestT )
                continue;

            if ( node.leaf() )
            {
                for ( uint32_t i = 0; i < node.count; ++i )
                {
                    const uint32_t triId = submesh.meshBvhTriangles[node.first + i];
                    const std::size_t base = std::size_t( triId ) * 3u;
                    const glm::vec3 a = vertices[indices[base + 0u]].position + object.renderTranslation;
                    const glm::vec3 b = vertices[indices[base + 1u]].position + object.renderTranslation;
                    const glm::vec3 c = vertices[indices[base + 2u]].position + object.renderTranslation;
                    float triT = 0.0f;
                    if ( IntersectRayTriangle( ray, a, b, c, triT ) && triT < bestT )
                    {
                        bestT = triT;
                        found = true;
                    }
                }
            }
            else
            {
                float leftT = 0.0f;
                float rightT = 0.0f;
                const bool leftHit = IntersectRayAabb( ray, MakeTranslatedBounds_( submesh.meshBvhNodes[node.first].bounds, object.renderTranslation ), leftT );
                const bool rightHit = IntersectRayAabb( ray, MakeTranslatedBounds_( submesh.meshBvhNodes[node.second].bounds, object.renderTranslation ), rightT );
                if ( leftHit && rightHit )
                {
                    if ( leftT < rightT )
                    {
                        stack.push_back( node.second );
                        stack.push_back( node.first );
                    }
                    else
                    {
                        stack.push_back( node.first );
                        stack.push_back( node.second );
                    }
                }
                else if ( leftHit )
                {
                    stack.push_back( node.first );
                }
                else if ( rightHit )
                {
                    stack.push_back( node.second );
                }
            }
        }

        if ( !submesh.meshBvhNodes.empty() )
            continue;

        for ( std::size_t i = 0; i + 2u < indices.size(); i += 3u )
        {
            const glm::vec3 a = vertices[indices[i + 0u]].position + object.renderTranslation;
            const glm::vec3 b = vertices[indices[i + 1u]].position + object.renderTranslation;
            const glm::vec3 c = vertices[indices[i + 2u]].position + object.renderTranslation;
            float triT = 0.0f;
            if ( IntersectRayTriangle( ray, a, b, c, triT ) && triT < bestT )
            {
                bestT = triT;
                found = true;
            }
        }
    }

    if ( !found )
        return false;
    t = bestT;
    if ( hitPoint )
        *hitPoint = ray.origin + ray.dir * bestT;
    return true;
}

bool MeshIntersectsScreenRect( const SceneObject& object, const glm::mat4& viewProj, const ViewRect& viewport, const ImVec2& rectMin, const ImVec2& rectMax )
{
    if ( object.kind != DataKind::Mesh || object.indices.size() < 3u || object.vertices.empty() )
        return false;

    auto triangleInRect = [&]( uint32_t triId ) -> bool
    {
        const std::size_t base = std::size_t( triId ) * 3u;
        std::array<ImVec2, 3> tri{};
        for ( int corner = 0; corner < 3; ++corner )
        {
            const glm::vec3 worldPoint = object.vertices[object.indices[base + std::size_t( corner )]].position + object.renderTranslation;
            if ( !ProjectToScreen_( viewProj, viewport, worldPoint, tri[std::size_t( corner )] ) )
                return false;
        }
        return TriangleIntersectsScreenRect_( tri, rectMin, rectMax );
    };

    std::vector<uint32_t> stack;
    if ( !object.meshBvhNodes.empty() )
        stack.push_back( 0u );

    while ( !stack.empty() )
    {
        const MeshBvhNode& node = object.meshBvhNodes[stack.back()];
        stack.pop_back();

        ImVec2 nodeMin;
        ImVec2 nodeMax;
        const bool hasProjectedBounds = ProjectBoundsToScreenRect_( node.bounds, object.renderTranslation, viewProj, viewport, nodeMin, nodeMax );
        if ( hasProjectedBounds && !ScreenRectsOverlap_( nodeMin, nodeMax, rectMin, rectMax ) )
            continue;

        if ( node.leaf() )
        {
            for ( uint32_t i = 0; i < node.count; ++i )
            {
                if ( triangleInRect( object.meshBvhTriangles[node.first + i] ) )
                    return true;
            }
        }
        else
        {
            stack.push_back( node.first );
            stack.push_back( node.second );
        }
    }

    for ( std::size_t triId = 0; triId < object.indices.size() / 3u; ++triId )
    {
        if ( triangleInRect( uint32_t( triId ) ) )
            return true;
    }

    return false;
}

bool TexturedMeshIntersectsScreenRect( const SceneObject& object, const glm::mat4& viewProj, const ViewRect& viewport, const ImVec2& rectMin, const ImVec2& rectMax )
{
    if ( object.kind != DataKind::TexturedMesh || object.texturedSubmeshes.empty() )
        return false;

    for ( const auto& submesh : object.texturedSubmeshes )
    {
        ImVec2 submeshMin;
        ImVec2 submeshMax;
        const bool hasProjectedBounds = ProjectBoundsToScreenRect_( submesh.bounds, object.renderTranslation, viewProj, viewport, submeshMin, submeshMax );
        if ( hasProjectedBounds && !ScreenRectsOverlap_( submeshMin, submeshMax, rectMin, rectMax ) )
            continue;

        const auto& vertices = submesh.mesh.vertices;
        const auto& indices = submesh.mesh.indices;
        std::vector<uint32_t> stack;
        if ( !submesh.meshBvhNodes.empty() )
            stack.push_back( 0u );

        while ( !stack.empty() )
        {
            const MeshBvhNode& node = submesh.meshBvhNodes[stack.back()];
            stack.pop_back();

            ImVec2 nodeMin;
            ImVec2 nodeMax;
            const bool hasNodeBounds = ProjectBoundsToScreenRect_( node.bounds, object.renderTranslation, viewProj, viewport, nodeMin, nodeMax );
            if ( hasNodeBounds && !ScreenRectsOverlap_( nodeMin, nodeMax, rectMin, rectMax ) )
                continue;

            if ( node.leaf() )
            {
                for ( uint32_t i = 0; i < node.count; ++i )
                {
                    const uint32_t triId = submesh.meshBvhTriangles[node.first + i];
                    const std::size_t triBase = std::size_t( triId ) * 3u;
                    std::array<ImVec2, 3> tri{};
                    bool valid = true;
                    for ( int corner = 0; corner < 3; ++corner )
                    {
                        const glm::vec3 worldPoint = vertices[indices[triBase + std::size_t( corner )]].position + object.renderTranslation;
                        if ( !ProjectToScreen_( viewProj, viewport, worldPoint, tri[std::size_t( corner )] ) )
                        {
                            valid = false;
                            break;
                        }
                    }
                    if ( valid && TriangleIntersectsScreenRect_( tri, rectMin, rectMax ) )
                        return true;
                }
            }
            else
            {
                stack.push_back( node.first );
                stack.push_back( node.second );
            }
        }

        if ( !submesh.meshBvhNodes.empty() )
            continue;

        for ( std::size_t triBase = 0; triBase + 2u < indices.size(); triBase += 3u )
        {
            std::array<ImVec2, 3> tri{};
            bool valid = true;
            for ( int corner = 0; corner < 3; ++corner )
            {
                const glm::vec3 worldPoint = vertices[indices[triBase + std::size_t( corner )]].position + object.renderTranslation;
                if ( !ProjectToScreen_( viewProj, viewport, worldPoint, tri[std::size_t( corner )] ) )
                {
                    valid = false;
                    break;
                }
            }
            if ( valid && TriangleIntersectsScreenRect_( tri, rectMin, rectMax ) )
                return true;
        }
    }

    return false;
}

} // namespace ms
