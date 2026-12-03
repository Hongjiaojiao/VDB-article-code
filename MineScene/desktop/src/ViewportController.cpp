#include "ms/ViewportController.h"

#include <glm/gtc/constants.hpp>

#include <algorithm>
#include <array>
#include <limits>
#include <map>
#include <numeric>

namespace ms
{

namespace
{

float SignedArea2D_( const std::vector<glm::vec2>& contour )
{
    float area = 0.0f;
    for ( std::size_t i = 0; i < contour.size(); ++i )
    {
        const glm::vec2& a = contour[i];
        const glm::vec2& b = contour[( i + 1 ) % contour.size()];
        area += a.x * b.y - b.x * a.y;
    }
    return 0.5f * area;
}

float Cross2D_( const glm::vec2& a, const glm::vec2& b, const glm::vec2& c )
{
    const glm::vec2 ab = b - a;
    const glm::vec2 ac = c - a;
    return ab.x * ac.y - ab.y * ac.x;
}

bool PointInTriangle2D_( const glm::vec2& p, const glm::vec2& a, const glm::vec2& b, const glm::vec2& c )
{
    constexpr float kEps = 1e-6f;
    const float c0 = Cross2D_( a, b, p );
    const float c1 = Cross2D_( b, c, p );
    const float c2 = Cross2D_( c, a, p );
    const bool hasNeg = c0 < -kEps || c1 < -kEps || c2 < -kEps;
    const bool hasPos = c0 > kEps || c1 > kEps || c2 > kEps;
    return !( hasNeg && hasPos );
}

std::vector<uint32_t> TriangulateSimplePolygon_( const std::vector<glm::vec2>& contour )
{
    std::vector<uint32_t> result;
    if ( contour.size() < 3 )
        return result;

    std::vector<uint32_t> ids( contour.size() );
    std::iota( ids.begin(), ids.end(), uint32_t( 0 ) );
    if ( SignedArea2D_( contour ) < 0.0f )
        std::reverse( ids.begin(), ids.end() );

    int guard = int( contour.size() * contour.size() );
    while ( ids.size() > 3 && guard-- > 0 )
    {
        bool earFound = false;
        for ( std::size_t i = 0; i < ids.size(); ++i )
        {
            const uint32_t prev = ids[( i + ids.size() - 1 ) % ids.size()];
            const uint32_t curr = ids[i];
            const uint32_t next = ids[( i + 1 ) % ids.size()];
            const glm::vec2& a = contour[prev];
            const glm::vec2& b = contour[curr];
            const glm::vec2& c = contour[next];

            if ( Cross2D_( a, b, c ) <= 1e-6f )
                continue;

            bool containsOtherPoint = false;
            for ( uint32_t id : ids )
            {
                if ( id == prev || id == curr || id == next )
                    continue;
                if ( PointInTriangle2D_( contour[id], a, b, c ) )
                {
                    containsOtherPoint = true;
                    break;
                }
            }
            if ( containsOtherPoint )
                continue;

            result.push_back( prev );
            result.push_back( curr );
            result.push_back( next );
            ids.erase( ids.begin() + std::ptrdiff_t( i ) );
            earFound = true;
            break;
        }
        if ( !earFound )
            break;
    }

    if ( ids.size() == 3 )
    {
        result.push_back( ids[0] );
        result.push_back( ids[1] );
        result.push_back( ids[2] );
    }
    return result;
}

std::vector<glm::vec2> BuildControllerArrowContour_( float size, const glm::vec2& shift, bool ccw )
{
    constexpr int kAngleSteps = 10;
    std::vector<glm::vec2> contour( 2 * kAngleSteps + 3 );

    const float r1 = 1.2f * size;
    const float r2 = 1.4f * size;
    const float r3 = 0.9f * size;
    const glm::vec2 center = shift - glm::vec2( r1, 0.0f );
    const float angleStep = glm::pi<float>() * 0.25f / float( kAngleSteps - 1 );

    float currentAngle = 0.0f;
    for ( int i = 0; i < kAngleSteps; ++i )
    {
        currentAngle = float( i ) * angleStep;
        contour[std::size_t( i )] = center + glm::vec2( r1 * std::cos( currentAngle ), r1 * std::sin( currentAngle ) );
    }
    contour[std::size_t( kAngleSteps )] = center + glm::vec2( r2 * std::cos( currentAngle ), r2 * std::sin( currentAngle ) );
    const float arrowR = ( r1 + r3 + 0.15f * size ) * 0.5f;
    const float arrowAng = glm::pi<float>() / 2.5f;
    contour[std::size_t( kAngleSteps + 1 )] = center + glm::vec2( arrowR * std::cos( arrowAng ), arrowR * std::sin( arrowAng ) );
    contour[std::size_t( kAngleSteps + 2 )] = center + glm::vec2( ( r3 - r2 + r1 ) * std::cos( currentAngle ), ( r3 - r2 + r1 ) * std::sin( currentAngle ) );
    for ( int i = 0; i < kAngleSteps; ++i )
    {
        currentAngle = float( kAngleSteps - i - 1 ) * angleStep;
        contour[std::size_t( kAngleSteps + 3 + i )] = center + glm::vec2( r3 * std::cos( currentAngle ), r3 * std::sin( currentAngle ) );
    }

    if ( !ccw )
    {
        for ( auto& p : contour )
            p.y = 2.0f * shift.y - p.y;
    }
    return contour;
}

} // namespace

ControllerMeshData BuildControllerMeshData()
{
    ControllerMeshData out;
    const float size = 0.8f;
    const float cornerRatio = 0.2f;

    out.points.resize( 4 * 6 + 2 * 12 * 2 + 8 * 3 );
    out.triangles.resize( 2 * 6 + 4 * 12 + 6 * 8 );

    for ( int i = 0; i < 6; ++i )
    {
        int axis = i / 2;
        float sign = ( i % 2 ) * 2.0f - 1.0f;

        int ax2 = ( axis + 1 ) % 3;
        int ax3 = ( axis + 2 ) % 3;
        if ( sign > 0.0f )
            std::swap( ax2, ax3 );

        for ( int j = 0; j < 4; ++j )
        {
            glm::vec3 p( 0.0f );
            p[axis] = sign * 0.5f * size;
            p[ax2] = ( ( j / 2 ) * 2.0f - 1.0f ) * ( 0.5f - cornerRatio ) * size;
            p[ax3] = ( ( j % 2 ) * 2.0f - 1.0f ) * ( 0.5f - cornerRatio ) * size;
            out.points[std::size_t( i * 4 + j )] = p;
        }

        out.triangles[std::size_t( i * 2 + 0 )] = glm::uvec3( i * 4 + 0, i * 4 + 1, i * 4 + 3 );
        out.triangles[std::size_t( i * 2 + 1 )] = glm::uvec3( i * 4 + 0, i * 4 + 3, i * 4 + 2 );
    }

    const int vOffset = 4 * 6;
    const int fOffset = 2 * 6;
    for ( int i = 0; i < 12; ++i )
    {
        int baseSide = i / 4;
        int baseSide2 = ( baseSide + 1 ) % 3;
        int signsId = i % 4;
        int signsId1 = signsId / 2;
        int signsId2 = signsId % 2;
        float sign = signsId1 * 2.0f - 1.0f;
        float sign2 = signsId2 * 2.0f - 1.0f;

        for ( int k = 0; k < 2; ++k )
        {
            for ( int j = 0; j < 2; ++j )
            {
                glm::vec3 p( 0.0f );
                p[baseSide] = sign * 0.5f * size;
                p[baseSide2] = sign2 * 0.5f * size;
                p[( baseSide2 + 1 ) % 3] = ( ( j % 2 ) * 2.0f - 1.0f ) * ( 0.5f - cornerRatio ) * size;
                out.points[std::size_t( vOffset + i * 4 + k * 2 + j )] = p;
            }
        }

        for ( int j = 0; j < 2; ++j )
        {
            const int faceBaseSide = j == 0 ? baseSide : baseSide2;
            const int faceSign = j == 0 ? signsId1 : signsId2;
            const int otherSign = j == 0 ? signsId2 : signsId1;

            const unsigned baseVert = unsigned( faceBaseSide * 8 + faceSign * 4 );
            unsigned v0 = 0;
            unsigned v1 = 0;
            bool inversed = false;
            if ( j == 0 )
            {
                inversed = faceSign != otherSign;
                v0 = baseVert + unsigned( ( 3 * otherSign + 2 * faceSign ) % 4 );
                v1 = baseVert + unsigned( 1 + otherSign + ( inversed ? -1 : 1 ) * faceSign );
            }
            else
            {
                inversed = faceSign == otherSign;
                v0 = baseVert + unsigned( ( inversed ? -1 : 1 ) * faceSign + 3 * otherSign );
                v1 = baseVert + unsigned( ( 2 + 2 * faceSign + 3 * otherSign ) % 4 );
            }

            if ( j != 0 )
                std::swap( v0, v1 );

            const unsigned edgeVert0 = unsigned( vOffset + i * 4 + j * 2 );
            const unsigned edgeVert1 = edgeVert0 + 1;
            out.triangles[std::size_t( fOffset + i * 4 + j * 2 + 0 )] = glm::uvec3( edgeVert0, v1, v0 );
            out.triangles[std::size_t( fOffset + i * 4 + j * 2 + 1 )] = glm::uvec3( edgeVert0, inversed ? v0 : edgeVert1, inversed ? edgeVert1 : v1 );
        }
    }

    const int vOffset2 = 12 * 2 * 2;
    const int fOffset2 = 12 * 4;
    for ( int i = 0; i < 8; ++i )
    {
        std::array<int, 3> sign{};
        for ( int j = 0; j < 3; ++j )
            sign[std::size_t( j )] = ( i & ( 1 << j ) ) ? 1 : 0;

        const unsigned centerV = unsigned( vOffset + vOffset2 + i * 3 );
        for ( int k = 0; k < 3; ++k )
        {
            glm::vec3 p( 0.0f );
            for ( int j = 0; j < 3; ++j )
                p[j] = ( sign[std::size_t( j )] * 2.0f - 1.0f ) * 0.5f * size;
            out.points[std::size_t( centerV + unsigned( k ) )] = p;
        }

        std::array<unsigned, 9> ringVerts{};
        for ( int j = 0; j < 9; ++j )
        {
            const int mainAxis = j / 3;
            const int nextAxis = ( mainAxis + 1 ) % 3;
            const int otherAxis = ( mainAxis + 2 ) % 3;
            if ( j % 3 == 0 )
            {
                ringVerts[std::size_t( j )] = unsigned( vOffset + 2 * ( otherAxis * 8 + sign[std::size_t( otherAxis )] * 4 + sign[std::size_t( mainAxis )] * 2 + 1 ) + sign[std::size_t( nextAxis )] );
            }
            else if ( j % 3 == 1 )
            {
                ringVerts[std::size_t( j )] = unsigned( mainAxis * 8 + sign[std::size_t( mainAxis )] * 4 );
                ringVerts[std::size_t( j )] += unsigned( ( sign[std::size_t( mainAxis )] == 0 ? 2 : 1 ) * sign[std::size_t( nextAxis )] + ( sign[std::size_t( mainAxis )] == 0 ? 1 : 2 ) * sign[std::size_t( otherAxis )] );
            }
            else
            {
                ringVerts[std::size_t( j )] = unsigned( vOffset + 2 * ( mainAxis * 8 + sign[std::size_t( mainAxis )] * 4 + sign[std::size_t( nextAxis )] * 2 ) + sign[std::size_t( otherAxis )] );
            }
        }

        for ( int j = 0; j < 6; ++j )
        {
            const int ind = ( j / 2 ) * 3 + ( j % 2 );
            unsigned nextV = ringVerts[std::size_t( ind )];
            unsigned next2V = ringVerts[std::size_t( ind + 1 )];
            if ( ( sign[0] + sign[1] + sign[2] ) % 2 == 0 )
                std::swap( nextV, next2V );
            out.triangles[std::size_t( fOffset + fOffset2 + i * 6 + j )] = glm::uvec3( centerV + unsigned( j / 2 ), nextV, next2V );
        }
    }

    out.uvs.resize( out.points.size(), glm::vec2( 0.0f ) );
    constexpr std::array<glm::vec2, 24> baseUvs{
        glm::vec2( 1.0f, 2.0f / 3.0f ), glm::vec2( 1.0f, 1.0f ), glm::vec2( 0.5f, 2.0f / 3.0f ), glm::vec2( 0.5f, 1.0f ),
        glm::vec2( 0.0f, 2.0f / 3.0f ), glm::vec2( 0.5f, 2.0f / 3.0f ), glm::vec2( 0.0f, 1.0f ), glm::vec2( 0.5f, 1.0f ),
        glm::vec2( 0.0f, 0.0f ), glm::vec2( 0.5f, 0.0f ), glm::vec2( 0.0f, 1.0f / 3.0f ), glm::vec2( 0.5f, 1.0f / 3.0f ),
        glm::vec2( 1.0f, 0.0f ), glm::vec2( 1.0f, 1.0f / 3.0f ), glm::vec2( 0.5f, 0.0f ), glm::vec2( 0.5f, 1.0f / 3.0f ),
        glm::vec2( 1.0f, 1.0f / 3.0f ), glm::vec2( 1.0f, 2.0f / 3.0f ), glm::vec2( 0.5f, 1.0f / 3.0f ), glm::vec2( 0.5f, 2.0f / 3.0f ),
        glm::vec2( 0.0f, 1.0f / 3.0f ), glm::vec2( 0.5f, 1.0f / 3.0f ), glm::vec2( 0.0f, 2.0f / 3.0f ), glm::vec2( 0.5f, 2.0f / 3.0f ),
    };

    constexpr std::array<bool, 48> baseSign{
        false, true, false, false, true, true, true, false,
        true, true, false, true, true, false, false, false,
        true, true, false, true, true, false, false, false,
        false, true, false, false, true, true, true, false,
        false, true, false, false, true, true, true, false,
        true, true, false, true, true, false, false, false
    };

    for ( int i = 0; i < 6; ++i )
    {
        for ( int j = 0; j < 4; ++j )
        {
            auto uv = baseUvs[std::size_t( i * 4 + j )];
            const float sign0 = baseSign[std::size_t( i * 8 + j * 2 + 0 )] ? 1.0f : -1.0f;
            const float sign1 = baseSign[std::size_t( i * 8 + j * 2 + 1 )] ? 1.0f : -1.0f;
            uv.x += sign0 * 0.5f * cornerRatio;
            uv.y += sign1 * ( 1.0f / 3.0f ) * cornerRatio;
            out.uvs[std::size_t( i * 4 + j )] = uv;
        }
    }

    const int uvVOffset = 4 * 6;
    for ( int i = 0; i < 12; ++i )
    {
        int baseSide = i / 4;
        int baseSide2 = ( baseSide + 1 ) % 3;
        int signsId = i % 4;
        int signsId1 = signsId / 2;
        int signsId2 = signsId % 2;
        for ( int j = 0; j < 2; ++j )
        {
            int faceBaseSide = j == 0 ? baseSide : baseSide2;
            int faceSign = j == 0 ? signsId1 : signsId2;
            int otherSign = j == 0 ? signsId2 : signsId1;
            int baseVert = faceBaseSide * 8 + faceSign * 4;
            int v0 = 0;
            int v1 = 0;
            bool inversed = false;
            if ( j == 0 )
            {
                inversed = faceSign != otherSign;
                v0 = baseVert + ( ( 3 * otherSign + 2 * faceSign ) % 4 );
                v1 = baseVert + 1 + otherSign + ( inversed ? -1 : 1 ) * faceSign;
            }
            else
            {
                inversed = faceSign == otherSign;
                v0 = baseVert + ( inversed ? -1 : 1 ) * faceSign + 3 * otherSign;
                v1 = baseVert + ( ( 2 + 2 * faceSign + 3 * otherSign ) % 4 );
            }
            if ( signsId1 != signsId2 )
                std::swap( v0, v1 );

            const unsigned edgeVert0 = unsigned( uvVOffset + i * 4 + j * 2 + 0 );
            const unsigned edgeVert1 = unsigned( uvVOffset + i * 4 + j * 2 + 1 );
            auto uv0 = baseUvs[std::size_t( v0 )];
            auto uv1 = baseUvs[std::size_t( v1 )];
            const int updateCoord = ( baseSide == 0 || ( baseSide == 2 && j == 0 ) ) ? 1 : 0;
            uv0[updateCoord] += ( baseSign[std::size_t( 2 * v0 + updateCoord )] ? 1.0f : -1.0f ) * ( updateCoord == 0 ? 0.5f : 1.0f / 3.0f ) * cornerRatio;
            uv1[updateCoord] += ( baseSign[std::size_t( 2 * v1 + updateCoord )] ? 1.0f : -1.0f ) * ( updateCoord == 0 ? 0.5f : 1.0f / 3.0f ) * cornerRatio;
            out.uvs[edgeVert0] = uv0;
            out.uvs[edgeVert1] = uv1;
        }
    }

    const int centerOffset = uvVOffset + 12 * 2 * 2;
    for ( int i = 0; i < 8; ++i )
    {
        std::array<int, 3> sign{};
        for ( int j = 0; j < 3; ++j )
            sign[std::size_t( j )] = ( i & ( 1 << j ) ) ? 1 : 0;
        const unsigned centerV = unsigned( centerOffset + i * 3 );
        for ( int j = 0; j < 3; ++j )
        {
            int mainAxis = j;
            int nextAxis = ( mainAxis + 1 ) % 3;
            int otherAxis = ( mainAxis + 2 ) % 3;
            int innerV = mainAxis * 8 + sign[std::size_t( mainAxis )] * 4;
            innerV += ( sign[std::size_t( mainAxis )] == 0 ? 2 : 1 ) * sign[std::size_t( nextAxis )] + ( sign[std::size_t( mainAxis )] == 0 ? 1 : 2 ) * sign[std::size_t( otherAxis )];
            out.uvs[std::size_t( centerV + unsigned( j ) )] = baseUvs[std::size_t( innerV )];
        }
    }

    out.faceRegionIds.resize( out.triangles.size(), 0 );
    int currentRegion = -1;
    for ( int i = 0; i < 2 * 6; ++i )
    {
        if ( i % 2 == 0 )
            ++currentRegion;
        out.faceRegionIds[std::size_t( i )] = currentRegion;
    }
    for ( int i = 0; i < 4 * 12; ++i )
    {
        if ( i % 4 == 0 )
            ++currentRegion;
        out.faceRegionIds[std::size_t( fOffset + i )] = currentRegion;
    }
    for ( int i = 0; i < 6 * 8; ++i )
    {
        if ( i % 6 == 0 )
            ++currentRegion;
        out.faceRegionIds[std::size_t( fOffset + fOffset2 + i )] = currentRegion;
    }

    return out;
}

ColoredMeshData BuildControllerArrowMeshData( float size, const glm::vec2& shift, bool ccw, const glm::vec4& color )
{
    ColoredMeshData out;
    const float z = -2.0f * size;
    const auto contour = BuildControllerArrowContour_( size, shift, ccw );
    out.vertices.reserve( contour.size() );
    for ( const auto& p : contour )
    {
        Vertex v;
        v.position = glm::vec3( p, z );
        v.normal = glm::vec3( 0.0f, 0.0f, 1.0f );
        v.color = color;
        out.vertices.push_back( v );
    }
    out.indices = TriangulateSimplePolygon_( contour );
    return out;
}

ColoredMeshData BuildControllerAxisMeshData( const glm::vec3& origin, const glm::vec3& dir, float length, float halfWidth, const glm::vec4& color )
{
    ColoredMeshData out;
    const glm::vec3 axis = glm::normalize( dir );
    const glm::vec3 helper = std::abs( axis.y ) < 0.9f ? glm::vec3( 0.0f, 1.0f, 0.0f ) : glm::vec3( 1.0f, 0.0f, 0.0f );
    const glm::vec3 side = glm::normalize( glm::cross( axis, helper ) );
    const glm::vec3 up = glm::normalize( glm::cross( side, axis ) );
    const glm::vec3 end = origin + axis * length;
    constexpr int kSegments = 14;
    out.vertices.reserve( std::size_t( kSegments ) * 2u + 2u );
    out.indices.reserve( std::size_t( kSegments ) * 12u );

    for ( int i = 0; i < kSegments; ++i )
    {
        const float angle = glm::two_pi<float>() * float( i ) / float( kSegments );
        const glm::vec3 radial = side * std::cos( angle ) + up * std::sin( angle );

        Vertex startV;
        startV.position = origin + radial * halfWidth;
        startV.normal = radial;
        startV.color = color;
        out.vertices.push_back( startV );

        Vertex endV;
        endV.position = end + radial * halfWidth;
        endV.normal = radial;
        endV.color = color;
        out.vertices.push_back( endV );
    }

    const uint32_t startCenter = uint32_t( out.vertices.size() );
    out.vertices.push_back( Vertex{ origin, -axis, color } );
    const uint32_t endCenter = uint32_t( out.vertices.size() );
    out.vertices.push_back( Vertex{ end, axis, color } );

    auto addTri = [&]( uint32_t a, uint32_t b, uint32_t c )
    {
        out.indices.push_back( a );
        out.indices.push_back( b );
        out.indices.push_back( c );
    };

    for ( int i = 0; i < kSegments; ++i )
    {
        const uint32_t a0 = uint32_t( i * 2 );
        const uint32_t a1 = uint32_t( i * 2 + 1 );
        const uint32_t b0 = uint32_t( ( ( i + 1 ) % kSegments ) * 2 );
        const uint32_t b1 = uint32_t( ( ( i + 1 ) % kSegments ) * 2 + 1 );
        addTri( a0, b0, b1 );
        addTri( a0, b1, a1 );
        addTri( startCenter, b0, a0 );
        addTri( endCenter, a1, b1 );
    }

    return out;
}

ColoredMeshData BuildControllerCubeEdgeMeshData( const ControllerMeshData& mesh, const glm::vec4& color )
{
    ColoredMeshData out;
    out.vertices.reserve( 8 );
    glm::vec3 minP( std::numeric_limits<float>::max() );
    glm::vec3 maxP( -std::numeric_limits<float>::max() );
    for ( const auto& point : mesh.points )
    {
        minP = glm::min( minP, point );
        maxP = glm::max( maxP, point );
    }
    const std::array<glm::vec3, 8> corners{
        glm::vec3( minP.x, minP.y, minP.z ),
        glm::vec3( maxP.x, minP.y, minP.z ),
        glm::vec3( minP.x, maxP.y, minP.z ),
        glm::vec3( maxP.x, maxP.y, minP.z ),
        glm::vec3( minP.x, minP.y, maxP.z ),
        glm::vec3( maxP.x, minP.y, maxP.z ),
        glm::vec3( minP.x, maxP.y, maxP.z ),
        glm::vec3( maxP.x, maxP.y, maxP.z )
    };
    for ( const auto& point : corners )
    {
        Vertex v;
        v.position = point;
        v.normal = glm::vec3( 0.0f, 0.0f, 1.0f );
        v.color = color;
        out.vertices.push_back( v );
    }
    constexpr std::array<unsigned, 24> edgeIndices{
        0, 1, 1, 3, 3, 2, 2, 0,
        4, 5, 5, 7, 7, 6, 6, 4,
        0, 4, 1, 5, 2, 6, 3, 7
    };
    out.indices.assign( edgeIndices.begin(), edgeIndices.end() );
    return out;
}

ColoredMeshData BuildBoundaryEdgeMeshData( const ColoredMeshData& mesh, const glm::vec4& color )
{
    std::map<std::pair<uint32_t, uint32_t>, int> edges;
    for ( std::size_t i = 0; i + 2 < mesh.indices.size(); i += 3 )
    {
        const uint32_t a = mesh.indices[i + 0];
        const uint32_t b = mesh.indices[i + 1];
        const uint32_t c = mesh.indices[i + 2];
        const std::array<std::pair<uint32_t, uint32_t>, 3> triEdges{
            std::pair<uint32_t, uint32_t>( std::min( a, b ), std::max( a, b ) ),
            std::pair<uint32_t, uint32_t>( std::min( b, c ), std::max( b, c ) ),
            std::pair<uint32_t, uint32_t>( std::min( c, a ), std::max( c, a ) )
        };
        for ( const auto& edge : triEdges )
            ++edges[edge];
    }

    ColoredMeshData out;
    out.vertices = mesh.vertices;
    for ( auto& vertex : out.vertices )
        vertex.color = color;
    for ( const auto& [edge, count] : edges )
    {
        if ( count == 1 )
        {
            out.indices.push_back( edge.first );
            out.indices.push_back( edge.second );
        }
    }
    return out;
}

std::vector<int> ControllerTextureSlotsForHover( const ControllerMeshData& mesh, int hoveredRegion )
{
    std::vector<int> slots( mesh.triangles.size(), 0 );
    if ( hoveredRegion < 0 )
        return slots;

    const int fOffset = 2 * 6;
    const int fOffset2 = 4 * 12;
    if ( hoveredRegion < 6 )
    {
        int shift = hoveredRegion * 2;
        for ( int f = shift; f < shift + 2; ++f )
            slots[std::size_t( f )] = 1;

        int baseInd = hoveredRegion / 2;
        int otherInd = ( baseInd + 2 ) % 3;
        std::array<int, 8> edgeFaces{
            fOffset + baseInd * 16 + ( hoveredRegion % 2 ) * 8 + 0,
            fOffset + baseInd * 16 + ( hoveredRegion % 2 ) * 8 + 1,
            fOffset + baseInd * 16 + ( hoveredRegion % 2 ) * 8 + 4,
            fOffset + baseInd * 16 + ( hoveredRegion % 2 ) * 8 + 5,
            fOffset + otherInd * 16 + ( hoveredRegion % 2 ) * 4 + 2,
            fOffset + otherInd * 16 + ( hoveredRegion % 2 ) * 4 + 3,
            fOffset + otherInd * 16 + 8 + ( hoveredRegion % 2 ) * 4 + 2,
            fOffset + otherInd * 16 + 8 + ( hoveredRegion % 2 ) * 4 + 3
        };
        for ( int face : edgeFaces )
            slots[std::size_t( face )] = 1;

        for ( int i = 0; i < 8; ++i )
        {
            std::array<int, 3> sign{};
            for ( int j = 0; j < 3; ++j )
                sign[std::size_t( j )] = ( i & ( 1 << j ) ) ? 1 : 0;
            if ( sign[std::size_t( baseInd )] != ( hoveredRegion % 2 ) )
                continue;
            slots[std::size_t( fOffset + fOffset2 + i * 6 + baseInd * 2 + 0 )] = 1;
            slots[std::size_t( fOffset + fOffset2 + i * 6 + baseInd * 2 + 1 )] = 1;
        }
    }
    else if ( hoveredRegion < 18 )
    {
        const int shift = fOffset + ( hoveredRegion - 6 ) * 4;
        for ( int f = shift; f < shift + 4; ++f )
            slots[std::size_t( f )] = 2;
    }
    else
    {
        const int shift = fOffset + fOffset2 + ( hoveredRegion - 18 ) * 6;
        for ( int f = shift; f < shift + 6; ++f )
            slots[std::size_t( f )] = 2;
    }
    return slots;
}

bool UploadControllerMesh( const ControllerMeshData& mesh, const std::vector<int>& slots, ControllerGpu& gpu )
{
    std::vector<ControllerVertex> vertices;
    std::vector<uint32_t> indices;
    vertices.reserve( mesh.triangles.size() * 3u );
    indices.reserve( mesh.triangles.size() * 3u );

    for ( std::size_t faceIndex = 0; faceIndex < mesh.triangles.size(); ++faceIndex )
    {
        const auto& tri = mesh.triangles[faceIndex];
        const int textureSlot = slots.size() > faceIndex ? slots[faceIndex] : 0;
        const std::array<unsigned, 3> ids{ tri.x, tri.y, tri.z };
        for ( unsigned id : ids )
        {
            ControllerVertex v;
            v.position = mesh.points[std::size_t( id )];
            v.uv = mesh.uvs[std::size_t( id )];
            v.textureSlot = textureSlot;
            vertices.push_back( v );
            indices.push_back( uint32_t( indices.size() ) );
        }
    }

    if ( !gpu.vao )
        glGenVertexArrays( 1, &gpu.vao );
    if ( !gpu.vbo )
        glGenBuffers( 1, &gpu.vbo );
    if ( !gpu.ebo )
        glGenBuffers( 1, &gpu.ebo );

    glBindVertexArray( gpu.vao );
    glBindBuffer( GL_ARRAY_BUFFER, gpu.vbo );
    glBufferData( GL_ARRAY_BUFFER, GLsizeiptr( vertices.size() * sizeof( ControllerVertex ) ), vertices.data(), GL_DYNAMIC_DRAW );
    glBindBuffer( GL_ELEMENT_ARRAY_BUFFER, gpu.ebo );
    glBufferData( GL_ELEMENT_ARRAY_BUFFER, GLsizeiptr( indices.size() * sizeof( uint32_t ) ), indices.data(), GL_DYNAMIC_DRAW );

    glEnableVertexAttribArray( 0 );
    glVertexAttribPointer( 0, 3, GL_FLOAT, GL_FALSE, sizeof( ControllerVertex ), reinterpret_cast<void*>( offsetof( ControllerVertex, position ) ) );
    glEnableVertexAttribArray( 1 );
    glVertexAttribPointer( 1, 2, GL_FLOAT, GL_FALSE, sizeof( ControllerVertex ), reinterpret_cast<void*>( offsetof( ControllerVertex, uv ) ) );
    glEnableVertexAttribArray( 2 );
    glVertexAttribIPointer( 2, 1, GL_INT, sizeof( ControllerVertex ), reinterpret_cast<void*>( offsetof( ControllerVertex, textureSlot ) ) );
    glBindVertexArray( 0 );

    gpu.indexCount = GLsizei( indices.size() );
    return true;
}

const std::map<int, ControllerRegionView>& ControllerViews()
{
    static const std::map<int, ControllerRegionView> views{
        { 0, { { 1, 0, 0 }, { 0, 0, 1 } } },
        { 1, { { -1, 0, 0 }, { 0, 0, 1 } } },
        { 2, { { 0, 1, 0 }, { 0, 0, 1 } } },
        { 3, { { 0, -1, 0 }, { 0, 0, 1 } } },
        { 4, { { 0, 0, 1 }, { 0, 1, 0 } } },
        { 5, { { 0, 0, -1 }, { 0, 1, 0 } } },
        { 6, { { 1, 1, 0 }, { 0, 0, 1 } } },
        { 7, { { 1, -1, 0 }, { 0, 0, 1 } } },
        { 8, { { -1, 1, 0 }, { 0, 0, 1 } } },
        { 9, { { -1, -1, 0 }, { 0, 0, 1 } } },
        { 10, { { 0, 1, 1 }, { 0, -1, 1 } } },
        { 11, { { 0, 1, -1 }, { 0, 1, 1 } } },
        { 12, { { 0, -1, 1 }, { 0, 1, 1 } } },
        { 13, { { 0, -1, -1 }, { 0, -1, 1 } } },
        { 14, { { 1, 0, 1 }, { -1, 0, 1 } } },
        { 15, { { -1, 0, 1 }, { 1, 0, 1 } } },
        { 16, { { 1, 0, -1 }, { 1, 0, 1 } } },
        { 17, { { -1, 0, -1 }, { -1, 0, 1 } } },
        { 18, { { 1, 1, 1 }, { -1, -1, 2 } } },
        { 19, { { -1, 1, 1 }, { 1, -1, 2 } } },
        { 20, { { 1, -1, 1 }, { -1, 1, 2 } } },
        { 21, { { -1, -1, 1 }, { 1, 1, 2 } } },
        { 22, { { 1, 1, -1 }, { 1, 1, 2 } } },
        { 23, { { -1, 1, -1 }, { -1, 1, 2 } } },
        { 24, { { 1, -1, -1 }, { 1, -1, 2 } } },
        { 25, { { -1, -1, -1 }, { -1, -1, 2 } } }
    };
    return views;
}

} // namespace ms
