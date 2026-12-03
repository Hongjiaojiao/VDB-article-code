#include "ms/TerrainMeshBuilder.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <unordered_map>
#include <utility>

namespace ms
{
namespace
{

struct CellKey
{
    std::int64_t x{ 0 };
    std::int64_t y{ 0 };

    bool operator==( const CellKey& other ) const
    {
        return x == other.x && y == other.y;
    }
};

struct CellKeyHash
{
    std::size_t operator()( const CellKey& key ) const
    {
        const std::uint64_t x = static_cast<std::uint64_t>( key.x );
        const std::uint64_t y = static_cast<std::uint64_t>( key.y );
        const std::uint64_t mixed = x * 0x9E3779B185EBCA87ULL ^
            ( y + 0x9E3779B97F4A7C15ULL + ( x << 6u ) + ( x >> 2u ) );
        return static_cast<std::size_t>( mixed );
    }
};

struct CellSamples
{
    std::vector<std::uint32_t> pointIndices;
};

struct Plane
{
    double centerX{ 0.0 };
    double centerY{ 0.0 };
    double centerZ{ 0.0 };
    double slopeX{ 0.0 };
    double slopeY{ 0.0 };
    bool valid{ false };

    double evaluate( double x, double y ) const
    {
        return centerZ + slopeX * ( x - centerX ) + slopeY * ( y - centerY );
    }
};

bool FinitePoint( const glm::vec3& point )
{
    return std::isfinite( point.x ) && std::isfinite( point.y ) && std::isfinite( point.z );
}

bool CellCoordinate( float value, float cellSize, std::int64_t& result )
{
    const double coordinate = std::floor( static_cast<double>( value ) / static_cast<double>( cellSize ) );
    if ( coordinate < static_cast<double>( std::numeric_limits<std::int64_t>::min() ) ||
         coordinate > static_cast<double>( std::numeric_limits<std::int64_t>::max() ) )
        return false;
    result = static_cast<std::int64_t>( coordinate );
    return true;
}

double Median( std::vector<double> values )
{
    if ( values.empty() )
        return 0.0;
    std::sort( values.begin(), values.end() );
    const std::size_t middle = values.size() / 2u;
    if ( values.size() % 2u != 0u )
        return values[middle];
    return 0.5 * ( values[middle - 1u] + values[middle] );
}

double Quantile( std::vector<double> values, double probability )
{
    if ( values.empty() )
        return 0.0;
    std::sort( values.begin(), values.end() );
    const double position = std::clamp( probability, 0.0, 1.0 ) *
        static_cast<double>( values.size() - 1u );
    const std::size_t lower = static_cast<std::size_t>( std::floor( position ) );
    const std::size_t upper = static_cast<std::size_t>( std::ceil( position ) );
    const double fraction = position - static_cast<double>( lower );
    return values[lower] * ( 1.0 - fraction ) + values[upper] * fraction;
}

double NumericalTolerance( double reference )
{
    // Input coordinates are floats. This is only a numerical guard, not a terrain threshold.
    return std::max( 1e-9, static_cast<double>( std::numeric_limits<float>::epsilon() ) *
        std::max( 1.0, std::abs( reference ) ) * 64.0 );
}

std::vector<std::uint32_t> MadInliers(
    const std::vector<std::uint32_t>& candidates,
    const std::vector<double>& values,
    double multiplier,
    std::size_t maximumRejected,
    std::size_t& rejected,
    bool& capped )
{
    capped = false;
    rejected = 0;
    if ( candidates.size() != values.size() || candidates.empty() )
        return {};

    const double center = Median( values );
    std::vector<double> deviations;
    deviations.reserve( values.size() );
    for ( const double value : values )
        deviations.push_back( std::abs( value - center ) );
    const double mad = Median( deviations );
    const double scale = 1.4826 * mad;
    const double tolerance = NumericalTolerance( center );

    std::vector<std::pair<double, std::size_t>> outliers;
    outliers.reserve( values.size() );
    for ( std::size_t i = 0; i < values.size(); ++i )
    {
        const double deviation = deviations[i];
        const bool isOutlier = scale > tolerance
            ? deviation / scale > multiplier
            : deviation > tolerance;
        if ( isOutlier )
            outliers.emplace_back( deviation, i );
    }

    if ( outliers.empty() )
        return candidates;

    capped = outliers.size() > maximumRejected;
    if ( maximumRejected == 0u )
        return candidates;
    std::sort( outliers.begin(), outliers.end(), []( const auto& lhs, const auto& rhs )
    {
        return lhs.first > rhs.first;
    } );
    const std::size_t removeCount = std::min( outliers.size(), maximumRejected );

    std::vector<bool> remove( candidates.size(), false );
    for ( std::size_t i = 0; i < removeCount; ++i )
        remove[outliers[i].second] = true;

    std::vector<std::uint32_t> inliers;
    inliers.reserve( candidates.size() - removeCount );
    for ( std::size_t i = 0; i < candidates.size(); ++i )
        if ( !remove[i] )
            inliers.push_back( candidates[i] );
    rejected = removeCount;
    return inliers;
}

Plane FitPlane( const std::vector<glm::vec3>& points, const std::vector<std::uint32_t>& indices )
{
    Plane plane;
    if ( indices.size() < 3u )
        return plane;

    for ( const std::uint32_t index : indices )
    {
        const glm::vec3& point = points[index];
        plane.centerX += point.x;
        plane.centerY += point.y;
        plane.centerZ += point.z;
    }
    const double inverseCount = 1.0 / static_cast<double>( indices.size() );
    plane.centerX *= inverseCount;
    plane.centerY *= inverseCount;
    plane.centerZ *= inverseCount;

    double xx = 0.0;
    double xy = 0.0;
    double yy = 0.0;
    double xz = 0.0;
    double yz = 0.0;
    for ( const std::uint32_t index : indices )
    {
        const glm::vec3& point = points[index];
        const double x = static_cast<double>( point.x ) - plane.centerX;
        const double y = static_cast<double>( point.y ) - plane.centerY;
        const double z = static_cast<double>( point.z ) - plane.centerZ;
        xx += x * x;
        xy += x * y;
        yy += y * y;
        xz += x * z;
        yz += y * z;
    }

    const double determinant = xx * yy - xy * xy;
    const double determinantTolerance = NumericalTolerance( xx * yy ) * 16.0;
    if ( std::abs( determinant ) <= determinantTolerance )
        return plane;

    plane.slopeX = ( xz * yy - yz * xy ) / determinant;
    plane.slopeY = ( yz * xx - xz * xy ) / determinant;
    plane.valid = std::isfinite( plane.slopeX ) && std::isfinite( plane.slopeY );
    return plane;
}

Plane FitVertexPlane( const std::vector<Vertex>& vertices, const std::vector<std::uint32_t>& indices )
{
    Plane plane;
    if ( indices.size() < 3u )
        return plane;

    for ( const std::uint32_t index : indices )
    {
        const glm::vec3& point = vertices[index].position;
        plane.centerX += point.x;
        plane.centerY += point.y;
        plane.centerZ += point.z;
    }
    const double inverseCount = 1.0 / static_cast<double>( indices.size() );
    plane.centerX *= inverseCount;
    plane.centerY *= inverseCount;
    plane.centerZ *= inverseCount;

    double xx = 0.0;
    double xy = 0.0;
    double yy = 0.0;
    double xz = 0.0;
    double yz = 0.0;
    for ( const std::uint32_t index : indices )
    {
        const glm::vec3& point = vertices[index].position;
        const double x = static_cast<double>( point.x ) - plane.centerX;
        const double y = static_cast<double>( point.y ) - plane.centerY;
        const double z = static_cast<double>( point.z ) - plane.centerZ;
        xx += x * x;
        xy += x * y;
        yy += y * y;
        xz += x * z;
        yz += y * z;
    }

    const double determinant = xx * yy - xy * xy;
    const double determinantTolerance = NumericalTolerance( xx * yy ) * 16.0;
    if ( std::abs( determinant ) <= determinantTolerance )
        return plane;

    plane.slopeX = ( xz * yy - yz * xy ) / determinant;
    plane.slopeY = ( yz * xx - xz * xy ) / determinant;
    plane.valid = std::isfinite( plane.slopeX ) && std::isfinite( plane.slopeY );
    return plane;
}

struct NeighborhoodSurface
{
    Plane plane;
    double residualCenter{ 0.0 };
    double residualScale{ 0.0 };
    bool valid{ false };
};

NeighborhoodSurface FitRobustNeighborhoodSurface(
    const std::vector<Vertex>& vertices,
    std::vector<std::uint32_t> indices,
    double madMultiplier,
    double scaleFloor,
    std::size_t minimumCells )
{
    NeighborhoodSurface result;
    if ( indices.size() < minimumCells )
        return result;

    // One robust refit prevents another isolated cell from tilting the reference plane.
    for ( int iteration = 0; iteration < 2; ++iteration )
    {
        const Plane plane = FitVertexPlane( vertices, indices );
        if ( !plane.valid )
            return result;

        std::vector<double> residuals;
        residuals.reserve( indices.size() );
        for ( const std::uint32_t index : indices )
        {
            const glm::vec3& point = vertices[index].position;
            residuals.push_back(
                static_cast<double>( point.z ) - plane.evaluate( point.x, point.y ) );
        }
        const double center = Median( residuals );
        std::vector<double> deviations;
        deviations.reserve( residuals.size() );
        for ( const double residual : residuals )
            deviations.push_back( std::abs( residual - center ) );
        const double scale = std::max( 1.4826 * Median( deviations ), scaleFloor );

        result.plane = plane;
        result.residualCenter = center;
        result.residualScale = scale;
        result.valid = true;
        if ( iteration != 0 )
            break;

        std::vector<std::uint32_t> inliers;
        inliers.reserve( indices.size() );
        for ( std::size_t i = 0; i < indices.size(); ++i )
            if ( std::abs( residuals[i] - center ) <= madMultiplier * scale )
                inliers.push_back( indices[i] );
        if ( inliers.size() < minimumCells || inliers.size() == indices.size() )
            break;
        indices = std::move( inliers );
    }
    return result;
}

} // namespace

TerrainMeshBuildResult BuildTerrainMesh(
    const std::vector<glm::vec3>& localPoints,
    const std::vector<glm::u8vec4>& pointColors,
    const TerrainMeshOptions& options )
{
    TerrainMeshBuildResult result;
    result.inputPointCount = localPoints.size();

    if ( localPoints.empty() )
    {
        result.error = "点云为空";
        return result;
    }
    if ( localPoints.size() > std::numeric_limits<std::uint32_t>::max() )
    {
        result.error = "点云数量超过当前 Mesh 构建器的索引上限";
        return result;
    }
    if ( !std::isfinite( options.cellSize ) || options.cellSize <= 0.0f )
    {
        result.error = "网格分辨率必须大于 0";
        return result;
    }
    if ( options.minPointsPerCell == 0 )
    {
        result.error = "单元最少点数必须大于 0";
        return result;
    }
    if ( options.rejectHeightOutliers &&
         ( !std::isfinite( options.elevationMadMultiplier ) || options.elevationMadMultiplier <= 0.0f ||
           !std::isfinite( options.planeResidualMadMultiplier ) || options.planeResidualMadMultiplier <= 0.0f ||
           !std::isfinite( options.maxOutlierRatio ) || options.maxOutlierRatio < 0.0f || options.maxOutlierRatio >= 0.5f ||
           !std::isfinite( options.neighborhoodResidualMadMultiplier ) || options.neighborhoodResidualMadMultiplier <= 0.0f ||
           !std::isfinite( options.neighborhoodSupportQuantile ) || options.neighborhoodSupportQuantile <= 0.5f ||
               options.neighborhoodSupportQuantile >= 1.0f ||
           !std::isfinite( options.neighborhoodScaleFloorRatio ) || options.neighborhoodScaleFloorRatio <= 0.0f ||
           options.neighborhoodRadiusCells == 0u || options.neighborhoodMinCells < 3u ) )
    {
        result.error = "异常高程过滤参数无效";
        return result;
    }

    std::unordered_map<CellKey, CellSamples, CellKeyHash> cells;
    cells.reserve( std::min<std::size_t>( localPoints.size(), 4'000'000u ) );
    for ( std::size_t i = 0; i < localPoints.size(); ++i )
    {
        const glm::vec3& point = localPoints[i];
        if ( !FinitePoint( point ) )
            continue;
        CellKey key;
        if ( !CellCoordinate( point.x, options.cellSize, key.x ) ||
             !CellCoordinate( point.y, options.cellSize, key.y ) )
            continue;
        cells[key].pointIndices.push_back( static_cast<std::uint32_t>( i ) );
    }

    const bool colorsMatch = pointColors.size() == localPoints.size();
    std::unordered_map<CellKey, std::uint32_t, CellKeyHash> vertexByCell;
    vertexByCell.reserve( cells.size() );
    result.vertices.reserve( cells.size() );
    std::vector<CellKey> cellByVertex;
    cellByVertex.reserve( cells.size() );

    for ( const auto& entry : cells )
    {
        const CellKey& key = entry.first;
        const std::vector<std::uint32_t>& rawIndices = entry.second.pointIndices;
        const std::size_t requiredRawPoints = std::max<std::size_t>( 3u, options.minPointsPerCell );
        if ( rawIndices.size() < requiredRawPoints )
        {
            ++result.rejectedCellCount;
            continue;
        }

        std::vector<std::uint32_t> inliers = rawIndices;
        std::size_t cellRejected = 0;
        bool cellCapped = false;
        if ( options.rejectHeightOutliers )
        {
            const std::size_t ratioLimit = static_cast<std::size_t>(
                std::floor( static_cast<double>( rawIndices.size() ) * options.maxOutlierRatio ) );
            const std::size_t maximumRejected = std::min( ratioLimit, rawIndices.size() - 3u );

            std::vector<double> elevations;
            elevations.reserve( rawIndices.size() );
            for ( const std::uint32_t index : rawIndices )
                elevations.push_back( localPoints[index].z );

            bool elevationCapped = false;
            std::size_t rejectedByElevation = 0;
            inliers = MadInliers(
                rawIndices, elevations, options.elevationMadMultiplier,
                maximumRejected, rejectedByElevation, elevationCapped );
            cellCapped = elevationCapped;
            cellRejected += rejectedByElevation;

            const Plane initialPlane = FitPlane( localPoints, inliers );
            if ( initialPlane.valid )
            {
                std::vector<double> residuals;
                residuals.reserve( inliers.size() );
                for ( const std::uint32_t index : inliers )
                {
                    const glm::vec3& point = localPoints[index];
                    residuals.push_back( static_cast<double>( point.z ) - initialPlane.evaluate( point.x, point.y ) );
                }

                const std::size_t remainingAllowance = maximumRejected - cellRejected;
                bool residualCapped = false;
                std::size_t rejectedByResidual = 0;
                std::vector<std::uint32_t> planeInliers = MadInliers(
                    inliers, residuals, options.planeResidualMadMultiplier,
                    remainingAllowance, rejectedByResidual, residualCapped );
                cellCapped = cellCapped || residualCapped;
                inliers = std::move( planeInliers );
                cellRejected += rejectedByResidual;
            }
        }

        if ( inliers.size() < 3u || result.vertices.size() >= std::numeric_limits<std::uint32_t>::max() )
        {
            ++result.rejectedCellCount;
            continue;
        }

        const double centerX = ( static_cast<double>( key.x ) + 0.5 ) * options.cellSize;
        const double centerY = ( static_cast<double>( key.y ) + 0.5 ) * options.cellSize;
        const Plane finalPlane = FitPlane( localPoints, inliers );
        double height = 0.0;
        if ( finalPlane.valid )
        {
            height = finalPlane.evaluate( centerX, centerY );
        }
        else
        {
            std::vector<double> elevations;
            elevations.reserve( inliers.size() );
            for ( const std::uint32_t index : inliers )
                elevations.push_back( localPoints[index].z );
            height = Median( std::move( elevations ) );
        }

        Vertex vertex;
        vertex.position = glm::vec3(
            static_cast<float>( centerX ),
            static_cast<float>( centerY ),
            static_cast<float>( height ) );
        if ( colorsMatch )
        {
            glm::dvec4 colorSum( 0.0 );
            for ( const std::uint32_t index : inliers )
                colorSum += glm::dvec4( pointColors[index] );
            vertex.color = glm::vec4( colorSum / ( 255.0 * static_cast<double>( inliers.size() ) ) );
        }
        vertex.normal = glm::vec3( 0.0f );

        const std::uint32_t vertexIndex = static_cast<std::uint32_t>( result.vertices.size() );
        result.vertices.push_back( vertex );
        cellByVertex.push_back( key );
        vertexByCell.emplace( key, vertexIndex );
        result.localBounds.include( vertex.position );
        result.retainedPointCount += inliers.size();
        result.rejectedOutlierCount += cellRejected;
        result.outlierCappedCellCount += cellCapped ? 1u : 0u;
    }

    if ( options.rejectHeightOutliers && options.rejectNeighborhoodOutliers &&
         result.vertices.size() >= options.neighborhoodMinCells + 1u )
    {
        std::vector<double> correctedElevations(
            result.vertices.size(), std::numeric_limits<double>::quiet_NaN() );
        const std::int64_t radius = static_cast<std::int64_t>( options.neighborhoodRadiusCells );
        const double scaleFloor = static_cast<double>( options.cellSize ) *
            static_cast<double>( options.neighborhoodScaleFloorRatio );

        for ( std::size_t vertexIndex = 0; vertexIndex < result.vertices.size(); ++vertexIndex )
        {
            const CellKey key = cellByVertex[vertexIndex];
            std::vector<std::uint32_t> neighbors;
            neighbors.reserve( static_cast<std::size_t>( ( 2 * radius + 1 ) * ( 2 * radius + 1 ) - 1 ) );
            for ( std::int64_t dx = -radius; dx <= radius; ++dx )
            {
                for ( std::int64_t dy = -radius; dy <= radius; ++dy )
                {
                    if ( dx == 0 && dy == 0 )
                        continue;
                    const auto neighbor = vertexByCell.find( CellKey{ key.x + dx, key.y + dy } );
                    if ( neighbor != vertexByCell.end() )
                        neighbors.push_back( neighbor->second );
                }
            }
            if ( neighbors.size() < options.neighborhoodMinCells )
                continue;

            const NeighborhoodSurface surface = FitRobustNeighborhoodSurface(
                result.vertices, neighbors,
                options.neighborhoodResidualMadMultiplier,
                scaleFloor,
                options.neighborhoodMinCells );
            if ( !surface.valid )
                continue;

            const glm::vec3& point = result.vertices[vertexIndex].position;
            const double residual = static_cast<double>( point.z ) -
                surface.plane.evaluate( point.x, point.y ) - surface.residualCenter;
            const double adaptiveThreshold =
                static_cast<double>( options.neighborhoodResidualMadMultiplier ) * surface.residualScale;

            // This stage exists to suppress protruding mesh spikes. Never remove depressions.
            // A real steep slope or bench has nearby cells at a comparable elevation, whereas
            // an isolated floating residue is high relative to both the fitted surface and the
            // upper neighborhood distribution.
            std::vector<double> neighborElevations;
            neighborElevations.reserve( neighbors.size() );
            for ( const std::uint32_t neighborIndex : neighbors )
                neighborElevations.push_back( result.vertices[neighborIndex].position.z );
            const double supportedHeight = Quantile(
                std::move( neighborElevations ), options.neighborhoodSupportQuantile );
            const double unsupportedHeight = static_cast<double>( point.z ) - supportedHeight;
            if ( residual > adaptiveThreshold && unsupportedHeight > adaptiveThreshold )
            {
                correctedElevations[vertexIndex] =
                    surface.plane.evaluate( point.x, point.y ) + surface.residualCenter;
            }
        }

        for ( std::size_t i = 0; i < result.vertices.size(); ++i )
        {
            if ( std::isfinite( correctedElevations[i] ) )
            {
                result.vertices[i].position.z = static_cast<float>( correctedElevations[i] );
                ++result.correctedNeighborhoodVertexCount;
            }
        }
        result.localBounds = {};
        for ( const Vertex& vertex : result.vertices )
            result.localBounds.include( vertex.position );
    }

    result.occupiedCellCount = result.vertices.size();
    if ( result.vertices.size() < 3 )
    {
        result.error = "过滤后可用的高程单元不足";
        return result;
    }

    const auto findVertex = [&]( std::int64_t x, std::int64_t y ) -> const std::uint32_t*
    {
        const auto it = vertexByCell.find( CellKey{ x, y } );
        return it == vertexByCell.end() ? nullptr : &it->second;
    };

    const auto addTriangle = [&]( std::uint32_t a, std::uint32_t b, std::uint32_t c )
    {
        const float za = result.vertices[a].position.z;
        const float zb = result.vertices[b].position.z;
        const float zc = result.vertices[c].position.z;
        if ( options.maxTriangleHeightRange > 0.0f )
        {
            const float zRange = std::max( { za, zb, zc } ) - std::min( { za, zb, zc } );
            if ( zRange > options.maxTriangleHeightRange )
                return;
        }

        const glm::vec3 ab = result.vertices[b].position - result.vertices[a].position;
        const glm::vec3 ac = result.vertices[c].position - result.vertices[a].position;
        glm::vec3 normal = glm::cross( ab, ac );
        if ( glm::dot( normal, normal ) <= 1e-18f )
            return;
        if ( normal.z < 0.0f )
        {
            std::swap( b, c );
            normal = -normal;
        }
        result.indices.push_back( a );
        result.indices.push_back( b );
        result.indices.push_back( c );
        result.vertices[a].normal += normal;
        result.vertices[b].normal += normal;
        result.vertices[c].normal += normal;
    };

    for ( const auto& entry : vertexByCell )
    {
        const CellKey& key = entry.first;
        const std::uint32_t* v00 = &entry.second;
        const std::uint32_t* v10 = findVertex( key.x + 1, key.y );
        const std::uint32_t* v01 = findVertex( key.x, key.y + 1 );
        const std::uint32_t* v11 = findVertex( key.x + 1, key.y + 1 );
        const int cornerCount = 1 + ( v10 ? 1 : 0 ) + ( v01 ? 1 : 0 ) + ( v11 ? 1 : 0 );

        if ( cornerCount == 4 )
        {
            const float diagonal00 = std::abs( result.vertices[*v00].position.z - result.vertices[*v11].position.z );
            const float diagonal10 = std::abs( result.vertices[*v10].position.z - result.vertices[*v01].position.z );
            if ( diagonal00 <= diagonal10 )
            {
                addTriangle( *v00, *v10, *v11 );
                addTriangle( *v00, *v11, *v01 );
            }
            else
            {
                addTriangle( *v00, *v10, *v01 );
                addTriangle( *v10, *v11, *v01 );
            }
        }
        else if ( cornerCount == 3 )
        {
            if ( v10 && v01 )
                addTriangle( *v00, *v10, *v01 );
            else if ( v10 && v11 )
                addTriangle( *v00, *v10, *v11 );
            else if ( v01 && v11 )
                addTriangle( *v00, *v11, *v01 );
        }
    }

    if ( result.indices.empty() )
    {
        result.error = "未生成有效三角面，请增大网格分辨率或降低过滤强度";
        return result;
    }

    for ( Vertex& vertex : result.vertices )
    {
        const float lengthSquared = glm::dot( vertex.normal, vertex.normal );
        vertex.normal = lengthSquared > 1e-18f
            ? glm::normalize( vertex.normal )
            : glm::vec3( 0.0f, 0.0f, 1.0f );
    }

    result.ok = true;
    return result;
}

} // namespace ms
