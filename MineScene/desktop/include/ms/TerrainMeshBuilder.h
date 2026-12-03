#pragma once

#include "ms/SceneTypes.h"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace ms
{

struct TerrainMeshOptions
{
    float cellSize{ 0.5f };
    std::uint32_t minPointsPerCell{ 3 };
    bool rejectHeightOutliers{ true };
    float elevationMadMultiplier{ 3.0f };
    float planeResidualMadMultiplier{ 3.0f };
    float maxOutlierRatio{ 0.4f };
    bool rejectNeighborhoodOutliers{ true };
    std::uint32_t neighborhoodRadiusCells{ 2 };
    std::uint32_t neighborhoodMinCells{ 8 };
    float neighborhoodResidualMadMultiplier{ 3.0f };
    // A high cell is removable only when this neighborhood height quantile also lacks support.
    float neighborhoodSupportQuantile{ 0.75f };
    // Numerical/quantization guard relative to cellSize, not a fixed elevation threshold.
    float neighborhoodScaleFloorRatio{ 0.1f };
    // 0 disables the height-discontinuity check.
    float maxTriangleHeightRange{ 5.0f };
};

struct TerrainMeshBuildResult
{
    bool ok{ false };
    std::string error;
    std::vector<Vertex> vertices;
    std::vector<std::uint32_t> indices;
    Bounds localBounds;
    std::size_t inputPointCount{ 0 };
    std::size_t occupiedCellCount{ 0 };
    std::size_t retainedPointCount{ 0 };
    std::size_t rejectedOutlierCount{ 0 };
    std::size_t correctedNeighborhoodVertexCount{ 0 };
    std::size_t outlierCappedCellCount{ 0 };
    std::size_t rejectedCellCount{ 0 };
};

TerrainMeshBuildResult BuildTerrainMesh(
    const std::vector<glm::vec3>& localPoints,
    const std::vector<glm::u8vec4>& pointColors,
    const TerrainMeshOptions& options );

} // namespace ms
