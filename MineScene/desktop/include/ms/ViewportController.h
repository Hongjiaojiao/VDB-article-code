#pragma once

#include "ms/SceneTypes.h"

#include <map>
#include <vector>

namespace ms
{

ControllerMeshData BuildControllerMeshData();
ColoredMeshData BuildControllerArrowMeshData( float size, const glm::vec2& shift, bool ccw, const glm::vec4& color );
ColoredMeshData BuildControllerAxisMeshData( const glm::vec3& origin, const glm::vec3& dir, float length, float halfWidth, const glm::vec4& color );
ColoredMeshData BuildControllerCubeEdgeMeshData( const ControllerMeshData& mesh, const glm::vec4& color );
ColoredMeshData BuildBoundaryEdgeMeshData( const ColoredMeshData& mesh, const glm::vec4& color );
std::vector<int> ControllerTextureSlotsForHover( const ControllerMeshData& mesh, int hoveredRegion );
bool UploadControllerMesh( const ControllerMeshData& mesh, const std::vector<int>& slots, ControllerGpu& gpu );
const std::map<int, ControllerRegionView>& ControllerViews();

} // namespace ms
