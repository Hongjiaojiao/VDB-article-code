#pragma once

#include "initial_vdb_builder/spatial/CoordinateTransform.h"
#include "initial_vdb_builder/spatial/TileKey2DHash.h"
#include "initial_vdb_builder/spatial/TilePartitioner2D.h"
#include "map_update/metadata/MapManifest.h"
#include "vdb_query/model/QueryTypes.h"

#include <filesystem>
#include <string>
#include <unordered_set>
#include <vector>

namespace vdb_query {

struct QueryPlan {
    bool ok{true};
    std::string message;
    std::vector<TileQueryTask> tasks;
    uint64_t invalid_tile_keys{0};
    XYRange xy_range;
    CircleRange circle_range;
    VehiclePose vehicle_pose;
};

class GlobalQueryPlanner {
public:
    QueryPlan plan(
        const map_update::MapManifest& manifest,
        const std::filesystem::path& version_dir) const;
};

class LocalXYQueryPlanner {
public:
    QueryPlan plan(
        const XYRange& range,
        const map_update::MapManifest& manifest,
        const std::filesystem::path& version_dir,
        const initial_vdb_builder::CoordinateTransform& transform,
        const initial_vdb_builder::TilePartitioner2D& partitioner) const;
};

class TileQueryPlanner {
public:
    QueryPlan plan(
        const std::vector<initial_vdb_builder::TileKey2D>& keys,
        const map_update::MapManifest& manifest,
        const std::filesystem::path& version_dir) const;
};

class LocalPriorMapPlanner {
public:
    QueryPlan plan(
        const VehiclePose& pose,
        double radius_meter,
        const map_update::MapManifest& manifest,
        const std::filesystem::path& version_dir,
        const initial_vdb_builder::CoordinateTransform& transform,
        const initial_vdb_builder::TilePartitioner2D& partitioner) const;
};

} // namespace vdb_query
