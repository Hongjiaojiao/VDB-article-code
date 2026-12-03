#include "TestQueryHelpers.h"

#include "initial_vdb_builder/spatial/CoordinateTransform.h"
#include "initial_vdb_builder/spatial/TilePartitioner2D.h"
#include "map_update/metadata/ManifestReader.h"
#include "vdb_query/planner/QueryPlanners.h"

#include <cassert>

int main() {
    const auto dir = query_test_helpers::tempDir("planners");
    const auto metadata = query_test_helpers::metadata();
    const auto version_dir = dir / metadata.map_id / "versions" / metadata.version_id;
    std::filesystem::create_directories(version_dir / "tiles");
    query_test_helpers::writeVersionJson(version_dir, metadata, 3);

    map_update::MapManifest manifest;
    assert(map_update::ManifestReader().read(
        (version_dir / "manifest.json").string(), manifest).ok);
    initial_vdb_builder::CoordinateTransform transform(0, 0, 0, 1.0);
    initial_vdb_builder::TilePartitioner2D partitioner(1.0, 10.0, 10.0);

    const auto global =
        vdb_query::GlobalQueryPlanner().plan(manifest, version_dir);
    assert(global.tasks.size() == 3);

    vdb_query::XYRange range;
    range.enabled = true;
    range.min_x = 0.0;
    range.max_x = 9.0;
    range.min_y = 0.0;
    range.max_y = 9.0;
    const auto local = vdb_query::LocalXYQueryPlanner().plan(
        range, manifest, version_dir, transform, partitioner);
    assert(local.tasks.size() == 1);
    assert(local.tasks[0].tile_key.x == 0 && local.tasks[0].tile_key.y == 0);

    const auto tile_plan = vdb_query::TileQueryPlanner().plan(
        {{0, 0}, {5, 0}}, manifest, version_dir);
    assert(tile_plan.tasks.size() == 1);
    assert(tile_plan.invalid_tile_keys == 1);

    vdb_query::VehiclePose pose;
    pose.x = 10.0;
    pose.y = 0.0;
    const auto prior = vdb_query::LocalPriorMapPlanner().plan(
        pose, 10.0, manifest, version_dir, transform, partitioner);
    assert(prior.xy_range.min_x == 0.0);
    assert(prior.xy_range.max_x == 20.0);
    assert(prior.circle_range.enabled);
    assert(!prior.tasks.empty());
}
