#include "map_update/vdb_update/TileStateUpdater.h"

#include <cassert>
#include <cmath>
#include <limits>

int main() {
    map_update::VDBPointRecord active;
    active.voxel_coord = {1, 1, 1};
    active.time_begin = 100;
    std::vector<map_update::VDBPointRecord> records{active};
    auto result = map_update::TileStateUpdater().updateTileRecords(
        records, {{1, 1, 1}}, {}, 200);
    assert(result.success);
    assert(records[0].time_end == 200);
    assert(result.statistics.closed_records == 1);

    map_update::VDBPointRecord inactive = active;
    inactive.voxel_coord = {2, 2, 2};
    inactive.time_end = 150;
    records = {inactive};
    result = map_update::TileStateUpdater().updateTileRecords(
        records, {{2, 2, 2}}, {}, 200);
    assert(result.statistics.removed_latest_not_active_points == 1);
}
