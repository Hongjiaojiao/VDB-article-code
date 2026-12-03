#include "map_update/vdb_update/TileStateUpdater.h"

#include <cassert>
#include <cmath>

int main() {
    std::vector<map_update::VDBPointRecord> records;
    auto result = map_update::TileStateUpdater().updateTileRecords(
        records, {}, {{{1, 1, 1}, 10, 20, 30}}, 200);
    assert(result.statistics.added_records == 1);
    assert(records.size() == 1 && std::isinf(records[0].time_end));
    assert(records[0].rgb_r == 10 && records[0].rgb_g == 20 &&
           records[0].rgb_b == 30);

    records[0].time_begin = 100;
    records[0].time_end = 150;
    result = map_update::TileStateUpdater().updateTileRecords(
        records, {}, {{{1, 1, 1}, 40, 50, 60}}, 200);
    assert(result.statistics.added_records == 1);
    assert(records.size() == 2);

    result = map_update::TileStateUpdater().updateTileRecords(
        records, {}, {{{1, 1, 1}, 70, 80, 90}}, 300);
    assert(result.statistics.added_active_latest_exists_points == 1);
}
