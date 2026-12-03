#pragma once

#include <cstdint>

namespace initial_vdb_builder {

struct VoxelKey {
    int64_t x{0};
    int64_t y{0};
    int64_t z{0};
    bool operator==(const VoxelKey& other) const { return x == other.x && y == other.y && z == other.z; }
};

} // namespace initial_vdb_builder

