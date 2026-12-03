#pragma once

#include <cstdint>

namespace initial_vdb_builder {

struct TileKey2D {
    int64_t x{0};
    int64_t y{0};
    bool operator==(const TileKey2D& other) const { return x == other.x && y == other.y; }
    bool operator<(const TileKey2D& other) const { return x == other.x ? y < other.y : x < other.x; }
};

} // namespace initial_vdb_builder

