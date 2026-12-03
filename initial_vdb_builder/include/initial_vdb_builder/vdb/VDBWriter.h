#pragma once

#include <openvdb/openvdb.h>

#include <string>
#include <vector>

namespace initial_vdb_builder {

class VDBWriter {
public:
    bool write(const std::string& path, const std::vector<openvdb::GridBase::Ptr>& grids);
};

} // namespace initial_vdb_builder

