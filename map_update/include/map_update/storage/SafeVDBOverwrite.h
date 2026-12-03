#pragma once

#include <openvdb/openvdb.h>

#include <string>
#include <vector>

namespace map_update {

class SafeVDBOverwrite {
public:
    bool writeAndReplace(
        const std::string& target_path,
        const std::vector<openvdb::GridBase::Ptr>& grids,
        bool backup_before_overwrite);

    const std::string& lastError() const { return last_error_; }

private:
    std::string last_error_;
};

} // namespace map_update
