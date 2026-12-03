#pragma once

#include <string>
#include <vector>

namespace map_update {

struct MapUpdateConfig {
    std::string map_id;
    std::string version_id;
    std::string vdb_database_root;
    std::string added_points_path;
    std::string removed_points_path;
    std::vector<std::string> added_points_paths;
    std::vector<std::string> removed_points_paths;
    std::string input_format{"auto"};
    std::string update_time_mode{"now"};
    double update_time{0.0};
    bool overwrite_original{true};
    bool backup_before_overwrite{true};
    std::string out_of_range_policy{"ignore_and_report"};
    std::string removed_no_active_latest_policy{"ignore_and_report"};
    std::string added_active_latest_exists_policy{"ignore_and_report"};
    bool enable_attribute_compression{true};
};

} // namespace map_update
