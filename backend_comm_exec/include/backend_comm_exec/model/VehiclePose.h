#pragma once

#include <string>

namespace backend_comm_exec {

struct VehiclePose {
    std::string vehicle_id;
    std::string frame_id = "map";
    double timestamp = 0.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    std::string source = "unknown";
};

} // namespace backend_comm_exec
