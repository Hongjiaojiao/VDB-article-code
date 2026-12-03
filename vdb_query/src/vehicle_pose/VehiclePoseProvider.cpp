#include "vdb_query/vehicle_pose/VehiclePoseProvider.h"

#include "map_update/metadata/JsonFile.h"

#include <utility>

namespace vdb_query {

ManualVehiclePoseProvider::ManualVehiclePoseProvider(VehiclePose pose)
    : pose_(std::move(pose)) {
    pose_.source = "manual";
}

bool ManualVehiclePoseProvider::getPose(VehiclePose& pose) {
    last_error_.clear();
    pose = pose_;
    return true;
}

JsonVehiclePoseProvider::JsonVehiclePoseProvider(std::string path)
    : path_(std::move(path)) {}

bool JsonVehiclePoseProvider::getPose(VehiclePose& pose) {
    last_error_.clear();
    Json::Value root;
    std::string error;
    if (!map_update::JsonFile::read(path_, root, error)) {
        last_error_ = error;
        return false;
    }
    pose.source = "pose_json";
    pose.frame_id = root.get("frame_id", "map").asString();
    pose.timestamp = root.get("timestamp", 0.0).asDouble();
    pose.x = root.get("x", 0.0).asDouble();
    pose.y = root.get("y", 0.0).asDouble();
    pose.z = root.get("z", 0.0).asDouble();
    pose.yaw = root.get("yaw", 0.0).asDouble();
    return true;
}

} // namespace vdb_query
