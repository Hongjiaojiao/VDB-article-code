#include "TestQueryHelpers.h"

#include "vdb_query/vehicle_pose/VehiclePoseProvider.h"

#include <cassert>

int main() {
    vdb_query::VehiclePose manual;
    manual.x = 1.0;
    manual.y = 2.0;
    manual.z = 3.0;
    manual.frame_id = "map";
    vdb_query::ManualVehiclePoseProvider manual_provider(manual);
    vdb_query::VehiclePose got;
    assert(manual_provider.getPose(got));
    assert(got.source == "manual");
    assert(got.x == 1.0 && got.y == 2.0 && got.z == 3.0);

    const auto dir = query_test_helpers::tempDir("pose_provider");
    const auto pose_path = dir / "pose.json";
    query_test_helpers::writeText(
        pose_path,
        "{\n"
        "  \"frame_id\": \"map\",\n"
        "  \"timestamp\": 123.0,\n"
        "  \"x\": 4.0,\n"
        "  \"y\": 5.0,\n"
        "  \"z\": 6.0,\n"
        "  \"yaw\": 0.7\n"
        "}\n");
    vdb_query::JsonVehiclePoseProvider json_provider(pose_path.string());
    assert(json_provider.getPose(got));
    assert(got.source == "pose_json");
    assert(got.x == 4.0 && got.y == 5.0 && got.z == 6.0);
    assert(got.yaw == 0.7);
}
