#pragma once

#include "vdb_query/model/QueryTypes.h"

namespace vdb_query {

class VehiclePoseProvider {
public:
    virtual ~VehiclePoseProvider() = default;
    virtual bool getPose(VehiclePose& pose) = 0;
    virtual const std::string& lastError() const = 0;
};

class ManualVehiclePoseProvider : public VehiclePoseProvider {
public:
    explicit ManualVehiclePoseProvider(VehiclePose pose);
    bool getPose(VehiclePose& pose) override;
    const std::string& lastError() const override { return last_error_; }

private:
    VehiclePose pose_;
    std::string last_error_;
};

class JsonVehiclePoseProvider : public VehiclePoseProvider {
public:
    explicit JsonVehiclePoseProvider(std::string path);
    bool getPose(VehiclePose& pose) override;
    const std::string& lastError() const override { return last_error_; }

private:
    std::string path_;
    std::string last_error_;
};

} // namespace vdb_query
