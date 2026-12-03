#pragma once

#include "initial_vdb_builder/point/RawPoint.h"

#include <functional>
#include <string>

namespace initial_vdb_builder {

class IPointReader {
public:
    virtual ~IPointReader() = default;
    virtual bool open(const std::string& path) = 0;
    virtual bool readNext(RawPoint& point) = 0;
    virtual void close() = 0;
    virtual std::string formatName() const = 0;
    virtual std::string lastError() const { return {}; }
    virtual bool streamPoints(const std::string& path, const std::function<bool(const RawPoint&)>& on_point) {
        if (!open(path)) return false;
        RawPoint point;
        while (readNext(point)) {
            if (!on_point(point)) {
                close();
                return false;
            }
        }
        close();
        return true;
    }
};

} // namespace initial_vdb_builder
