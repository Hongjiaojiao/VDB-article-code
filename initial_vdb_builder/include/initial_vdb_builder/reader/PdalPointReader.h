#pragma once

#include "initial_vdb_builder/point/IPointReader.h"

#ifdef INITIAL_VDB_BUILDER_WITH_PDAL
#include <pdal/PointTable.hpp>
#include <pdal/PointView.hpp>
#include <pdal/Options.hpp>
#include <pdal/Stage.hpp>
#include <pdal/StageFactory.hpp>
#include <pdal/filters/StreamCallbackFilter.hpp>
#endif

#include <memory>
#include <string>

namespace initial_vdb_builder {

class PdalPointReader : public IPointReader {
public:
    explicit PdalPointReader(std::string format);
    bool open(const std::string& path) override;
    bool readNext(RawPoint& point) override;
    void close() override;
    std::string formatName() const override;
    std::string lastError() const override;
    bool streamPoints(const std::string& path, const std::function<bool(const RawPoint&)>& on_point) override;

private:
    std::string stageName() const;

    std::string format_;
    std::string last_error_;
#ifdef INITIAL_VDB_BUILDER_WITH_PDAL
    pdal::StageFactory factory_;
    pdal::Stage* reader_{nullptr};
    pdal::PointTable table_;
    pdal::PointViewPtr view_;
    pdal::PointId next_id_{0};
#endif
};

} // namespace initial_vdb_builder
