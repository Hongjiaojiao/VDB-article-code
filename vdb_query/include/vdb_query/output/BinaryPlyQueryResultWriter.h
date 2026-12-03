#pragma once

#include "vdb_query/model/QueryTypes.h"

#include <fstream>
#include <cstdint>
#include <string>
#include <vector>

namespace vdb_query {

class BinaryPlyQueryResultWriter {
public:
    bool write(const std::string& path, const std::vector<QueryResultPoint>& points);
    bool open(const std::string& path, uint64_t vertex_count);
    bool openUnknownCount(const std::string& path);
    bool writePoint(const QueryResultPoint& point);
    bool close();
    uint64_t writtenVertexCount() const { return written_vertex_count_; }
    const std::string& lastError() const { return last_error_; }

private:
    bool openImpl(const std::string& path, const uint64_t* vertex_count);
    bool flushBuffer();
    bool patchVertexCount();

    std::ofstream stream_;
    std::streampos vertex_count_position_{-1};
    uint64_t written_vertex_count_{0};
    bool patch_vertex_count_{false};
    std::string path_;
    std::string last_error_;
    std::vector<std::uint8_t> point_buffer_;
};

} // namespace vdb_query
