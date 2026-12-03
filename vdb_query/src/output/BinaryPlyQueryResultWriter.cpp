#include "vdb_query/output/BinaryPlyQueryResultWriter.h"

#include <filesystem>
#include <cstring>

namespace vdb_query {
namespace {

constexpr std::size_t kPointRecordBytes = sizeof(float) * 3 + 3;
constexpr std::size_t kBufferedPointCount = 16384;
constexpr std::size_t kBufferedByteCount = kBufferedPointCount * kPointRecordBytes;
constexpr std::size_t kVertexCountFieldWidth = 20;

} // namespace

bool BinaryPlyQueryResultWriter::write(
    const std::string& path,
    const std::vector<QueryResultPoint>& points) {
    if (!open(path, points.size())) return false;
    for (const auto& point : points) {
        if (!writePoint(point)) return false;
    }
    return close();
}

bool BinaryPlyQueryResultWriter::open(
    const std::string& path,
    uint64_t vertex_count) {
    return openImpl(path, &vertex_count);
}

bool BinaryPlyQueryResultWriter::openUnknownCount(const std::string& path) {
    return openImpl(path, nullptr);
}

bool BinaryPlyQueryResultWriter::openImpl(
    const std::string& path,
    const uint64_t* vertex_count) {
    last_error_.clear();
    if (stream_.is_open() && !close()) return false;
    stream_.clear();
    path_ = path;
    vertex_count_position_ = std::streampos(-1);
    written_vertex_count_ = 0;
    patch_vertex_count_ = vertex_count == nullptr;
    point_buffer_.clear();
    point_buffer_.reserve(kBufferedByteCount);
    const std::filesystem::path output(path);
    if (!output.parent_path().empty()) {
        std::error_code ec;
        std::filesystem::create_directories(output.parent_path(), ec);
        if (ec) {
            last_error_ = "failed to create output directory: " +
                output.parent_path().string() + ": " + ec.message();
            return false;
        }
    }
    stream_.open(output, std::ios::binary);
    if (!stream_) {
        last_error_ = "failed to create PLY: " + path;
        return false;
    }
    stream_ << "ply\n"
           << "format binary_little_endian 1.0\n"
           << "element vertex ";
    if (vertex_count) {
        stream_ << *vertex_count;
    } else {
        vertex_count_position_ = stream_.tellp();
        stream_ << std::string(kVertexCountFieldWidth, ' ');
    }
    stream_ << "\nproperty float x\n"
           << "property float y\n"
           << "property float z\n"
           << "property uchar red\n"
           << "property uchar green\n"
           << "property uchar blue\n"
           << "end_header\n";
    if (!stream_) {
        last_error_ = "failed while writing PLY header: " + path;
        return false;
    }
    return true;
}

bool BinaryPlyQueryResultWriter::writePoint(const QueryResultPoint& point) {
    if (!stream_) {
        last_error_ = "PLY stream is not open";
        return false;
    }
    const std::size_t offset = point_buffer_.size();
    point_buffer_.resize(offset + kPointRecordBytes);
    std::memcpy(point_buffer_.data() + offset, &point.x, sizeof(point.x));
    std::memcpy(point_buffer_.data() + offset + sizeof(float), &point.y, sizeof(point.y));
    std::memcpy(point_buffer_.data() + offset + sizeof(float) * 2, &point.z, sizeof(point.z));
    point_buffer_[offset + sizeof(float) * 3 + 0] = point.rgb_r;
    point_buffer_[offset + sizeof(float) * 3 + 1] = point.rgb_g;
    point_buffer_[offset + sizeof(float) * 3 + 2] = point.rgb_b;
    ++written_vertex_count_;
    if (point_buffer_.size() >= kBufferedByteCount && !flushBuffer()) return false;
    return true;
}

bool BinaryPlyQueryResultWriter::close() {
    if (!stream_.is_open()) return true;
    if (!flushBuffer()) return false;
    if (!patchVertexCount()) return false;
    stream_.close();
    if (!stream_) {
        last_error_ = "failed while closing PLY: " + path_;
        return false;
    }
    return true;
}

bool BinaryPlyQueryResultWriter::patchVertexCount() {
    if (!patch_vertex_count_) return true;
    const std::string count = std::to_string(written_vertex_count_);
    if (count.size() > kVertexCountFieldWidth ||
        vertex_count_position_ == std::streampos(-1)) {
        last_error_ = "failed to represent PLY vertex count: " + path_;
        return false;
    }
    stream_.seekp(vertex_count_position_);
    if (!stream_) {
        last_error_ = "failed to seek to PLY vertex count: " + path_;
        return false;
    }
    const std::string field = count +
        std::string(kVertexCountFieldWidth - count.size(), ' ');
    stream_.write(field.data(), static_cast<std::streamsize>(field.size()));
    if (!stream_) {
        last_error_ = "failed to finalize PLY vertex count: " + path_;
        return false;
    }
    patch_vertex_count_ = false;
    return true;
}

bool BinaryPlyQueryResultWriter::flushBuffer() {
    if (point_buffer_.empty()) return true;
    stream_.write(
        reinterpret_cast<const char*>(point_buffer_.data()),
        static_cast<std::streamsize>(point_buffer_.size()));
    point_buffer_.clear();
    if (!stream_) {
        last_error_ = "failed while writing PLY: " + path_;
        return false;
    }
    return true;
}

} // namespace vdb_query
