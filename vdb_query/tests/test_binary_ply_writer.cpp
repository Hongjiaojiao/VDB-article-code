#include "vdb_query/output/BinaryPlyQueryResultWriter.h"

#include <cassert>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace {

struct PlyPoint {
    float x;
    float y;
    float z;
    std::uint8_t r;
    std::uint8_t g;
    std::uint8_t b;

    bool operator==(const PlyPoint& other) const {
        return x == other.x && y == other.y && z == other.z &&
               r == other.r && g == other.g && b == other.b;
    }
};

std::vector<PlyPoint> readBody(const std::filesystem::path& path) {
    std::ifstream in(path, std::ios::binary);
    std::string line;
    while (std::getline(in, line)) {
        if (line == "end_header") break;
    }
    std::vector<PlyPoint> values;
    PlyPoint point{};
    while (in.read(reinterpret_cast<char*>(&point.x), sizeof(float))) {
        assert(in.read(reinterpret_cast<char*>(&point.y), sizeof(float)));
        assert(in.read(reinterpret_cast<char*>(&point.z), sizeof(float)));
        assert(in.read(reinterpret_cast<char*>(&point.r), 1));
        assert(in.read(reinterpret_cast<char*>(&point.g), 1));
        assert(in.read(reinterpret_cast<char*>(&point.b), 1));
        values.push_back(point);
    }
    return values;
}

std::string readHeader(const std::filesystem::path& path) {
    std::ifstream in(path, std::ios::binary);
    std::string header;
    std::string line;
    while (std::getline(in, line)) {
        header += line + "\n";
        if (line == "end_header") break;
    }
    return header;
}

} // namespace

int main() {
    const auto root = std::filesystem::temp_directory_path() / "vdb_query_ply_writer";
    const auto path = root / "out.ply";
    std::filesystem::remove_all(root);

    std::vector<vdb_query::QueryResultPoint> points(2);
    points[0] = {1.0f, 2.0f, 3.0f, 10, 20, 30};
    points[1] = {4.0f, 5.0f, 6.0f, 200, 210, 220};
    const std::vector<PlyPoint> expected{
        {1.0f, 2.0f, 3.0f, 10, 20, 30},
        {4.0f, 5.0f, 6.0f, 200, 210, 220}};

    vdb_query::BinaryPlyQueryResultWriter writer;
    assert(writer.write(path.string(), points));
    const std::string header = readHeader(path);
    assert(header.find("format binary_little_endian 1.0") != std::string::npos);
    assert(header.find("element vertex 2") != std::string::npos);
    assert(header.find("property float x") != std::string::npos);
    assert(header.find("property uchar red") != std::string::npos);
    assert(header.find("property uchar green") != std::string::npos);
    assert(header.find("property uchar blue") != std::string::npos);
    assert(readBody(path) == expected);

    const auto stream_path = root / "stream_out.ply";
    vdb_query::BinaryPlyQueryResultWriter stream_writer;
    assert(stream_writer.open(stream_path.string(), points.size()));
    for (const auto& point : points) assert(stream_writer.writePoint(point));
    assert(stream_writer.close());
    assert(readBody(stream_path) == expected);

    const auto unknown_count_path = root / "unknown_count.ply";
    vdb_query::BinaryPlyQueryResultWriter unknown_count_writer;
    assert(unknown_count_writer.openUnknownCount(unknown_count_path.string()));
    for (const auto& point : points) assert(unknown_count_writer.writePoint(point));
    assert(unknown_count_writer.writtenVertexCount() == points.size());
    assert(unknown_count_writer.close());
    assert(readHeader(unknown_count_path).find("element vertex 2") != std::string::npos);
    assert(readBody(unknown_count_path) == expected);

    const auto empty_path = root / "empty_unknown_count.ply";
    vdb_query::BinaryPlyQueryResultWriter empty_writer;
    assert(empty_writer.openUnknownCount(empty_path.string()));
    assert(empty_writer.close());
    assert(readHeader(empty_path).find("element vertex 0") != std::string::npos);
    assert(readBody(empty_path).empty());

    const auto first_path = root / "first_reopen.ply";
    const auto second_path = root / "second_reopen.ply";
    vdb_query::BinaryPlyQueryResultWriter reopen_writer;
    assert(reopen_writer.openUnknownCount(first_path.string()));
    assert(reopen_writer.writePoint(points[0]));
    assert(reopen_writer.open(second_path.string(), 1));
    assert(reopen_writer.writePoint(points[1]));
    assert(reopen_writer.close());
    assert(readBody(first_path) == std::vector<PlyPoint>({expected[0]}));
    assert(readBody(second_path) == std::vector<PlyPoint>({expected[1]}));
}
