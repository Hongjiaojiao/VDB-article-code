#include "multi_source_fusion/MultiSourceFusion.h"

#include "multi_source_fusion/internal/Utils.h"

#include <algorithm>
#include <cstring>
#include <fstream>
#include <map>
#include <stdexcept>

namespace multi_source_fusion {

std::vector<PointXYZ> readPcdXYZ(const std::filesystem::path& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) throw std::runtime_error("failed to open PCD: " + path.string());
    std::map<std::string, std::vector<std::string>> header;
    std::string line;
    std::streampos data_pos{};
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty() || line[0] == '#') continue;
        const auto words = internal::splitWords(line);
        if (words.empty()) continue;
        if (words[0] == "DATA") {
            if (words.size() < 2) throw std::runtime_error("PCD DATA mode missing: " + path.string());
            header["DATA"] = {words[1]};
            data_pos = in.tellg();
            break;
        }
        header[words[0]] = std::vector<std::string>(words.begin() + 1, words.end());
    }
    if (!header.count("DATA")) throw std::runtime_error("PCD DATA line missing: " + path.string());
    const auto fields = header["FIELDS"];
    auto find_field = [&](const std::string& name) {
        const auto it = std::find(fields.begin(), fields.end(), name);
        if (it == fields.end()) throw std::runtime_error("PCD missing field " + name + ": " + path.string());
        return static_cast<std::size_t>(std::distance(fields.begin(), it));
    };
    const std::size_t x_index = find_field("x");
    const std::size_t y_index = find_field("y");
    const std::size_t z_index = find_field("z");
    std::vector<int> sizes(fields.size(), 4);
    std::vector<std::string> types(fields.size(), "F");
    std::vector<int> counts(fields.size(), 1);
    if (header.count("SIZE")) {
        for (std::size_t i = 0; i < header["SIZE"].size() && i < sizes.size(); ++i) sizes[i] = std::stoi(header["SIZE"][i]);
    }
    if (header.count("TYPE")) {
        for (std::size_t i = 0; i < header["TYPE"].size() && i < types.size(); ++i) types[i] = header["TYPE"][i];
    }
    if (header.count("COUNT")) {
        for (std::size_t i = 0; i < header["COUNT"].size() && i < counts.size(); ++i) counts[i] = std::stoi(header["COUNT"][i]);
    }
    if (counts[x_index] != 1 || counts[y_index] != 1 || counts[z_index] != 1 ||
        sizes[x_index] != 4 || sizes[y_index] != 4 || sizes[z_index] != 4 ||
        types[x_index] != "F" || types[y_index] != "F" || types[z_index] != "F") {
        throw std::runtime_error("PCD x/y/z must be float32 count=1: " + path.string());
    }
    std::uint64_t point_count = 0;
    if (header.count("POINTS") && !header["POINTS"].empty()) {
        point_count = std::stoull(header["POINTS"][0]);
    } else {
        const auto width = header.count("WIDTH") ? std::stoull(header["WIDTH"][0]) : 0ULL;
        const auto height = header.count("HEIGHT") ? std::stoull(header["HEIGHT"][0]) : 1ULL;
        point_count = width * height;
    }
    std::vector<std::size_t> offsets(fields.size(), 0);
    std::size_t step = 0;
    for (std::size_t i = 0; i < fields.size(); ++i) {
        offsets[i] = step;
        step += static_cast<std::size_t>(sizes[i] * counts[i]);
    }
    std::vector<PointXYZ> points;
    points.reserve(static_cast<std::size_t>(point_count));
    const std::string mode = header["DATA"][0];
    if (mode == "binary") {
        in.clear();
        in.seekg(data_pos);
        std::vector<char> data(step);
        for (std::uint64_t n = 0; n < point_count; ++n) {
            in.read(data.data(), static_cast<std::streamsize>(step));
            if (!in) throw std::runtime_error("PCD binary payload too short: " + path.string());
            float x = 0.0F, y = 0.0F, z = 0.0F;
            std::memcpy(&x, data.data() + offsets[x_index], sizeof(float));
            std::memcpy(&y, data.data() + offsets[y_index], sizeof(float));
            std::memcpy(&z, data.data() + offsets[z_index], sizeof(float));
            points.push_back({x, y, z});
        }
    } else if (mode == "ascii") {
        std::string row;
        while (std::getline(in, row)) {
            if (row.empty()) continue;
            const auto words = internal::splitWords(row);
            if (words.size() < fields.size()) {
                throw std::runtime_error("PCD ascii row has too few fields: " + path.string());
            }
            points.push_back({std::stod(words[x_index]), std::stod(words[y_index]), std::stod(words[z_index])});
        }
        if (points.size() != point_count) {
            throw std::runtime_error("PCD ascii POINTS count mismatch: " + path.string());
        }
    } else {
        throw std::runtime_error("unsupported PCD DATA mode: " + mode + " in " + path.string());
    }
    return points;
}

void writePcdXYZ(const std::filesystem::path& path, const std::vector<PointXYZ>& points) {
    std::error_code ec;
    std::filesystem::create_directories(path.parent_path(), ec);
    std::ofstream out(path, std::ios::binary);
    if (!out) throw std::runtime_error("failed to open PCD for write: " + path.string());
    out << "# .PCD v0.7 - Point Cloud Data file format\n"
        << "VERSION 0.7\n"
        << "FIELDS x y z\n"
        << "SIZE 4 4 4\n"
        << "TYPE F F F\n"
        << "COUNT 1 1 1\n"
        << "WIDTH " << points.size() << "\n"
        << "HEIGHT 1\n"
        << "VIEWPOINT 0 0 0 1 0 0 0\n"
        << "POINTS " << points.size() << "\n"
        << "DATA binary\n";
    for (const auto& point : points) {
        const float x = static_cast<float>(point.x);
        const float y = static_cast<float>(point.y);
        const float z = static_cast<float>(point.z);
        out.write(reinterpret_cast<const char*>(&x), sizeof(float));
        out.write(reinterpret_cast<const char*>(&y), sizeof(float));
        out.write(reinterpret_cast<const char*>(&z), sizeof(float));
    }
    if (!out) throw std::runtime_error("failed to write PCD: " + path.string());
}

std::vector<std::string> pcdVoxelKeys(
    const std::vector<PointXYZ>& points,
    const CoordinateContract& contract,
    const std::string& context) {
    std::vector<std::string> keys;
    keys.reserve(points.size());
    std::map<std::string, int> counts;
    for (const auto& point : points) {
        const auto key = contract.worldToVoxel(point).str();
        keys.push_back(key);
        const int count = ++counts[key];
        if (count > 1) {
            throw std::runtime_error("duplicate PCD voxel_key in " + context + ": " + key);
        }
    }
    return keys;
}

} // namespace multi_source_fusion
