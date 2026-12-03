#pragma once

#include "multi_source_fusion/MultiSourceFusion.h"

#include <openssl/sha.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iomanip>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace multi_source_fusion::internal {

constexpr const char* kConfidenceConfigId = "paper_3_3_2_time_distance_v1";
constexpr const char* kMetadataRecordsBinaryMagicV1 = "MSF_META_RECORDS_BIN_V1\n";
constexpr std::uint32_t kMetaHasTObs = 1u << 0;
constexpr std::uint32_t kMetaHasTObsRaw = 1u << 1;
constexpr std::uint32_t kMetaHasTObsAligned = 1u << 2;
constexpr std::uint32_t kMetaHasCDist = 1u << 3;
constexpr std::uint32_t kMetaHasCTime = 1u << 4;
constexpr std::uint32_t kMetaHasBoundaryRefine = 1u << 5;
constexpr std::uint32_t kMetaBoundaryRefine = 1u << 6;
constexpr std::uint32_t kMetaHasRegionId = 1u << 7;

inline std::string requireString(const YAML::Node& node, const std::string& path) {
    if (!node) throw std::runtime_error("missing config field: " + path);
    return node.as<std::string>();
}

inline double getDouble(const YAML::Node& node, double default_value) {
    return node ? node.as<double>() : default_value;
}

inline int getInt(const YAML::Node& node, int default_value) {
    return node ? node.as<int>() : default_value;
}

inline std::string getString(const YAML::Node& node, const std::string& default_value) {
    return node ? node.as<std::string>() : default_value;
}

inline std::filesystem::path getPath(const YAML::Node& node) {
    return node ? std::filesystem::path(node.as<std::string>()) : std::filesystem::path();
}

inline std::string jsonCompact(const Json::Value& value) {
    Json::StreamWriterBuilder builder;
    builder["indentation"] = "";
    builder["precision"] = 17;
    std::unique_ptr<Json::StreamWriter> writer(builder.newStreamWriter());
    std::ostringstream out;
    writer->write(value, &out);
    return out.str();
}

inline std::string sha256Hex(const std::string& input) {
    std::array<unsigned char, SHA256_DIGEST_LENGTH> hash{};
    SHA256(reinterpret_cast<const unsigned char*>(input.data()), input.size(), hash.data());
    std::ostringstream out;
    out << "sha256:";
    for (const auto byte : hash) {
        out << std::hex << std::setw(2) << std::setfill('0')
            << static_cast<int>(byte);
    }
    return out.str();
}

inline double clamp(double value, double low, double high) {
    return std::max(low, std::min(high, value));
}

inline std::vector<std::string> splitWords(const std::string& line) {
    std::istringstream in(line);
    std::vector<std::string> words;
    std::string word;
    while (in >> word) words.push_back(word);
    return words;
}

inline double requireJsonDouble(
    const Json::Value& root,
    const std::string& key,
    const std::string& context) {
    if (!root.isMember(key)) {
        throw std::runtime_error(context + " missing JSON field: " + key);
    }
    return root[key].asDouble();
}

inline VoxelKey parseVoxelKey(const Json::Value& record, const std::string& context) {
    if (!record.isMember("voxel_i") || !record.isMember("voxel_j") ||
        !record.isMember("voxel_k")) {
        throw std::runtime_error(context + " missing voxel_i/voxel_j/voxel_k");
    }
    return {
        record["voxel_i"].asInt(),
        record["voxel_j"].asInt(),
        record["voxel_k"].asInt()};
}

inline PointXYZ pointFromJson(const Json::Value& value, const std::string& context) {
    return {
        requireJsonDouble(value, "x", context),
        requireJsonDouble(value, "y", context),
        requireJsonDouble(value, "z", context)};
}

struct ObservationSummary {
    VoxelKey voxel;
    PointXYZ observed;
    double t_obs{0.0};
    double t_obs_raw{0.0};
    double t_obs_aligned{0.0};
    PointXYZ lidar_pose;
    double distance{0.0};
    double c_dist{0.0};
    double c_time{0.0};
    double c_point{0.0};
    bool valid{false};
};

struct CellKey {
    int a{0};
    int b{0};
    bool operator==(const CellKey& other) const { return a == other.a && b == other.b; }
};

struct CellKeyHash {
    std::size_t operator()(const CellKey& key) const {
        return (static_cast<std::size_t>(static_cast<std::uint32_t>(key.a)) << 32) ^
               static_cast<std::uint32_t>(key.b);
    }
};

inline CellKey supportCell(const VoxelKey& voxel, const std::string& height_axis, int cell_voxels) {
    int u = 0;
    int v = 0;
    if (height_axis == "z" || height_axis == "-z") {
        u = voxel.x;
        v = voxel.y;
    } else if (height_axis == "y" || height_axis == "-y") {
        u = voxel.x;
        v = voxel.z;
    } else if (height_axis == "x" || height_axis == "-x") {
        u = voxel.y;
        v = voxel.z;
    } else {
        throw std::runtime_error("unknown height_axis: " + height_axis);
    }
    return {
        static_cast<int>(std::floor(static_cast<double>(u) / cell_voxels)),
        static_cast<int>(std::floor(static_cast<double>(v) / cell_voxels))};
}

inline bool parseJsonLine(const std::string& line, Json::Value& value, std::string& error) {
    Json::CharReaderBuilder builder;
    std::unique_ptr<Json::CharReader> reader(builder.newCharReader());
    return reader->parse(line.data(), line.data() + line.size(), &value, &error);
}

inline std::string outputFileNameFor(const std::filesystem::path& target) {
    return target.filename().string();
}

inline std::filesystem::path stagePathFor(
    const std::filesystem::path& tmp_dir,
    std::size_t index,
    const std::filesystem::path& target) {
    return tmp_dir / (std::to_string(index) + "_" + outputFileNameFor(target));
}

inline std::uint64_t nowNanos() {
    return static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count());
}

inline std::filesystem::path commonPublishParent(const FusionConfig& config) {
    if (!config.fusion_report.empty()) return config.fusion_report.parent_path();
    if (!config.fused_added_points.empty()) return config.fused_added_points.parent_path();
    return std::filesystem::current_path();
}

} // namespace multi_source_fusion::internal
