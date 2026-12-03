#include "multi_source_fusion/MultiSourceFusion.h"

#include "map_update/metadata/JsonFile.h"
#include "multi_source_fusion/internal/Utils.h"

#include <cmath>
#include <stdexcept>

namespace multi_source_fusion {

std::string VoxelKey::str() const {
    return std::to_string(x) + "_" + std::to_string(y) + "_" + std::to_string(z);
}

std::size_t VoxelKeyHash::operator()(const VoxelKey& key) const {
    std::size_t seed = 1469598103934665603ULL;
    auto mix = [&](int value) {
        seed ^= static_cast<std::uint32_t>(value);
        seed *= 1099511628211ULL;
    };
    mix(key.x);
    mix(key.y);
    mix(key.z);
    return seed;
}

VoxelKey CoordinateContract::worldToVoxel(const PointXYZ& point) const {
    const auto coord = transform.worldToVoxel(point.x, point.y, point.z);
    return {coord.x(), coord.y(), coord.z()};
}

PointXYZ CoordinateContract::voxelToWorld(const VoxelKey& voxel) const {
    const auto world = transform.voxelToWorld(openvdb::Coord(voxel.x, voxel.y, voxel.z));
    return {world.x(), world.y(), world.z()};
}

Json::Value readJsonFile(const std::filesystem::path& path) {
    Json::Value root;
    std::string error;
    if (!map_update::JsonFile::read(path.string(), root, error)) {
        throw std::runtime_error(error);
    }
    return root;
}

void writeJsonFileAtomic(const std::filesystem::path& path, const Json::Value& root) {
    std::string error;
    if (!map_update::JsonFile::writeAtomic(path.string(), root, error)) {
        throw std::runtime_error(error);
    }
}

CoordinateContract loadCoordinateContract(const std::filesystem::path& metadata_path) {
    const Json::Value metadata = readJsonFile(metadata_path);
    const Json::Value& coordinate = metadata["coordinate"];
    const auto require = [&](const std::string& key, const std::string& expected) {
        const std::string actual = coordinate.get(key, "").asString();
        if (actual != expected) {
            throw std::runtime_error(
                "metadata coordinate." + key + " must be " + expected +
                ", got " + actual + ": " + metadata_path.string());
        }
    };
    require("mode", "openvdb_transform");
    require("origin_semantic", "world_position_of_index_0_center");
    require("voxel_index_rule", "nearest_integer_center");
    require("half_voxel_tie_rule", "toward_positive_index");
    CoordinateContract contract;
    contract.voxel_size = metadata.get("voxel_size", 0.0).asDouble();
    contract.origin_x = coordinate.get("origin_x", 0.0).asDouble();
    contract.origin_y = coordinate.get("origin_y", 0.0).asDouble();
    contract.origin_z = coordinate.get("origin_z", 0.0).asDouble();
    if (!std::isfinite(contract.voxel_size) || contract.voxel_size <= 0.0) {
        throw std::runtime_error("metadata voxel_size must be positive: " + metadata_path.string());
    }
    contract.coordinate = coordinate;
    const Json::Value& matrix = coordinate["index_to_world_matrix"];
    if (!matrix.isArray() || matrix.size() != 4) {
        throw std::runtime_error("metadata index_to_world_matrix must be 4x4: " + metadata_path.string());
    }
    const double expected[4][4] = {
        {contract.voxel_size, 0.0, 0.0, contract.origin_x},
        {0.0, contract.voxel_size, 0.0, contract.origin_y},
        {0.0, 0.0, contract.voxel_size, contract.origin_z},
        {0.0, 0.0, 0.0, 1.0}};
    for (Json::ArrayIndex row = 0; row < 4; ++row) {
        if (!matrix[row].isArray() || matrix[row].size() != 4) {
            throw std::runtime_error("metadata index_to_world_matrix must be 4x4: " + metadata_path.string());
        }
        for (Json::ArrayIndex col = 0; col < 4; ++col) {
            if (std::abs(matrix[row][col].asDouble() - expected[row][col]) > 1e-12) {
                throw std::runtime_error(
                    "metadata index_to_world_matrix does not match origin/voxel_size: " +
                    metadata_path.string());
            }
        }
    }
    Json::Value payload;
    payload["voxel_size"] = contract.voxel_size;
    payload["coordinate"]["mode"] = coordinate["mode"];
    payload["coordinate"]["origin_semantic"] = coordinate["origin_semantic"];
    payload["coordinate"]["voxel_index_rule"] = coordinate["voxel_index_rule"];
    payload["coordinate"]["half_voxel_tie_rule"] = coordinate["half_voxel_tie_rule"];
    payload["coordinate"]["origin_x"] = contract.origin_x;
    payload["coordinate"]["origin_y"] = contract.origin_y;
    payload["coordinate"]["origin_z"] = contract.origin_z;
    payload["coordinate"]["index_to_world_matrix"] = coordinate["index_to_world_matrix"];
    contract.hash = internal::sha256Hex(internal::jsonCompact(payload));
    contract.transform = initial_vdb_builder::CoordinateTransform(
        contract.origin_x, contract.origin_y, contract.origin_z, contract.voxel_size);
    return contract;
}

} // namespace multi_source_fusion
