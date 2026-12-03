#include "multi_source_fusion/MultiSourceFusion.h"

#include "multi_source_fusion/internal/Utils.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <functional>
#include <limits>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>

namespace multi_source_fusion {
namespace {

namespace iu = internal;

struct RemovedCellEvidence {
    iu::CellKey cell;
    bool has_support{false};
    bool has_support_cell{false};
    iu::CellKey support_cell;
    int support_radius{-1};
    double support_height{0.0};
    Json::Value fields;
};

struct BinaryObservationRecordV2 {
    std::int32_t voxel_i;
    std::int32_t voxel_j;
    std::int32_t voxel_k;
    std::int32_t reserved;
    double x;
    double y;
    double z;
    double t_obs;
    double lidar_x;
    double lidar_y;
    double lidar_z;
    double distance;
};

struct ObservationAlignmentCounters {
    std::uint64_t before_alignment{0};
    std::uint64_t after_alignment{0};
    std::uint64_t truncated{0};
};

constexpr const char* kBinaryObservationMagicV2 = "MSF_OBS_BIN_V2\n";

double alignedObservationTime(
    const SourceMetadataBuildConfig& config,
    double raw_time) {
    return config.time_alignment_enabled
        ? raw_time + config.time_alignment_offset
        : raw_time;
}

iu::ObservationSummary observationFromFields(
    const VoxelKey& voxel,
    const PointXYZ& observed,
    double raw_time,
    const PointXYZ& lidar_pose,
    double distance,
    const SourceMetadataBuildConfig& config) {
    iu::ObservationSummary obs;
    obs.voxel = voxel;
    obs.observed = observed;
    obs.t_obs_raw = raw_time;
    if (!std::isfinite(obs.t_obs_raw)) {
        throw std::runtime_error("observation t_obs_raw is not finite");
    }
    obs.t_obs_aligned = alignedObservationTime(config, obs.t_obs_raw);
    obs.t_obs = obs.t_obs_aligned;
    obs.lidar_pose = lidar_pose;
    obs.distance = distance;
    if (!std::isfinite(obs.distance)) throw std::runtime_error("observation distance is not finite");
    if (obs.t_obs_aligned < config.T_start - 1e-9 ||
        obs.t_obs_aligned > config.T_end + 1e-9) {
        throw std::runtime_error("aligned observation time outside fusion window");
    }
    obs.c_time = std::exp(
        -(config.T_end - obs.t_obs_aligned) / config.lambda_time);
    obs.c_dist = std::exp(-obs.distance / config.lambda_distance);
    obs.c_point = obs.c_time * obs.c_dist;
    obs.valid = true;
    return obs;
}

iu::ObservationSummary observationFromBinary(
    const BinaryObservationRecordV2& record,
    const SourceMetadataBuildConfig& config) {
    return observationFromFields(
        {record.voxel_i, record.voxel_j, record.voxel_k},
        {record.x, record.y, record.z},
        record.t_obs,
        {record.lidar_x, record.lidar_y, record.lidar_z},
        record.distance,
        config);
}

iu::CellKey cellKeyFromJson(const Json::Value& root, const std::string& context) {
    if (root.isMember("cell_u") && root.isMember("cell_v")) {
        return {root["cell_u"].asInt(), root["cell_v"].asInt()};
    }
    if (root.isMember("cell") && root["cell"].isArray() && root["cell"].size() == 2) {
        return {root["cell"][0].asInt(), root["cell"][1].asInt()};
    }
    throw std::runtime_error(context + " missing cell_u/cell_v or cell[2]");
}

std::filesystem::path resolveArtifactPath(
    const std::filesystem::path& summary_path,
    const std::string& value) {
    std::filesystem::path path(value);
    if (path.is_relative()) path = summary_path.parent_path() / path;
    return path;
}

std::unordered_map<iu::CellKey, RemovedCellEvidence, iu::CellKeyHash>
readRemovedCellEvidence(const SourceMetadataBuildConfig& config) {
    std::unordered_map<iu::CellKey, RemovedCellEvidence, iu::CellKeyHash> evidence_by_cell;
    if (config.summary_json.empty()) return evidence_by_cell;
    const Json::Value summary = readJsonFile(config.summary_json);
    const std::string path_string = summary.get("removed_evidence_cells_path", "").asString();
    if (path_string.empty()) return evidence_by_cell;
    const std::filesystem::path path = resolveArtifactPath(config.summary_json, path_string);
    std::ifstream in(path);
    if (!in) throw std::runtime_error("failed to open removed evidence JSONL: " + path.string());
    std::string line;
    std::uint64_t line_no = 0;
    while (std::getline(in, line)) {
        ++line_no;
        if (line.empty()) continue;
        Json::Value value;
        std::string error;
        if (!iu::parseJsonLine(line, value, error)) {
            throw std::runtime_error(
                "failed to parse removed evidence JSONL " + path.string() + ":" +
                std::to_string(line_no) + ": " + error);
        }
        const std::string context = path.string() + ":" + std::to_string(line_no);
        RemovedCellEvidence evidence;
        evidence.cell = cellKeyFromJson(value, context);
        if (value.isMember("support_cell") && value["support_cell"].isArray() &&
            value["support_cell"].size() == 2) {
            evidence.has_support_cell = true;
            evidence.support_cell = {
                value["support_cell"][0].asInt(),
                value["support_cell"][1].asInt()};
        } else if (value.isMember("support_cell_u") && value.isMember("support_cell_v") &&
                   !value["support_cell_u"].isNull() && !value["support_cell_v"].isNull()) {
            evidence.has_support_cell = true;
            evidence.support_cell = {
                value["support_cell_u"].asInt(),
                value["support_cell_v"].asInt()};
        }
        if (value.isMember("support_radius") && !value["support_radius"].isNull()) {
            evidence.support_radius = value["support_radius"].asInt();
        }
        if (value.isMember("support_height") && !value["support_height"].isNull()) {
            evidence.support_height = value["support_height"].asDouble();
        }
        evidence.has_support =
            evidence.support_radius >= 0 && std::isfinite(evidence.support_height);
        evidence.fields = value;
        if (!evidence_by_cell.emplace(evidence.cell, evidence).second) {
            throw std::runtime_error(
                "duplicate removed evidence cell in " + path.string() + ": " +
                std::to_string(evidence.cell.a) + "_" + std::to_string(evidence.cell.b));
        }
    }
    return evidence_by_cell;
}

int readRemovedSupportNeighborCells(const SourceMetadataBuildConfig& config) {
    if (config.summary_json.empty()) return 0;
    const Json::Value summary = readJsonFile(config.summary_json);
    if (!summary.isMember("b_support_neighbor_cells") ||
        summary["b_support_neighbor_cells"].isNull()) {
        return 0;
    }
    const int radius = summary["b_support_neighbor_cells"].asInt();
    if (radius < 0) {
        throw std::runtime_error("summary.b_support_neighbor_cells must be non-negative");
    }
    return radius;
}

void updateBest(
    std::unordered_map<VoxelKey, iu::ObservationSummary, VoxelKeyHash>& by_voxel,
    std::unordered_map<iu::CellKey, iu::ObservationSummary, iu::CellKeyHash>& by_cell,
    const iu::ObservationSummary& obs,
    const SourceMetadataBuildConfig& config,
    int cell_voxels) {
    auto& voxel_best = by_voxel[obs.voxel];
    if (!voxel_best.valid || obs.c_point > voxel_best.c_point) voxel_best = obs;
    const iu::CellKey cell = iu::supportCell(obs.voxel, config.height_axis, cell_voxels);
    auto& cell_best = by_cell[cell];
    if (!cell_best.valid || obs.c_point > cell_best.c_point) cell_best = obs;
}

void readObservationSummaries(
    const SourceMetadataBuildConfig& config,
    std::unordered_map<VoxelKey, iu::ObservationSummary, VoxelKeyHash>& by_voxel,
    std::unordered_map<iu::CellKey, iu::ObservationSummary, iu::CellKeyHash>& by_cell,
    int cell_voxels,
    ObservationAlignmentCounters& counters) {
    if (config.observations_path.empty()) {
        throw std::runtime_error(
            "source.observations_path is required. C++ builder reads pre-aggregated "
            "binary observation .bin exported from the ROS bag environment.");
    }
    if (config.observations_path.extension() == ".bin") {
        std::ifstream in(config.observations_path, std::ios::binary);
        if (!in) throw std::runtime_error("failed to open observations binary: " + config.observations_path.string());
        std::string magic(std::strlen(kBinaryObservationMagicV2), '\0');
        in.read(magic.data(), static_cast<std::streamsize>(magic.size()));
        if (magic != kBinaryObservationMagicV2) {
            throw std::runtime_error("invalid observations binary magic: " + config.observations_path.string());
        }
        BinaryObservationRecordV2 record{};
        while (in.read(reinterpret_cast<char*>(&record), sizeof(record))) {
            const auto obs = observationFromBinary(record, config);
            ++counters.before_alignment;
            ++counters.after_alignment;
            updateBest(by_voxel, by_cell, obs, config, cell_voxels);
        }
        if (!in.eof()) {
            throw std::runtime_error("failed to read observations binary: " + config.observations_path.string());
        }
        return;
    }
    throw std::runtime_error(
        "unsupported observations format: " + config.observations_path.string() +
        "; observation JSON/JSONL is no longer supported, use MSF_OBS_BIN_V2 .bin");
}

const iu::ObservationSummary* bestObservationNearCell(
    const iu::CellKey& cell,
    int radius,
    const std::unordered_map<iu::CellKey, iu::ObservationSummary, iu::CellKeyHash>& by_cell) {
    if (radius < 0) return nullptr;
    const iu::ObservationSummary* best = nullptr;
    for (int du = -radius; du <= radius; ++du) {
        for (int dv = -radius; dv <= radius; ++dv) {
            if (radius > 0 && std::max(std::abs(du), std::abs(dv)) != radius) continue;
            const iu::CellKey candidate{cell.a + du, cell.b + dv};
            const auto it = by_cell.find(candidate);
            if (it == by_cell.end()) continue;
            if (best == nullptr || it->second.c_point > best->c_point) {
                best = &it->second;
            }
        }
    }
    return best;
}

const iu::ObservationSummary* bestObservationForEvidence(
    const RemovedCellEvidence& evidence,
    const std::unordered_map<iu::CellKey, iu::ObservationSummary, iu::CellKeyHash>& by_cell) {
    if (evidence.has_support_cell) {
        const auto it = by_cell.find(evidence.support_cell);
        if (it != by_cell.end()) return &it->second;
    }
    return bestObservationNearCell(evidence.cell, evidence.support_radius, by_cell);
}

Json::Value observationRecordJson(
    const VoxelKey& voxel,
    const PointXYZ& center,
    const iu::ObservationSummary& obs,
    const std::string& confidence_source,
    const std::string& status) {
    Json::Value record;
    record["voxel_i"] = voxel.x;
    record["voxel_j"] = voxel.y;
    record["voxel_k"] = voxel.z;
    record["voxel_key"] = voxel.str();
    record["x"] = center.x;
    record["y"] = center.y;
    record["z"] = center.z;
    if (obs.valid) {
        record["observed_x"] = obs.observed.x;
        record["observed_y"] = obs.observed.y;
        record["observed_z"] = obs.observed.z;
        record["t_obs_raw"] = obs.t_obs_raw;
        record["t_obs_aligned"] = obs.t_obs_aligned;
        record["t_obs"] = obs.t_obs_aligned;
        Json::Value pose;
        pose["frame_id"] = "map";
        pose["x"] = obs.lidar_pose.x;
        pose["y"] = obs.lidar_pose.y;
        pose["z"] = obs.lidar_pose.z;
        pose["qx"] = 0.0;
        pose["qy"] = 0.0;
        pose["qz"] = 0.0;
        pose["qw"] = 1.0;
        record["lidar_pose"] = pose;
        record["distance"] = obs.distance;
        record["C_dist"] = obs.c_dist;
        record["C_time"] = obs.c_time;
        record["C_point"] = obs.c_point;
    } else {
        record["observed_x"] = Json::Value();
        record["observed_y"] = Json::Value();
        record["observed_z"] = Json::Value();
        record["t_obs_raw"] = Json::Value();
        record["t_obs_aligned"] = Json::Value();
        record["t_obs"] = Json::Value();
        record["lidar_pose"] = Json::Value();
        record["distance"] = Json::Value();
        record["C_dist"] = 0.0;
        record["C_time"] = 0.0;
        record["C_point"] = 0.0;
    }
    record["confidence_source"] = confidence_source;
    record["confidence_status"] = status;
    return record;
}

void applyRemovedEvidenceFields(Json::Value& record, const RemovedCellEvidence& evidence) {
    record["support_cell_u"] = evidence.has_support_cell
        ? Json::Value(evidence.support_cell.a)
        : Json::Value();
    record["support_cell_v"] = evidence.has_support_cell
        ? Json::Value(evidence.support_cell.b)
        : Json::Value();
    record["support_radius"] = evidence.support_radius >= 0
        ? Json::Value(evidence.support_radius)
        : Json::Value();
    record["support_height"] = std::isfinite(evidence.support_height)
        ? Json::Value(evidence.support_height)
        : Json::Value();
    for (const std::string& key : {
             "accepted_change_cell",
             "boundary_refine",
             "region_id",
             "a_count",
             "cell_removed_count",
             "removed_count",
             "removed_ratio",
             "mean_clearance",
             "max_clearance"}) {
        if (evidence.fields.isMember(key)) record[key] = evidence.fields[key];
    }
}

template <typename T>
void writeScalar(std::ostream& out, const T& value, const std::string& context) {
    out.write(reinterpret_cast<const char*>(&value), sizeof(T));
    if (!out) throw std::runtime_error("failed to write " + context);
}

void writeString(std::ostream& out, const std::string& value, const std::string& context) {
    if (value.size() > std::numeric_limits<std::uint16_t>::max()) {
        throw std::runtime_error("metadata binary string too long: " + context);
    }
    const auto size = static_cast<std::uint16_t>(value.size());
    writeScalar(out, size, context + ".size");
    out.write(value.data(), static_cast<std::streamsize>(value.size()));
    if (!out) throw std::runtime_error("failed to write " + context);
}

void writeMetadataRecordBinary(std::ostream& out, const Json::Value& record) {
    const auto hasNumber = [&](const std::string& key) {
        return record.isMember(key) && !record[key].isNull();
    };
    std::uint32_t flags = 0;
    if (hasNumber("t_obs")) flags |= iu::kMetaHasTObs;
    if (hasNumber("t_obs_raw")) flags |= iu::kMetaHasTObsRaw;
    if (hasNumber("t_obs_aligned")) flags |= iu::kMetaHasTObsAligned;
    if (hasNumber("C_dist")) flags |= iu::kMetaHasCDist;
    if (hasNumber("C_time")) flags |= iu::kMetaHasCTime;
    if (record.isMember("boundary_refine") && !record["boundary_refine"].isNull()) {
        flags |= iu::kMetaHasBoundaryRefine;
        if (record["boundary_refine"].asBool()) flags |= iu::kMetaBoundaryRefine;
    }
    if (record.isMember("region_id") && !record["region_id"].isNull()) {
        flags |= iu::kMetaHasRegionId;
    }
    const std::int32_t voxel_i = record["voxel_i"].asInt();
    const std::int32_t voxel_j = record["voxel_j"].asInt();
    const std::int32_t voxel_k = record["voxel_k"].asInt();
    const std::int32_t region_id = hasNumber("region_id") ? record["region_id"].asInt() : 0;
    writeScalar(out, voxel_i, "metadata_record.voxel_i");
    writeScalar(out, voxel_j, "metadata_record.voxel_j");
    writeScalar(out, voxel_k, "metadata_record.voxel_k");
    writeScalar(out, flags, "metadata_record.flags");
    writeScalar(out, region_id, "metadata_record.region_id");
    const double x = record["x"].asDouble();
    const double y = record["y"].asDouble();
    const double z = record["z"].asDouble();
    const double c_point = record.get("C_point", 0.0).asDouble();
    const double t_obs = hasNumber("t_obs") ? record["t_obs"].asDouble() : 0.0;
    const double t_obs_raw = hasNumber("t_obs_raw") ? record["t_obs_raw"].asDouble() : 0.0;
    const double t_obs_aligned = hasNumber("t_obs_aligned") ? record["t_obs_aligned"].asDouble() : 0.0;
    const double c_dist = hasNumber("C_dist") ? record["C_dist"].asDouble() : 0.0;
    const double c_time = hasNumber("C_time") ? record["C_time"].asDouble() : 0.0;
    writeScalar(out, x, "metadata_record.x");
    writeScalar(out, y, "metadata_record.y");
    writeScalar(out, z, "metadata_record.z");
    writeScalar(out, c_point, "metadata_record.C_point");
    writeScalar(out, t_obs, "metadata_record.t_obs");
    writeScalar(out, t_obs_raw, "metadata_record.t_obs_raw");
    writeScalar(out, t_obs_aligned, "metadata_record.t_obs_aligned");
    writeScalar(out, c_dist, "metadata_record.C_dist");
    writeScalar(out, c_time, "metadata_record.C_time");
    writeString(
        out,
        record.get("confidence_source", "").asString(),
        "metadata_record.confidence_source");
    writeString(
        out,
        record.get("confidence_status", "ok").asString(),
        "metadata_record.confidence_status");
}

Json::Value sourceMetadataRoot(
    const SourceMetadataBuildConfig& config,
    const Json::Value& target_metadata,
    const CoordinateContract& contract,
    const std::string& change_type,
    const ObservationAlignmentCounters& counters) {
    Json::Value root;
    root["schema_version"] = "multi_source_fusion_source_metadata_v2";
    root["map_id"] = target_metadata["map_id"];
    root["target_version_id"] = target_metadata["version_id"];
    root["coordinate_contract_source"] = "target_version_metadata";
    root["coordinate_contract_hash"] = contract.hash;
    root["source_id"] = config.source_id;
    root["source_mask"] = config.source_mask;
    root["change_type"] = change_type;
    root["T_start"] = config.T_start;
    root["T_end"] = config.T_end;
    root["time_reference"] = config.time_reference;
    root["confidence_config_id"] = iu::kConfidenceConfigId;
    root["confidence_params"]["lambda_time"] = config.lambda_time;
    root["confidence_params"]["lambda_distance"] = config.lambda_distance;
    root["confidence_params"]["formula"] =
        "exp(-(T_end-t_aligned)/lambda_time)*exp(-distance/lambda_distance)";
    root["confidence_params"]["removed_support_aggregation"] = config.removed_support_aggregation;
    root["confidence_params"]["support_cell_size"] = config.support_cell_size;
    root["confidence_params"]["height_axis"] = config.height_axis;
    root["input_artifacts"]["observations_path"] = config.observations_path.string();
    root["input_artifacts"]["summary_json"] = config.summary_json.string();
    if (config.time_alignment_enabled) {
        root["input_artifacts"]["observation_export_report"] =
            config.observation_export_report_path.string();
        Json::Value alignment;
        alignment["schema_version"] = "multi_source_fusion_time_alignment_v1";
        alignment["alignment_id"] = config.time_alignment_id;
        alignment["alignment_mode"] = config.time_alignment_mode;
        alignment["record_time_semantic"] = "global_aligned_observation_time";
        alignment["raw_effective_start"] = config.raw_effective_start;
        alignment["raw_effective_end"] = config.raw_effective_end;
        alignment["raw_effective_duration"] = config.raw_effective_duration;
        alignment["task_start_offset_seconds"] = config.task_start_offset_seconds;
        alignment["scale"] = config.time_alignment_scale;
        alignment["offset"] = config.time_alignment_offset;
        alignment["aligned_effective_start"] =
            config.raw_effective_start + config.time_alignment_offset;
        alignment["aligned_effective_end"] =
            config.raw_effective_end + config.time_alignment_offset;
        alignment["fusion_T_start"] = config.T_start;
        alignment["fusion_T_end"] = config.T_end;
        alignment["observation_records_before_alignment"] =
            Json::UInt64(counters.before_alignment);
        alignment["observation_records_after_alignment"] =
            Json::UInt64(counters.after_alignment);
        alignment["truncated_observation_records"] =
            Json::UInt64(counters.truncated);
        alignment["observation_export_report_path"] =
            config.observation_export_report_path.string();
        root["time_alignment"] = alignment;
    }
    return root;
}

Json::Value recordForPoint(
    const PointXYZ& point,
    const std::string& change_type,
    const CoordinateContract& contract,
    const SourceMetadataBuildConfig& config,
    const std::unordered_map<VoxelKey, iu::ObservationSummary, VoxelKeyHash>& by_voxel,
    const std::unordered_map<iu::CellKey, iu::ObservationSummary, iu::CellKeyHash>& by_cell,
    const std::unordered_map<iu::CellKey, RemovedCellEvidence, iu::CellKeyHash>& removed_evidence,
    int summary_support_neighbor_cells,
    int cell_voxels) {
    const VoxelKey voxel = contract.worldToVoxel(point);
    const PointXYZ center = contract.voxelToWorld(voxel);
    if (change_type == "added") {
        const auto it = by_voxel.find(voxel);
        if (it == by_voxel.end()) {
            if (config.missing_added_observation_policy == "error") {
                throw std::runtime_error("added point has no B observation: " + voxel.str());
            }
            return observationRecordJson(
                voxel, center, iu::ObservationSummary{}, "direct_b_observation", "missing_observation");
        }
        return observationRecordJson(
            voxel, center, it->second, "direct_b_observation", "ok");
    }
    const iu::CellKey cell = iu::supportCell(voxel, config.height_axis, cell_voxels);
    const auto evidence_it = removed_evidence.find(cell);
    if (evidence_it != removed_evidence.end() && evidence_it->second.has_support) {
        const RemovedCellEvidence& evidence = evidence_it->second;
        const iu::ObservationSummary* support_obs =
            bestObservationForEvidence(evidence, by_cell);
        const std::string source = evidence.support_radius == 0
            ? "b_support_cell_max"
            : "b_support_neighbor_cell";
        if (support_obs != nullptr) {
            Json::Value record = observationRecordJson(
                voxel, center, *support_obs, source, "ok");
            applyRemovedEvidenceFields(record, evidence);
            return record;
        }
        if (config.missing_removed_support_policy == "error") {
            throw std::runtime_error(
                "removed evidence has no matching B observation: " + voxel.str());
        }
        Json::Value record = observationRecordJson(
            voxel, center, iu::ObservationSummary{},
            "b_support_cell_missing", "missing_support");
        applyRemovedEvidenceFields(record, evidence);
        return record;
    }
    const auto it = by_cell.find(cell);
    if (it == by_cell.end()) {
        const iu::ObservationSummary* neighbor_support =
            bestObservationNearCell(cell, summary_support_neighbor_cells, by_cell);
        if (neighbor_support != nullptr) {
            return observationRecordJson(
                voxel, center, *neighbor_support, "b_support_neighbor_cell", "ok");
        }
        if (config.missing_removed_support_policy == "error") {
            throw std::runtime_error("removed point has no B support cell: " + voxel.str());
        }
        return observationRecordJson(
            voxel, center, iu::ObservationSummary{}, "b_support_cell_missing", "missing_support");
    }
    return observationRecordJson(
        voxel, center, it->second, "b_support_cell_max", "ok");
}

Json::Value recordsForPoints(
    const std::vector<PointXYZ>& points,
    const std::string& change_type,
    const CoordinateContract& contract,
    const SourceMetadataBuildConfig& config,
    const std::unordered_map<VoxelKey, iu::ObservationSummary, VoxelKeyHash>& by_voxel,
    const std::unordered_map<iu::CellKey, iu::ObservationSummary, iu::CellKeyHash>& by_cell,
    const std::unordered_map<iu::CellKey, RemovedCellEvidence, iu::CellKeyHash>& removed_evidence,
    int summary_support_neighbor_cells,
    int cell_voxels) {
    Json::Value records(Json::objectValue);
    std::unordered_set<VoxelKey, VoxelKeyHash> seen;
    seen.reserve(points.size() * 2);
    for (const auto& point : points) {
        const VoxelKey voxel = contract.worldToVoxel(point);
        if (!seen.insert(voxel).second) {
            throw std::runtime_error("duplicate voxel in " + change_type + " PCD: " + voxel.str());
        }
        records[voxel.str()] = recordForPoint(
            point, change_type, contract, config, by_voxel, by_cell, removed_evidence,
            summary_support_neighbor_cells, cell_voxels);
    }
    return records;
}

std::filesystem::path recordsSidecarPath(
    const std::filesystem::path& metadata_path,
    const std::string& format) {
    const std::string suffix = format == "bin" ? ".records.bin" : ".records.jsonl";
    return metadata_path.parent_path() /
        (metadata_path.stem().string() + suffix);
}

void writeMetadataJsonl(
    const std::filesystem::path& metadata_path,
    Json::Value root,
    const std::vector<PointXYZ>& points,
    const std::string& change_type,
    const CoordinateContract& contract,
    const SourceMetadataBuildConfig& config,
    const std::unordered_map<VoxelKey, iu::ObservationSummary, VoxelKeyHash>& by_voxel,
    const std::unordered_map<iu::CellKey, iu::ObservationSummary, iu::CellKeyHash>& by_cell,
    const std::unordered_map<iu::CellKey, RemovedCellEvidence, iu::CellKeyHash>& removed_evidence,
    int summary_support_neighbor_cells,
    int cell_voxels) {
    const auto records_path = recordsSidecarPath(metadata_path, "jsonl");
    std::filesystem::create_directories(records_path.parent_path());
    const auto tmp_path = records_path.parent_path() /
        (records_path.filename().string() + ".tmp." + std::to_string(iu::nowNanos()));
    std::ofstream out(tmp_path);
    if (!out) throw std::runtime_error("failed to open metadata records JSONL: " + tmp_path.string());
    std::unordered_set<VoxelKey, VoxelKeyHash> seen;
    seen.reserve(points.size() * 2);
    std::uint64_t count = 0;
    for (const auto& point : points) {
        const VoxelKey voxel = contract.worldToVoxel(point);
        if (!seen.insert(voxel).second) {
            throw std::runtime_error("duplicate voxel in " + change_type + " PCD: " + voxel.str());
        }
        const Json::Value record = recordForPoint(
            point, change_type, contract, config, by_voxel, by_cell, removed_evidence,
            summary_support_neighbor_cells, cell_voxels);
        out << iu::jsonCompact(record) << '\n';
        ++count;
    }
    out.close();
    if (!out) throw std::runtime_error("failed to write metadata records JSONL: " + tmp_path.string());
    std::error_code ec;
    std::filesystem::rename(tmp_path, records_path, ec);
    if (ec) throw std::runtime_error("failed to publish metadata records JSONL: " + ec.message());
    root["records_format"] = "jsonl";
    root["records_path"] = records_path.string();
    root["records_count"] = Json::UInt64(count);
    root["records"] = Json::objectValue;
    writeJsonFileAtomic(metadata_path, root);
}

void writeMetadataBin(
    const std::filesystem::path& metadata_path,
    Json::Value root,
    const std::vector<PointXYZ>& points,
    const std::string& change_type,
    const CoordinateContract& contract,
    const SourceMetadataBuildConfig& config,
    const std::unordered_map<VoxelKey, iu::ObservationSummary, VoxelKeyHash>& by_voxel,
    const std::unordered_map<iu::CellKey, iu::ObservationSummary, iu::CellKeyHash>& by_cell,
    const std::unordered_map<iu::CellKey, RemovedCellEvidence, iu::CellKeyHash>& removed_evidence,
    int summary_support_neighbor_cells,
    int cell_voxels) {
    const auto records_path = recordsSidecarPath(metadata_path, "bin");
    std::filesystem::create_directories(records_path.parent_path());
    const auto tmp_path = records_path.parent_path() /
        (records_path.filename().string() + ".tmp." + std::to_string(iu::nowNanos()));
    std::ofstream out(tmp_path, std::ios::binary);
    if (!out) throw std::runtime_error("failed to open metadata records binary: " + tmp_path.string());
    out.write(
        iu::kMetadataRecordsBinaryMagicV1,
        static_cast<std::streamsize>(std::strlen(iu::kMetadataRecordsBinaryMagicV1)));
    if (!out) throw std::runtime_error("failed to write metadata records binary magic: " + tmp_path.string());
    std::unordered_set<VoxelKey, VoxelKeyHash> seen;
    seen.reserve(points.size() * 2);
    std::uint64_t count = 0;
    for (const auto& point : points) {
        const VoxelKey voxel = contract.worldToVoxel(point);
        if (!seen.insert(voxel).second) {
            throw std::runtime_error("duplicate voxel in " + change_type + " PCD: " + voxel.str());
        }
        const Json::Value record = recordForPoint(
            point, change_type, contract, config, by_voxel, by_cell, removed_evidence,
            summary_support_neighbor_cells, cell_voxels);
        writeMetadataRecordBinary(out, record);
        ++count;
    }
    out.close();
    if (!out) throw std::runtime_error("failed to write metadata records binary: " + tmp_path.string());
    std::error_code ec;
    std::filesystem::rename(tmp_path, records_path, ec);
    if (ec) throw std::runtime_error("failed to publish metadata records binary: " + ec.message());
    root["records_format"] = "bin";
    root["records_path"] = records_path.string();
    root["records_count"] = Json::UInt64(count);
    root["records"] = Json::objectValue;
    writeJsonFileAtomic(metadata_path, root);
}

void writeMetadata(
    const std::filesystem::path& metadata_path,
    Json::Value root,
    const std::vector<PointXYZ>& points,
    const std::string& change_type,
    const CoordinateContract& contract,
    const SourceMetadataBuildConfig& config,
    const std::unordered_map<VoxelKey, iu::ObservationSummary, VoxelKeyHash>& by_voxel,
    const std::unordered_map<iu::CellKey, iu::ObservationSummary, iu::CellKeyHash>& by_cell,
    const std::unordered_map<iu::CellKey, RemovedCellEvidence, iu::CellKeyHash>& removed_evidence,
    int summary_support_neighbor_cells,
    int cell_voxels) {
    if (config.metadata_record_format == "jsonl") {
        writeMetadataJsonl(
            metadata_path, root, points, change_type, contract, config, by_voxel, by_cell,
            removed_evidence, summary_support_neighbor_cells, cell_voxels);
        return;
    }
    if (config.metadata_record_format == "bin") {
        writeMetadataBin(
            metadata_path, root, points, change_type, contract, config, by_voxel, by_cell,
            removed_evidence, summary_support_neighbor_cells, cell_voxels);
        return;
    }
    root["records_format"] = "json";
    root["records"] = recordsForPoints(
        points, change_type, contract, config, by_voxel, by_cell, removed_evidence,
        summary_support_neighbor_cells, cell_voxels);
    writeJsonFileAtomic(metadata_path, root);
}

} // namespace

void buildSourceConfidenceMetadata(const SourceMetadataBuildConfig& config) {
    if (!(config.T_end - config.T_start > 0.0)) throw std::runtime_error("T_end must be greater than T_start");
    if (!(config.lambda_time > 0.0)) throw std::runtime_error("lambda_time must be positive");
    if (!(config.lambda_distance > 0.0)) throw std::runtime_error("lambda_distance must be positive");
    if (config.removed_support_aggregation != "max") {
        throw std::runtime_error("C++ metadata builder currently supports removed_support_aggregation=max");
    }
    const Json::Value target_metadata = readJsonFile(config.metadata_path);
    const CoordinateContract contract = loadCoordinateContract(config.metadata_path);
    const int cell_voxels = static_cast<int>(std::llround(config.support_cell_size / contract.voxel_size));
    if (cell_voxels <= 0 ||
        std::abs(static_cast<double>(cell_voxels) * contract.voxel_size - config.support_cell_size) > 1e-6) {
        throw std::runtime_error("support_cell_size must be an integer multiple of voxel_size");
    }
    std::unordered_map<VoxelKey, iu::ObservationSummary, VoxelKeyHash> by_voxel;
    std::unordered_map<iu::CellKey, iu::ObservationSummary, iu::CellKeyHash> by_cell;
    ObservationAlignmentCounters alignment_counters;
    readObservationSummaries(
        config, by_voxel, by_cell, cell_voxels, alignment_counters);
    if (config.time_alignment_enabled) {
        if (alignment_counters.before_alignment != alignment_counters.after_alignment) {
            throw std::runtime_error("time alignment statistics do not close");
        }
        if (alignment_counters.truncated != 0) {
            throw std::runtime_error("time alignment truncated observations");
        }
        if (alignment_counters.before_alignment != config.expected_observation_records) {
            throw std::runtime_error(
                "observation record count mismatch between observations and export report");
        }
    }
    const auto removed_evidence = readRemovedCellEvidence(config);
    const int summary_support_neighbor_cells = readRemovedSupportNeighborCells(config);
    const auto added_points = readPcdXYZ(config.added_pcd);
    const auto removed_points = readPcdXYZ(config.removed_pcd);
    writeMetadata(
        config.added_metadata_output,
        sourceMetadataRoot(config, target_metadata, contract, "added", alignment_counters),
        added_points, "added", contract, config, by_voxel, by_cell, removed_evidence,
        summary_support_neighbor_cells, cell_voxels);
    writeMetadata(
        config.removed_metadata_output,
        sourceMetadataRoot(config, target_metadata, contract, "removed", alignment_counters),
        removed_points, "removed", contract, config, by_voxel, by_cell, removed_evidence,
        summary_support_neighbor_cells, cell_voxels);
}

} // namespace multi_source_fusion
