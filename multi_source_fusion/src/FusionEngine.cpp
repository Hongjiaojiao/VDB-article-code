#include "multi_source_fusion/MultiSourceFusion.h"

#include "multi_source_fusion/internal/Utils.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <functional>
#include <fstream>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <sys/resource.h>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace multi_source_fusion {
namespace {

namespace iu = internal;

using SteadyClock = std::chrono::steady_clock;

double secondsSince(const SteadyClock::time_point& start) {
    return std::chrono::duration<double>(SteadyClock::now() - start).count();
}

double peakRssMb() {
    rusage usage{};
    if (getrusage(RUSAGE_SELF, &usage) != 0) return 0.0;
    return static_cast<double>(usage.ru_maxrss) / 1024.0;
}

struct SourceChangeStats {
    std::uint64_t total{0};
    std::uint64_t positive_confidence{0};
    std::uint64_t zero_confidence{0};
    std::uint64_t missing_observation{0};
    std::uint64_t missing_support{0};
    std::uint64_t other_non_ok{0};
    double positive_min{std::numeric_limits<double>::infinity()};
    double positive_max{-std::numeric_limits<double>::infinity()};
    double positive_sum{0.0};

    void add(const SourceRecord& record) {
        ++total;
        if (record.C_point > 0.0) {
            ++positive_confidence;
            positive_min = std::min(positive_min, record.C_point);
            positive_max = std::max(positive_max, record.C_point);
            positive_sum += record.C_point;
        } else {
            ++zero_confidence;
        }
        if (record.confidence_status == "missing_observation") {
            ++missing_observation;
        } else if (record.confidence_status == "missing_support") {
            ++missing_support;
        } else if (record.confidence_status != "ok") {
            ++other_non_ok;
        }
    }

    Json::Value toJson() const {
        Json::Value out;
        out["total"] = Json::UInt64(total);
        out["positive_confidence"] = Json::UInt64(positive_confidence);
        out["zero_confidence"] = Json::UInt64(zero_confidence);
        out["missing_observation"] = Json::UInt64(missing_observation);
        out["missing_support"] = Json::UInt64(missing_support);
        out["other_non_ok"] = Json::UInt64(other_non_ok);
        if (positive_confidence > 0) {
            out["positive_C_point_min"] = positive_min;
            out["positive_C_point_max"] = positive_max;
            out["positive_C_point_mean"] =
                positive_sum / static_cast<double>(positive_confidence);
        } else {
            out["positive_C_point_min"] = Json::Value();
            out["positive_C_point_max"] = Json::Value();
            out["positive_C_point_mean"] = Json::Value();
        }
        return out;
    }
};

struct SourceInputStats {
    SourceChangeStats added;
    SourceChangeStats removed;
};

struct TimeAlignmentSummaryState {
    bool saw_alignment{false};
    bool saw_without_alignment{false};
    std::string alignment_id;
    std::string alignment_mode;
    double T_start{0.0};
    double T_end{0.0};
    Json::Value sources{Json::objectValue};
};

struct FusionTiming {
    double config_load_seconds{0.0};
    double source_input_load_seconds{0.0};
    double input_validation_seconds{0.0};
    double evidence_table_build_seconds{0.0};
    double fusion_decision_seconds{0.0};
    double isolated_noise_analysis_seconds{0.0};
    double output_write_seconds{0.0};
    double report_write_seconds{0.0};
    double overall_fusion_seconds{0.0};

    Json::Value toJson() const {
        Json::Value out;
        out["config_load_seconds"] = config_load_seconds;
        out["source_input_load_seconds"] = source_input_load_seconds;
        out["input_validation_seconds"] = input_validation_seconds;
        out["evidence_table_build_seconds"] = evidence_table_build_seconds;
        out["fusion_decision_seconds"] = fusion_decision_seconds;
        out["isolated_noise_analysis_seconds"] = isolated_noise_analysis_seconds;
        out["output_write_seconds"] = output_write_seconds;
        out["report_write_seconds"] = report_write_seconds;
        out["overall_fusion_seconds"] = overall_fusion_seconds;
        return out;
    }
};

SourceRecord recordFromJson(
    const Json::Value& record,
    const std::string& record_key,
    const std::string& source_id,
    int source_mask,
    const std::string& change_type,
    const std::filesystem::path& metadata_path,
    const CoordinateContract& contract,
    const FusionConfig& config) {
    const std::string context =
        metadata_path.string() + " source_id=" + source_id +
        " change_type=" + change_type + " voxel_key=" + record_key;
    const VoxelKey voxel = internal::parseVoxelKey(record, context);
    if (record_key != voxel.str()) {
        throw std::runtime_error("metadata record key mismatch in " + context +
                                 ": values=" + voxel.str());
    }
    const PointXYZ center = internal::pointFromJson(record, context);
    const PointXYZ expected = contract.voxelToWorld(voxel);
    const double tolerance = std::max(1e-5, contract.voxel_size * 1e-5);
    if (std::abs(center.x - expected.x) > tolerance ||
        std::abs(center.y - expected.y) > tolerance ||
        std::abs(center.z - expected.z) > tolerance) {
        throw std::runtime_error("metadata point is not voxel center in " + context);
    }
    SourceRecord out;
    out.voxel = voxel;
    out.center = center;
    out.C_point = record.get("C_point", 0.0).asDouble();
    out.source_id = source_id;
    out.source_mask = source_mask;
    out.confidence_source = record.get("confidence_source", "").asString();
    out.confidence_status = record.get("confidence_status", "ok").asString();
    if (!std::isfinite(out.C_point) || out.C_point < 0.0 || out.C_point > 1.0) {
        throw std::runtime_error("C_point must be finite in [0,1] in " + context);
    }
    if (change_type == "removed" && out.confidence_source == "direct_a_observation") {
        throw std::runtime_error("removed confidence_source cannot be direct_a_observation in " + context);
    }
    if (record.isMember("t_obs_raw") && !record["t_obs_raw"].isNull()) {
        out.t_obs_raw = record["t_obs_raw"].asDouble();
        out.has_t_obs_raw = true;
        if (!std::isfinite(out.t_obs_raw)) {
            throw std::runtime_error("t_obs_raw must be finite in " + context);
        }
    }
    if (record.isMember("t_obs_aligned") && !record["t_obs_aligned"].isNull()) {
        out.t_obs_aligned = record["t_obs_aligned"].asDouble();
        out.has_t_obs_aligned = true;
        if (!std::isfinite(out.t_obs_aligned)) {
            throw std::runtime_error("t_obs_aligned must be finite in " + context);
        }
    }
    if (record.isMember("t_obs") && !record["t_obs"].isNull()) {
        out.t_obs = record["t_obs"].asDouble();
        out.has_t_obs = true;
        if (!std::isfinite(out.t_obs)) {
            throw std::runtime_error("t_obs must be finite in " + context);
        }
        if (out.has_t_obs_aligned &&
            std::abs(out.t_obs_aligned - out.t_obs) > 1e-6) {
            throw std::runtime_error("t_obs must equal t_obs_aligned in " + context);
        }
    } else if (out.has_t_obs_aligned) {
        out.t_obs = out.t_obs_aligned;
        out.has_t_obs = true;
    }
    const double record_time = out.has_t_obs_aligned ? out.t_obs_aligned : out.t_obs;
    if ((out.has_t_obs || out.has_t_obs_aligned) &&
        (record_time < config.T_start - 1e-6 || record_time > config.T_end + 1e-6)) {
        throw std::runtime_error("t_obs_aligned outside fusion window in " + context);
    }
    if (record.isMember("C_dist") && !record["C_dist"].isNull()) {
        out.C_dist = record["C_dist"].asDouble();
        out.has_C_dist = true;
        if (!std::isfinite(out.C_dist) || out.C_dist < 0.0 || out.C_dist > 1.0) {
            throw std::runtime_error("C_dist must be finite in [0,1] in " + context);
        }
    }
    if (record.isMember("C_time") && !record["C_time"].isNull()) {
        out.C_time = record["C_time"].asDouble();
        out.has_C_time = true;
        if (!std::isfinite(out.C_time) || out.C_time < 0.0 || out.C_time > 1.0) {
            throw std::runtime_error("C_time must be finite in [0,1] in " + context);
        }
    }
    if (record.isMember("boundary_refine") && !record["boundary_refine"].isNull()) {
        out.boundary_refine = record["boundary_refine"].asBool();
        out.has_boundary_refine = true;
    }
    if (record.isMember("region_id") && !record["region_id"].isNull()) {
        out.region_id = record["region_id"].asInt();
        out.has_region_id = true;
    }
    return out;
}

template <typename T>
void readScalar(std::istream& in, T& value, const std::string& context) {
    in.read(reinterpret_cast<char*>(&value), sizeof(T));
    if (!in) throw std::runtime_error("failed to read " + context);
}

std::string readString(std::istream& in, const std::string& context) {
    std::uint16_t size = 0;
    readScalar(in, size, context + ".size");
    std::string value(size, '\0');
    if (size > 0) {
        in.read(value.data(), static_cast<std::streamsize>(size));
        if (!in) throw std::runtime_error("failed to read " + context);
    }
    return value;
}

bool readMetadataRecordBinary(
    std::istream& in,
    SourceRecord& out,
    const std::string& source_id,
    int source_mask,
    const std::string& change_type,
    const std::filesystem::path& metadata_path,
    const CoordinateContract& contract,
    const FusionConfig& config,
    std::uint64_t record_index) {
    std::int32_t voxel_i = 0;
    in.read(reinterpret_cast<char*>(&voxel_i), sizeof(voxel_i));
    if (!in) {
        if (in.eof() && in.gcount() == 0) return false;
        throw std::runtime_error("failed to read metadata binary voxel_i: " + metadata_path.string());
    }
    std::int32_t voxel_j = 0;
    std::int32_t voxel_k = 0;
    std::uint32_t flags = 0;
    std::int32_t region_id = 0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double c_point = 0.0;
    double t_obs = 0.0;
    double t_obs_raw = 0.0;
    double t_obs_aligned = 0.0;
    double c_dist = 0.0;
    double c_time = 0.0;
    readScalar(in, voxel_j, "metadata_record.voxel_j");
    readScalar(in, voxel_k, "metadata_record.voxel_k");
    readScalar(in, flags, "metadata_record.flags");
    readScalar(in, region_id, "metadata_record.region_id");
    readScalar(in, x, "metadata_record.x");
    readScalar(in, y, "metadata_record.y");
    readScalar(in, z, "metadata_record.z");
    readScalar(in, c_point, "metadata_record.C_point");
    readScalar(in, t_obs, "metadata_record.t_obs");
    readScalar(in, t_obs_raw, "metadata_record.t_obs_raw");
    readScalar(in, t_obs_aligned, "metadata_record.t_obs_aligned");
    readScalar(in, c_dist, "metadata_record.C_dist");
    readScalar(in, c_time, "metadata_record.C_time");
    const std::string confidence_source = readString(in, "metadata_record.confidence_source");
    const std::string confidence_status = readString(in, "metadata_record.confidence_status");
    const std::string context =
        metadata_path.string() + " source_id=" + source_id +
        " change_type=" + change_type +
        " record_index=" + std::to_string(record_index);
    out = SourceRecord{};
    out.voxel = {voxel_i, voxel_j, voxel_k};
    out.center = {x, y, z};
    out.C_point = c_point;
    out.source_id = source_id;
    out.source_mask = source_mask;
    out.confidence_source = confidence_source;
    out.confidence_status = confidence_status.empty() ? "ok" : confidence_status;
    if (!std::isfinite(out.C_point) || out.C_point < 0.0 || out.C_point > 1.0) {
        throw std::runtime_error("C_point must be finite in [0,1] in " + context);
    }
    if (change_type == "removed" && out.confidence_source == "direct_a_observation") {
        throw std::runtime_error("removed confidence_source cannot be direct_a_observation in " + context);
    }
    const PointXYZ expected = contract.voxelToWorld(out.voxel);
    const double tolerance = std::max(1e-5, contract.voxel_size * 1e-5);
    if (std::abs(out.center.x - expected.x) > tolerance ||
        std::abs(out.center.y - expected.y) > tolerance ||
        std::abs(out.center.z - expected.z) > tolerance) {
        throw std::runtime_error("metadata point is not voxel center in " + context);
    }
    if ((flags & iu::kMetaHasTObsRaw) != 0) {
        out.t_obs_raw = t_obs_raw;
        out.has_t_obs_raw = true;
        if (!std::isfinite(out.t_obs_raw)) throw std::runtime_error("t_obs_raw must be finite in " + context);
    }
    if ((flags & iu::kMetaHasTObsAligned) != 0) {
        out.t_obs_aligned = t_obs_aligned;
        out.has_t_obs_aligned = true;
        if (!std::isfinite(out.t_obs_aligned)) throw std::runtime_error("t_obs_aligned must be finite in " + context);
    }
    if ((flags & iu::kMetaHasTObs) != 0) {
        out.t_obs = t_obs;
        out.has_t_obs = true;
        if (!std::isfinite(out.t_obs)) throw std::runtime_error("t_obs must be finite in " + context);
        if (out.has_t_obs_aligned && std::abs(out.t_obs_aligned - out.t_obs) > 1e-6) {
            throw std::runtime_error("t_obs must equal t_obs_aligned in " + context);
        }
    } else if (out.has_t_obs_aligned) {
        out.t_obs = out.t_obs_aligned;
        out.has_t_obs = true;
    }
    const double record_time = out.has_t_obs_aligned ? out.t_obs_aligned : out.t_obs;
    if ((out.has_t_obs || out.has_t_obs_aligned) &&
        (record_time < config.T_start - 1e-6 || record_time > config.T_end + 1e-6)) {
        throw std::runtime_error("t_obs_aligned outside fusion window in " + context);
    }
    if ((flags & iu::kMetaHasCDist) != 0) {
        out.C_dist = c_dist;
        out.has_C_dist = true;
        if (!std::isfinite(out.C_dist) || out.C_dist < 0.0 || out.C_dist > 1.0) {
            throw std::runtime_error("C_dist must be finite in [0,1] in " + context);
        }
    }
    if ((flags & iu::kMetaHasCTime) != 0) {
        out.C_time = c_time;
        out.has_C_time = true;
        if (!std::isfinite(out.C_time) || out.C_time < 0.0 || out.C_time > 1.0) {
            throw std::runtime_error("C_time must be finite in [0,1] in " + context);
        }
    }
    if ((flags & iu::kMetaHasBoundaryRefine) != 0) {
        out.boundary_refine = (flags & iu::kMetaBoundaryRefine) != 0;
        out.has_boundary_refine = true;
    }
    if ((flags & iu::kMetaHasRegionId) != 0) {
        out.region_id = region_id;
        out.has_region_id = true;
    }
    return true;
}

std::filesystem::path resolveRecordsPath(
    const std::filesystem::path& metadata_path,
    const std::string& value) {
    std::filesystem::path path(value);
    if (path.is_relative()) path = metadata_path.parent_path() / path;
    return path;
}

std::string metadataTimeSignature(
    const Json::Value& metadata,
    const FusionConfig& config,
    const std::string& context) {
    std::ostringstream signature;
    signature.precision(17);
    signature
        << "T_start=" << metadata.get("T_start", 0.0).asDouble()
        << ";T_end=" << metadata.get("T_end", 0.0).asDouble()
        << ";time_reference=" << metadata.get("time_reference", "").asString();
    if (!metadata.isMember("time_alignment") || metadata["time_alignment"].isNull()) {
        signature << ";time_alignment=none";
        return signature.str();
    }
    const Json::Value& alignment = metadata["time_alignment"];
    if (alignment.get("schema_version", "").asString() !=
        "multi_source_fusion_time_alignment_v1") {
        throw std::runtime_error("time_alignment schema_version mismatch in " + context);
    }
    if (alignment.get("alignment_mode", "").asString() != "global_source_offset") {
        throw std::runtime_error("time_alignment alignment_mode mismatch in " + context);
    }
    if (alignment.get("record_time_semantic", "").asString() !=
        "global_aligned_observation_time") {
        throw std::runtime_error("time_alignment record_time_semantic mismatch in " + context);
    }
    const double scale = alignment.get("scale", 0.0).asDouble();
    if (!std::isfinite(scale) || std::abs(scale - 1.0) > 1e-12) {
        throw std::runtime_error("time_alignment scale must equal 1.0 in " + context);
    }
    if (std::abs(alignment.get("fusion_T_start", 0.0).asDouble() - config.T_start) > 1e-6 ||
        std::abs(alignment.get("fusion_T_end", 0.0).asDouble() - config.T_end) > 1e-6) {
        throw std::runtime_error("time_alignment fusion window mismatch in " + context);
    }
    if (alignment.get("observation_records_before_alignment", Json::UInt64(0)).asUInt64() !=
        alignment.get("observation_records_after_alignment", Json::UInt64(0)).asUInt64()) {
        throw std::runtime_error("time_alignment record counts do not close in " + context);
    }
    if (alignment.get("truncated_observation_records", Json::UInt64(0)).asUInt64() != 0) {
        throw std::runtime_error("time_alignment truncated observations in " + context);
    }
    const double aligned_start = alignment.get("aligned_effective_start", config.T_start).asDouble();
    const double aligned_end = alignment.get("aligned_effective_end", config.T_end).asDouble();
    if (aligned_start < config.T_start - 1e-6 || aligned_end > config.T_end + 1e-6 ||
        aligned_end < aligned_start) {
        throw std::runtime_error("time_alignment aligned effective range outside fusion window in " + context);
    }
    signature
        << ";time_alignment_schema=" << alignment.get("schema_version", "").asString()
        << ";alignment_id=" << alignment.get("alignment_id", "").asString()
        << ";alignment_mode=" << alignment.get("alignment_mode", "").asString()
        << ";record_time_semantic=" << alignment.get("record_time_semantic", "").asString()
        << ";raw_start=" << alignment.get("raw_effective_start", 0.0).asDouble()
        << ";raw_end=" << alignment.get("raw_effective_end", 0.0).asDouble()
        << ";raw_duration=" << alignment.get("raw_effective_duration", 0.0).asDouble()
        << ";task_offset=" << alignment.get("task_start_offset_seconds", 0.0).asDouble()
        << ";scale=" << alignment.get("scale", 0.0).asDouble()
        << ";offset=" << alignment.get("offset", 0.0).asDouble()
        << ";aligned_start=" << aligned_start
        << ";aligned_end=" << aligned_end
        << ";before=" << alignment.get("observation_records_before_alignment", Json::UInt64(0)).asUInt64()
        << ";after=" << alignment.get("observation_records_after_alignment", Json::UInt64(0)).asUInt64()
        << ";truncated=" << alignment.get("truncated_observation_records", Json::UInt64(0)).asUInt64();
    return signature.str();
}

void collectTimeAlignmentSummary(
    const Json::Value& metadata,
    const FusionConfig& config,
    const std::string& source_id,
    const std::string& context,
    TimeAlignmentSummaryState& state) {
    if (!metadata.isMember("time_alignment") || metadata["time_alignment"].isNull()) {
        if (state.saw_alignment) {
            throw std::runtime_error("time_alignment missing after aligned sources in " + context);
        }
        state.saw_without_alignment = true;
        return;
    }
    if (state.saw_without_alignment) {
        throw std::runtime_error("time_alignment present only for part of the sources in " + context);
    }
    const Json::Value& alignment = metadata["time_alignment"];
    const std::string alignment_id = alignment.get("alignment_id", "").asString();
    const std::string alignment_mode = alignment.get("alignment_mode", "").asString();
    const double T_start = alignment.get("fusion_T_start", 0.0).asDouble();
    const double T_end = alignment.get("fusion_T_end", 0.0).asDouble();
    if (!state.saw_alignment) {
        state.saw_alignment = true;
        state.alignment_id = alignment_id;
        state.alignment_mode = alignment_mode;
        state.T_start = T_start;
        state.T_end = T_end;
    } else {
        if (state.alignment_id != alignment_id) {
            throw std::runtime_error("time_alignment alignment_id mismatch in " + context);
        }
        if (state.alignment_mode != alignment_mode) {
            throw std::runtime_error("time_alignment alignment_mode mismatch in " + context);
        }
        if (std::abs(state.T_start - T_start) > 1e-6 ||
            std::abs(state.T_end - T_end) > 1e-6) {
            throw std::runtime_error("time_alignment fusion window mismatch in " + context);
        }
    }
    const double scale = alignment.get("scale", 0.0).asDouble();
    if (std::abs(scale - 1.0) > 1e-12) {
        throw std::runtime_error("time_alignment scale must equal 1.0 in " + context);
    }
    Json::Value summary;
    summary["raw_duration"] = alignment.get("raw_effective_duration", 0.0).asDouble();
    summary["task_start_offset_seconds"] =
        alignment.get("task_start_offset_seconds", 0.0).asDouble();
    summary["aligned_start"] = alignment.get("aligned_effective_start", config.T_start).asDouble();
    summary["aligned_end"] = alignment.get("aligned_effective_end", config.T_end).asDouble();
    summary["scale"] = scale;
    summary["offset"] = alignment.get("offset", 0.0).asDouble();
    summary["truncated_records"] =
        Json::UInt64(alignment.get("truncated_observation_records", Json::UInt64(0)).asUInt64());
    if (state.sources.isMember(source_id)) {
        if (internal::jsonCompact(state.sources[source_id]) != internal::jsonCompact(summary)) {
            throw std::runtime_error("added/removed time_alignment summary mismatch for source_id=" +
                                     source_id);
        }
    } else {
        state.sources[source_id] = summary;
    }
}

Json::Value buildTimeAlignmentSummary(const TimeAlignmentSummaryState& state) {
    if (!state.saw_alignment) return Json::Value();
    Json::Value summary;
    summary["alignment_id"] = state.alignment_id;
    summary["alignment_mode"] = state.alignment_mode;
    summary["T_start"] = state.T_start;
    summary["T_end"] = state.T_end;
    summary["fixed_window_seconds"] = state.T_end - state.T_start;
    summary["sources"] = state.sources;
    return summary;
}

void validateAlignedRecordTimeConfidence(
    const Json::Value& metadata,
    const SourceRecord& record,
    const std::string& context,
    const FusionConfig& config) {
    const bool has_alignment =
        metadata.isMember("time_alignment") && !metadata["time_alignment"].isNull();
    if (!record.has_t_obs) return;
    if (!record.has_C_time) {
        throw std::runtime_error("C_time missing for source record in " + context);
    }
    const Json::Value& alignment = metadata["time_alignment"];
    if (has_alignment && record.has_t_obs_raw) {
        const double offset = alignment.get("offset", 0.0).asDouble();
        const double expected_aligned = record.t_obs_raw + offset;
        if (std::abs(expected_aligned - record.t_obs_aligned) > 1e-9) {
            std::ostringstream msg;
            msg.precision(17);
            msg << "t_obs_raw + offset mismatch for aligned record in " << context
                << ": raw+offset " << expected_aligned
                << ", t_obs_aligned " << record.t_obs_aligned;
            throw std::runtime_error(msg.str());
        }
    }
    const double lambda_time =
        metadata["confidence_params"].get("lambda_time", 0.0).asDouble();
    if (!(lambda_time > 0.0)) {
        throw std::runtime_error("lambda_time missing or invalid in " + context);
    }
    const double expected = std::exp(
        -(config.T_end - record.t_obs) / lambda_time);
    if (std::abs(record.C_time - expected) > 1e-6) {
        std::ostringstream msg;
        msg.precision(17);
        msg << "C_time mismatch for source record in " << context
            << ": got " << record.C_time << ", expected " << expected;
        throw std::runtime_error(msg.str());
    }
    if (record.has_C_dist) {
        const double expected_point = record.C_time * record.C_dist;
        if (std::abs(record.C_point - expected_point) > 1e-9) {
            std::ostringstream msg;
            msg.precision(17);
            msg << "C_point mismatch for aligned record in " << context
                << ": got " << record.C_point
                << ", expected " << expected_point;
            throw std::runtime_error(msg.str());
        }
    }
}

Json::Value sourceInputStatisticsJson(
    const std::map<std::string, SourceInputStats>& stats) {
    Json::Value out(Json::objectValue);
    for (const auto& [source_id, source_stats] : stats) {
        out[source_id]["added"] = source_stats.added.toJson();
        out[source_id]["removed"] = source_stats.removed.toJson();
    }
    return out;
}

void loadSourceChange(
    const SourceInput& source,
    const std::string& change_type,
    const std::filesystem::path& pcd_path,
    const std::filesystem::path& metadata_path,
    const CoordinateContract& contract,
    const FusionConfig& config,
    std::optional<std::string>& confidence_config_id,
    std::map<std::string, std::string>& source_time_signatures,
    SourceChangeStats& source_change_stats,
    TimeAlignmentSummaryState& time_alignment_summary,
    const std::function<void(const SourceRecord&)>& on_record) {
    const Json::Value metadata = readJsonFile(metadata_path);
    if (metadata.get("schema_version", "").asString() !=
        "multi_source_fusion_source_metadata_v2") {
        throw std::runtime_error(
            "source metadata schema_version must be multi_source_fusion_source_metadata_v2 for " +
            source.source_id + " " + change_type);
    }
    const std::string source_id = metadata.get("source_id", "").asString();
    const int source_mask = metadata.get("source_mask", 0).asInt();
    if (source_id != source.source_id) {
        throw std::runtime_error("source_id mismatch for " + source.source_id + " " + change_type +
                                 ": metadata has " + source_id);
    }
    if (source_mask != source.source_mask) {
        throw std::runtime_error("source_mask mismatch for " + source.source_id + " " + change_type);
    }
    if (metadata.get("change_type", "").asString() != change_type) {
        throw std::runtime_error("change_type mismatch for source_id=" + source.source_id +
                                 ": expected " + change_type);
    }
    if (metadata.get("map_id", "").asString() != config.map_id) {
        throw std::runtime_error("source map_id mismatch for source_id=" + source.source_id);
    }
    if (metadata.get("target_version_id", "").asString() != config.target_version_id) {
        throw std::runtime_error("source target_version_id mismatch for source_id=" + source.source_id);
    }
    if (metadata.get("coordinate_contract_hash", "").asString() != contract.hash) {
        throw std::runtime_error("source coordinate_contract_hash mismatch for source_id=" +
                                 source.source_id + " " + change_type);
    }
    const std::string conf = metadata.get("confidence_config_id", "").asString();
    if (conf.empty()) {
        throw std::runtime_error("confidence_config_id missing for source_id=" +
                                 source.source_id + " change_type=" + change_type);
    }
    if (confidence_config_id && *confidence_config_id != conf) {
        throw std::runtime_error("confidence_config_id mismatch for source_id=" + source.source_id);
    }
    if (conf != iu::kConfidenceConfigId) {
        throw std::runtime_error(
            "unsupported confidence_config_id for source_id=" + source.source_id +
            ": " + conf);
    }
    confidence_config_id = conf;
    if (std::abs(metadata.get("T_start", 0.0).asDouble() - config.T_start) > 1e-6 ||
        std::abs(metadata.get("T_end", 0.0).asDouble() - config.T_end) > 1e-6) {
        throw std::runtime_error("T_start/T_end mismatch for source_id=" + source.source_id);
    }
    if (metadata.get("time_reference", "").asString() != config.time_reference) {
        throw std::runtime_error("time_reference mismatch for source_id=" + source.source_id +
                                 " change_type=" + change_type);
    }
    const std::string time_signature = metadataTimeSignature(
        metadata, config,
        "source_id=" + source.source_id + " change_type=" + change_type);
    collectTimeAlignmentSummary(
        metadata, config, source.source_id,
        "source_id=" + source.source_id + " change_type=" + change_type,
        time_alignment_summary);
    const auto [signature_it, inserted] =
        source_time_signatures.emplace(source.source_id, time_signature);
    if (!inserted && signature_it->second != time_signature) {
        throw std::runtime_error(
            "added/removed time configuration mismatch for source_id=" +
            source.source_id);
    }
    const auto pcd_points = readPcdXYZ(pcd_path);
    std::unordered_map<VoxelKey, int, VoxelKeyHash> pcd_counter;
    pcd_counter.reserve(pcd_points.size() * 2);
    const std::string pcd_context =
        "source_id=" + source.source_id + " change_type=" + change_type +
        " pcd_path=" + pcd_path.string();
    for (const auto& point : pcd_points) {
        const auto voxel = contract.worldToVoxel(point);
        const int count = ++pcd_counter[voxel];
        if (count > 1) {
            throw std::runtime_error(
                "duplicate PCD voxel_key in " + pcd_context + ": " + voxel.str());
        }
    }
    std::unordered_map<VoxelKey, int, VoxelKeyHash> metadata_counter;
    metadata_counter.reserve(pcd_points.size() * 2);
    std::uint64_t metadata_records_seen = 0;
    std::uint64_t kept_records = 0;
    auto appendSourceRecord = [&](const SourceRecord& record, const std::string& context) {
        ++metadata_records_seen;
        validateAlignedRecordTimeConfidence(
            metadata,
            record,
            context,
            config);
        source_change_stats.add(record);
        const int metadata_count = ++metadata_counter[record.voxel];
        if (metadata_count > 1) {
            throw std::runtime_error("duplicate metadata voxel_key for source_id=" +
                                     source.source_id + " change_type=" + change_type +
                                     ": " + record.voxel.str());
        }
        if (change_type == "removed" && record.confidence_status == "missing_support") {
            if (config.missing_removed_support_policy == "error") {
                throw std::runtime_error("removed record missing B support: source_id=" +
                                         source.source_id + " voxel_key=" + record.voxel.str());
            }
            if (config.missing_removed_support_policy == "exclude") {
                return;
            }
            throw std::runtime_error(
                "unknown missing_removed_support_policy: " +
                config.missing_removed_support_policy);
        }
        on_record(record);
        ++kept_records;
    };

    auto appendJsonRecord = [&](const Json::Value& value, const std::string& key) {
        const auto record = recordFromJson(
            value, key, source.source_id, source.source_mask,
            change_type, metadata_path, contract, config);
        appendSourceRecord(
            record,
            metadata_path.string() + " source_id=" + source.source_id +
                " change_type=" + change_type + " voxel_key=" + key);
    };

    const std::string records_path_value = metadata.get("records_path", "").asString();
    if (!records_path_value.empty()) {
        const auto records_path = resolveRecordsPath(metadata_path, records_path_value);
        const std::string records_format = metadata.get("records_format", "jsonl").asString();
        if (records_format == "bin") {
            std::ifstream in(records_path, std::ios::binary);
            if (!in) throw std::runtime_error("failed to open metadata records binary: " + records_path.string());
            std::string magic(std::strlen(iu::kMetadataRecordsBinaryMagicV1), '\0');
            in.read(magic.data(), static_cast<std::streamsize>(magic.size()));
            if (!in || magic != iu::kMetadataRecordsBinaryMagicV1) {
                throw std::runtime_error(
                    "invalid metadata records binary magic: " + records_path.string());
            }
            std::uint64_t record_index = 0;
            while (true) {
                SourceRecord record;
                const bool ok = readMetadataRecordBinary(
                    in, record, source.source_id, source.source_mask, change_type,
                    metadata_path, contract, config, record_index + 1);
                if (!ok) break;
                ++record_index;
                appendSourceRecord(
                    record,
                    metadata_path.string() + " source_id=" + source.source_id +
                        " change_type=" + change_type +
                        " record_index=" + std::to_string(record_index));
            }
            if (!in.eof()) {
                throw std::runtime_error(
                    "failed while reading metadata records binary: " + records_path.string());
            }
        } else if (records_format == "jsonl") {
            std::ifstream in(records_path);
            if (!in) throw std::runtime_error("failed to open metadata records JSONL: " + records_path.string());
            std::string line;
            std::uint64_t line_no = 0;
            while (std::getline(in, line)) {
                ++line_no;
                if (line.empty()) continue;
                Json::Value value;
                std::string error;
                if (!internal::parseJsonLine(line, value, error)) {
                    throw std::runtime_error(
                        "failed to parse metadata records JSONL " + records_path.string() +
                        ":" + std::to_string(line_no) + ": " + error);
                }
                const VoxelKey voxel = internal::parseVoxelKey(
                    value, records_path.string() + ":" + std::to_string(line_no));
                appendJsonRecord(value, voxel.str());
            }
        } else {
            throw std::runtime_error(
                "unsupported metadata records_format for records_path: " +
                records_format + " in " + metadata_path.string());
        }
        if (metadata.isMember("records_count") &&
            metadata["records_count"].asUInt64() != metadata_records_seen) {
            throw std::runtime_error("metadata records_count mismatch for source_id=" +
                                     source.source_id + " change_type=" + change_type);
        }
    } else {
        const Json::Value& records_json = metadata["records"];
        if (!records_json.isObject()) {
            throw std::runtime_error("metadata records must be object or records_path must be set: " +
                                     metadata_path.string());
        }
        if (records_json.size() != pcd_points.size()) {
            throw std::runtime_error("metadata/PCD count mismatch for source_id=" + source.source_id +
                                     " change_type=" + change_type);
        }
        for (const auto& key : records_json.getMemberNames()) {
            appendJsonRecord(records_json[key], key);
        }
    }
    if (pcd_counter != metadata_counter) {
        std::ostringstream msg;
        msg << "PCD/metadata voxel Counter mismatch for source_id=" << source.source_id
            << " change_type=" << change_type << " pcd_path=" << pcd_path
            << " metadata_path=" << metadata_path;
        throw std::runtime_error(msg.str());
    }
}

struct VoxelEvidence {
    VoxelKey voxel;
    std::vector<SourceRecord> added;
    std::vector<SourceRecord> removed;
    std::vector<std::string> internal_conflict_source_ids;
};

struct SourceEvidenceStatistics {
    std::uint64_t raw_added_source_voxels{0};
    std::uint64_t raw_removed_source_voxels{0};
    std::uint64_t low_confidence_added_source_voxels{0};
    std::uint64_t low_confidence_removed_source_voxels{0};
    std::uint64_t source_internal_conflict_voxels{0};
    std::uint64_t valid_added_source_voxels{0};
    std::uint64_t valid_removed_source_voxels{0};
};

struct DecisionRecord {
    VoxelKey voxel;
    std::string decision;
    std::string reason;
    double S_add{0.0};
    double S_remove{0.0};
    double confidence_gap{0.0};
};

double effectiveConfidence(
    const SourceRecord& record,
    const std::string& confidence_mode) {
    if (record.confidence_status != "ok") return 0.0;
    if (confidence_mode == "none") return 1.0;
    if ((confidence_mode == "time_only" || confidence_mode == "time_distance") &&
        !record.has_C_time) {
        throw std::runtime_error("C_time is required for confidence_mode=" + confidence_mode);
    }
    if ((confidence_mode == "distance_only" || confidence_mode == "time_distance") &&
        !record.has_C_dist) {
        throw std::runtime_error("C_dist is required for confidence_mode=" + confidence_mode);
    }
    if (confidence_mode == "time_only") return record.C_time;
    if (confidence_mode == "distance_only") return record.C_dist;
    return record.C_time * record.C_dist;
}

std::vector<SourceRecord> perSourceMaximum(
    const std::vector<SourceRecord>& records,
    const FusionConfig& config,
    std::uint64_t& raw_source_voxels,
    std::uint64_t& low_confidence_source_voxels) {
    std::map<std::string, SourceRecord> maxima;
    for (auto record : records) {
        record.C_point = effectiveConfidence(record, config.confidence_mode);
        auto it = maxima.find(record.source_id);
        if (it == maxima.end() || record.C_point > it->second.C_point) {
            maxima[record.source_id] = record;
        }
    }
    raw_source_voxels += maxima.size();
    std::vector<SourceRecord> result;
    for (auto& [source_id, record] : maxima) {
        (void)source_id;
        if (record.C_point >= config.tau_source_evidence) {
            result.push_back(std::move(record));
        } else {
            ++low_confidence_source_voxels;
        }
    }
    return result;
}

void normalizeEvidence(
    VoxelEvidence& evidence,
    const FusionConfig& config,
    SourceEvidenceStatistics& statistics) {
    evidence.added = perSourceMaximum(
        evidence.added, config,
        statistics.raw_added_source_voxels,
        statistics.low_confidence_added_source_voxels);
    evidence.removed = perSourceMaximum(
        evidence.removed, config,
        statistics.raw_removed_source_voxels,
        statistics.low_confidence_removed_source_voxels);
    std::set<std::string> added_sources;
    for (const auto& record : evidence.added) added_sources.insert(record.source_id);
    std::set<std::string> conflicts;
    for (const auto& record : evidence.removed) {
        if (added_sources.count(record.source_id) > 0) conflicts.insert(record.source_id);
    }
    evidence.internal_conflict_source_ids.assign(conflicts.begin(), conflicts.end());
    statistics.source_internal_conflict_voxels += conflicts.size();
    const auto is_conflicted = [&](const SourceRecord& record) {
        return conflicts.count(record.source_id) > 0;
    };
    evidence.added.erase(
        std::remove_if(evidence.added.begin(), evidence.added.end(), is_conflicted),
        evidence.added.end());
    evidence.removed.erase(
        std::remove_if(evidence.removed.begin(), evidence.removed.end(), is_conflicted),
        evidence.removed.end());
    statistics.valid_added_source_voxels += evidence.added.size();
    statistics.valid_removed_source_voxels += evidence.removed.size();
}

double evidenceScore(const std::vector<SourceRecord>& records) {
    double complement = 1.0;
    for (const auto& record : records) complement *= 1.0 - record.C_point;
    return 1.0 - complement;
}

std::pair<std::string, std::string> decide(
    double s_add,
    double s_remove,
    const FusionConfig& config) {
    const double difference = s_add - s_remove;
    const bool add_reached = s_add >= config.tau_add;
    const bool remove_reached = s_remove >= config.tau_remove;
    if (add_reached && difference >= config.tau_conflict) {
        return {"fused_added", "add_threshold_and_margin"};
    }
    if (remove_reached && -difference >= config.tau_conflict) {
        return {"fused_removed", "remove_threshold_and_margin"};
    }
    if (add_reached && remove_reached &&
        std::abs(difference) < config.tau_conflict) {
        return {"conflict", "both_thresholds_without_margin"};
    }
    return {"insufficient_evidence", "threshold_or_margin_not_reached"};
}

int decisionCode(const std::string& decision) {
    if (decision == "fused_added") return 1;
    if (decision == "fused_removed") return 2;
    if (decision == "conflict") return 3;
    return 0;
}

int maskFor(const std::vector<SourceRecord>& records) {
    int mask = 0;
    for (const auto& record : records) mask |= record.source_mask;
    return mask;
}

Json::Value sourceIdsFor(const std::vector<SourceRecord>& records) {
    Json::Value array(Json::arrayValue);
    for (const auto& record : records) array.append(record.source_id);
    return array;
}

int neighborCount(const VoxelKey& voxel, const std::unordered_set<VoxelKey, VoxelKeyHash>& keys) {
    int count = 0;
    for (int dx = -1; dx <= 1; ++dx) {
        for (int dy = -1; dy <= 1; ++dy) {
            for (int dz = -1; dz <= 1; ++dz) {
                if (dx == 0 && dy == 0 && dz == 0) continue;
                if (keys.count({voxel.x + dx, voxel.y + dy, voxel.z + dz}) > 0) {
                    ++count;
                }
            }
        }
    }
    return count;
}

std::optional<double> updateTimeSuggestion(const Json::Value& metadata, const FusionConfig& config) {
    const double last = metadata.get("last_update_time", 0.0).asDouble();
    if (config.map_update_time_mode == "none") return std::nullopt;
    if (config.map_update_time_mode == "after_last_update") {
        return last + config.map_update_time_delta_seconds;
    }
    if (config.map_update_time_mode == "manual") {
        if (!std::isfinite(config.map_update_time) || config.map_update_time <= last) {
            throw std::runtime_error("manual map_update_time must be greater than last_update_time");
        }
        return config.map_update_time;
    }
    if (config.map_update_time_mode == "now_or_after_last_update") {
        const double now = static_cast<double>(
            std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::system_clock::now().time_since_epoch()).count()) / 1000.0;
        return std::max(now, last + config.map_update_time_delta_seconds);
    }
    throw std::runtime_error("unknown map_update_time_mode: " + config.map_update_time_mode);
}

void incrementJsonCounter(Json::Value& object, const std::string& key) {
    object[key] = Json::UInt64(object.get(key, Json::UInt64(0)).asUInt64() + 1);
}

std::string boundaryKey(const SourceRecord& record) {
    if (!record.has_boundary_refine) return "unknown";
    return record.boundary_refine ? "boundary_refine" : "accepted_change_cell";
}

void incrementDecisionSourceCounters(
    Json::Value& object,
    const std::vector<SourceRecord>& records,
    const std::string& change_type,
    const std::string& decision,
    bool excluded) {
    for (const auto& record : records) {
        const std::string prefix = change_type + ":" + record.confidence_source;
        incrementJsonCounter(object, prefix + ":" + decision);
        if (excluded) incrementJsonCounter(object, prefix + ":excluded");
    }
}

void incrementBoundaryCounters(
    Json::Value& object,
    const std::vector<SourceRecord>& records,
    const std::string& decision,
    bool excluded) {
    for (const auto& record : records) {
        incrementJsonCounter(object, boundaryKey(record) + ":" + decision);
        if (excluded) incrementJsonCounter(object, boundaryKey(record) + ":excluded");
    }
}

void incrementRegionCounters(
    Json::Value& object,
    const std::vector<SourceRecord>& records,
    const std::string& decision) {
    for (const auto& record : records) {
        if (!record.has_region_id) continue;
        incrementJsonCounter(object, std::to_string(record.region_id) + ":" + decision);
    }
}

} // namespace

FusionResult runFusion(const FusionConfig& config) {
    const auto overall_start = SteadyClock::now();
    FusionTiming timing;
    timing.config_load_seconds = config.config_load_seconds;
    const Json::Value target_metadata = readJsonFile(config.metadata_path);
    if (target_metadata.get("map_id", "").asString() != config.map_id ||
        target_metadata.get("version_id", "").asString() != config.target_version_id) {
        throw std::runtime_error("fusion config map/version does not match target metadata");
    }
    if (!std::isfinite(config.T_end - config.T_start) ||
        !(config.T_end - config.T_start > 0.0)) {
        throw std::runtime_error("fusion_task T_end - T_start must be positive");
    }
    const auto contract = loadCoordinateContract(config.metadata_path);
    std::set<std::string> source_ids;
    std::set<int> source_masks;
    std::optional<std::string> confidence_config_id;
    std::map<std::string, std::string> source_time_signatures;
    TimeAlignmentSummaryState time_alignment_summary;
    std::map<std::string, SourceInputStats> source_input_stats;
    std::unordered_map<VoxelKey, VoxelEvidence, VoxelKeyHash> evidence_table;
    for (const auto& source : config.sources) {
        const auto validation_start = SteadyClock::now();
        if (!source_ids.insert(source.source_id).second) {
            throw std::runtime_error("duplicate source_id: " + source.source_id);
        }
        if (!source_masks.insert(source.source_mask).second) {
            throw std::runtime_error("duplicate source_mask: " + std::to_string(source.source_mask));
        }
        auto& stats = source_input_stats[source.source_id];
        timing.input_validation_seconds += secondsSince(validation_start);

        const auto added_load_start = SteadyClock::now();
        loadSourceChange(
            source, "added", source.added_pcd, source.added_metadata,
            contract, config, confidence_config_id, source_time_signatures,
            stats.added, time_alignment_summary,
            [&](const SourceRecord& record) {
                auto& evidence = evidence_table[record.voxel];
                evidence.voxel = record.voxel;
                evidence.added.push_back(record);
            });
        timing.source_input_load_seconds += secondsSince(added_load_start);

        const auto removed_load_start = SteadyClock::now();
        loadSourceChange(
            source, "removed", source.removed_pcd, source.removed_metadata,
            contract, config, confidence_config_id, source_time_signatures,
            stats.removed, time_alignment_summary,
            [&](const SourceRecord& record) {
                auto& evidence = evidence_table[record.voxel];
                evidence.voxel = record.voxel;
                evidence.removed.push_back(record);
            });
        timing.source_input_load_seconds += secondsSince(removed_load_start);
    }

    FusionResult result;
    const bool collect_analysis_rows =
        !config.fused_all_with_attr.empty() ||
        config.report_mode == "full" ||
        config.report_mode == "per_voxel";
    Json::Value rows(Json::arrayValue);
    std::unordered_set<VoxelKey, VoxelKeyHash> added_keys;
    std::unordered_set<VoxelKey, VoxelKeyHash> removed_keys;
    std::vector<DecisionRecord> decisions;
    SourceEvidenceStatistics source_evidence_statistics;
    auto decision_start = SteadyClock::now();
    for (auto& [voxel, evidence] : evidence_table) {
        normalizeEvidence(evidence, config, source_evidence_statistics);
        const double s_add = evidenceScore(evidence.added);
        const double s_remove = evidenceScore(evidence.removed);
        const auto [decision, reason] = decide(s_add, s_remove, config);
        const double confidence_gap = std::abs(s_add - s_remove);
        decisions.push_back(
            {voxel, decision, reason, s_add, s_remove, confidence_gap});
        if (decision == "fused_added") added_keys.insert(voxel);
        if (decision == "fused_removed") removed_keys.insert(voxel);
    }
    timing.fusion_decision_seconds += secondsSince(decision_start);

    std::size_t fused_added_voxels = 0;
    std::size_t fused_removed_voxels = 0;
    std::size_t conflict_voxels = 0;
    std::size_t insufficient_evidence_voxels = 0;
    std::size_t zero_confidence_evidence_voxels = 0;
    std::size_t single_source_added = 0;
    std::size_t multi_source_added = 0;
    std::size_t single_source_removed = 0;
    std::size_t multi_source_removed = 0;
    std::size_t isolated_added = 0;
    std::size_t isolated_removed = 0;
    std::size_t excluded_added = 0;
    std::size_t excluded_removed = 0;
    Json::Value insufficient_evidence_breakdown(Json::objectValue);
    Json::Value insufficient_evidence_by_change_status(Json::objectValue);
    Json::Value source_only_added_by_source(Json::objectValue);
    Json::Value source_only_removed_by_source(Json::objectValue);
    Json::Value conflict_by_region_id(Json::objectValue);
    Json::Value added_inside_removed_region(Json::objectValue);
    Json::Value removed_suppressed_by_added(Json::objectValue);
    Json::Value decision_by_confidence_source(Json::objectValue);
    Json::Value decision_by_boundary_refine(Json::objectValue);

    decision_start = SteadyClock::now();
    for (const auto& record : decisions) {
        const auto& voxel = record.voxel;
        const auto& decision = record.decision;
        const auto& evidence = evidence_table.at(voxel);
        const double s_add = record.S_add;
        const double s_remove = record.S_remove;
        const bool is_added = decision == "fused_added";
        const bool is_removed = decision == "fused_removed";
        const bool is_conflict = decision == "conflict";
        const bool is_insufficient = decision == "insufficient_evidence";
        std::set<std::string> union_source_ids;
        for (const auto& source_record : evidence.added) {
            union_source_ids.insert(source_record.source_id);
        }
        for (const auto& source_record : evidence.removed) {
            union_source_ids.insert(source_record.source_id);
        }
        const int source_count = is_added
            ? static_cast<int>(evidence.added.size())
            : (is_removed ? static_cast<int>(evidence.removed.size())
                          : static_cast<int>(union_source_ids.size()));
        bool isolated = false;
        if (is_added) {
            const auto isolated_start = SteadyClock::now();
            isolated = neighborCount(voxel, added_keys) < config.isolated_neighbor_threshold;
            timing.isolated_noise_analysis_seconds += secondsSince(isolated_start);
            isolated_added += isolated ? 1 : 0;
        } else if (is_removed) {
            const auto isolated_start = SteadyClock::now();
            isolated = neighborCount(voxel, removed_keys) < config.isolated_neighbor_threshold;
            timing.isolated_noise_analysis_seconds += secondsSince(isolated_start);
            isolated_removed += isolated ? 1 : 0;
        }
        const bool excluded = isolated && config.isolated_noise_policy == "exclude_from_update";
        const PointXYZ center = contract.voxelToWorld(voxel);
        incrementDecisionSourceCounters(
            decision_by_confidence_source, evidence.added, "added", decision, excluded);
        incrementDecisionSourceCounters(
            decision_by_confidence_source, evidence.removed, "removed", decision, excluded);
        incrementBoundaryCounters(decision_by_boundary_refine, evidence.removed, decision, excluded);
        if (is_conflict) incrementRegionCounters(conflict_by_region_id, evidence.removed, decision);
        if (is_added && !evidence.removed.empty()) {
            incrementJsonCounter(added_inside_removed_region, "total");
            incrementRegionCounters(added_inside_removed_region, evidence.removed, decision);
        }
        if (!is_removed && !evidence.removed.empty() && !evidence.added.empty()) {
            incrementJsonCounter(removed_suppressed_by_added, "total");
            incrementRegionCounters(removed_suppressed_by_added, evidence.removed, decision);
        }
        if (is_added) {
            ++fused_added_voxels;
            if (source_count == 1) ++single_source_added; else ++multi_source_added;
            if (evidence.added.size() == 1) {
                incrementJsonCounter(source_only_added_by_source, evidence.added.front().source_id);
            }
            if (excluded) ++excluded_added; else result.fused_added.push_back(center);
        } else if (is_removed) {
            ++fused_removed_voxels;
            if (source_count == 1) ++single_source_removed; else ++multi_source_removed;
            if (evidence.removed.size() == 1) {
                incrementJsonCounter(source_only_removed_by_source, evidence.removed.front().source_id);
            }
            if (excluded) ++excluded_removed; else result.fused_removed.push_back(center);
        } else if (is_conflict) {
            ++conflict_voxels;
            result.conflicts.push_back(center);
        } else if (is_insufficient) {
            ++insufficient_evidence_voxels;
            if (s_add == 0.0 && s_remove == 0.0) {
                ++zero_confidence_evidence_voxels;
            }
            if (!evidence.added.empty() && !evidence.removed.empty()) {
                incrementJsonCounter(insufficient_evidence_breakdown, "mixed_below_decision_rule");
            } else if (!evidence.added.empty()) {
                incrementJsonCounter(insufficient_evidence_breakdown, "added_below_decision_rule");
            } else if (!evidence.removed.empty()) {
                incrementJsonCounter(insufficient_evidence_breakdown, "removed_below_decision_rule");
            } else if (!evidence.internal_conflict_source_ids.empty()) {
                incrementJsonCounter(insufficient_evidence_breakdown, "source_internal_conflict_only");
            } else {
                incrementJsonCounter(insufficient_evidence_breakdown, "below_source_evidence_threshold");
            }
            for (const auto& record : evidence.added) {
                incrementJsonCounter(
                    insufficient_evidence_by_change_status,
                    "added:" + record.confidence_status);
            }
            for (const auto& record : evidence.removed) {
                incrementJsonCounter(
                    insufficient_evidence_by_change_status,
                    "removed:" + record.confidence_status);
            }
        } else if (!is_insufficient) {
            throw std::runtime_error("unknown fusion decision: " + decision);
        }
        if (collect_analysis_rows) {
            Json::Value row;
            row["voxel_key"] = voxel.str();
            row["voxel_i"] = voxel.x;
            row["voxel_j"] = voxel.y;
            row["voxel_k"] = voxel.z;
            row["x"] = center.x;
            row["y"] = center.y;
            row["z"] = center.z;
            row["S_add"] = s_add;
            row["S_remove"] = s_remove;
            row["confidence"] = std::max(s_add, s_remove);
            row["confidence_gap"] = record.confidence_gap;
            row["decision_type"] = decision;
            row["decision_reason"] = record.reason;
            row["decision_code"] = decisionCode(decision);
            row["source_count"] = Json::UInt(source_count);
            row["internal_conflict_source_ids"] = Json::arrayValue;
            for (const auto& source_id : evidence.internal_conflict_source_ids) {
                row["internal_conflict_source_ids"].append(source_id);
            }
            row["add_source_mask"] = Json::UInt(maskFor(evidence.added));
            row["remove_source_mask"] = Json::UInt(maskFor(evidence.removed));
            row["added_source_ids"] = sourceIdsFor(evidence.added);
            row["removed_source_ids"] = sourceIdsFor(evidence.removed);
            row["isolated_noise"] = isolated;
            row["excluded_from_update"] = excluded;
            rows.append(row);
        }
    }
    timing.fusion_decision_seconds += secondsSince(decision_start);
    result.analysis_rows = rows;
    result.report["schema_version"] = "multi_source_fusion_report_v2";
    result.report["task_id"] = config.task_id;
    result.report["map_id"] = config.map_id;
    result.report["target_version_id"] = config.target_version_id;
    result.report["coordinate_contract_hash"] = contract.hash;
    result.report["T_start"] = config.T_start;
    result.report["T_end"] = config.T_end;
    result.report["time_reference"] = config.time_reference;
    result.report["confidence_config_id"] = confidence_config_id.value_or("");
    result.report["fusion_method"]["algorithm"] = "paper_3_3_2";
    result.report["fusion_method"]["confidence_mode"] = config.confidence_mode;
    result.report["fusion_method"]["source_aggregation"] = "per_source_max";
    result.report["fusion_method"]["cross_source_aggregation"] = "probabilistic_or";
    result.report["fusion_method"]["source_internal_conflict_policy"] =
        "exclude_both_directions";
    result.report["fusion_method"]["tau_source_evidence"] = config.tau_source_evidence;
    result.report["fusion_method"]["tau_add"] = config.tau_add;
    result.report["fusion_method"]["tau_remove"] = config.tau_remove;
    result.report["fusion_method"]["tau_conflict"] = config.tau_conflict;
    if (auto update_time = updateTimeSuggestion(target_metadata, config)) {
        result.report["map_update_time_suggestion"] = *update_time;
    } else {
        result.report["map_update_time_suggestion"] = Json::Value();
    }
    result.report["total_evidence_voxels"] = Json::UInt64(evidence_table.size());
    result.report["fused_added_voxels"] = Json::UInt64(fused_added_voxels);
    result.report["fused_removed_voxels"] = Json::UInt64(fused_removed_voxels);
    result.report["conflict_voxels"] = Json::UInt64(conflict_voxels);
    result.report["insufficient_evidence_voxels"] =
        Json::UInt64(insufficient_evidence_voxels);
    result.report["zero_confidence_evidence_voxels"] =
        Json::UInt64(zero_confidence_evidence_voxels);
    result.report["insufficient_evidence_breakdown"] = insufficient_evidence_breakdown;
    result.report["insufficient_evidence_by_change_status"] =
        insufficient_evidence_by_change_status;
    result.report["source_internal_conflict_source_voxels"] = Json::UInt64(
        source_evidence_statistics.source_internal_conflict_voxels);
    auto& source_statistics = result.report["source_evidence_statistics"];
    source_statistics["raw_added_source_voxels"] = Json::UInt64(
        source_evidence_statistics.raw_added_source_voxels);
    source_statistics["raw_removed_source_voxels"] = Json::UInt64(
        source_evidence_statistics.raw_removed_source_voxels);
    source_statistics["low_confidence_added_source_voxels"] = Json::UInt64(
        source_evidence_statistics.low_confidence_added_source_voxels);
    source_statistics["low_confidence_removed_source_voxels"] = Json::UInt64(
        source_evidence_statistics.low_confidence_removed_source_voxels);
    source_statistics["source_internal_conflict_voxels"] = Json::UInt64(
        source_evidence_statistics.source_internal_conflict_voxels);
    source_statistics["valid_added_source_voxels"] = Json::UInt64(
        source_evidence_statistics.valid_added_source_voxels);
    source_statistics["valid_removed_source_voxels"] = Json::UInt64(
        source_evidence_statistics.valid_removed_source_voxels);
    result.report["source_only_added_by_source"] = source_only_added_by_source;
    result.report["source_only_removed_by_source"] = source_only_removed_by_source;
    result.report["conflict_by_region_id"] = conflict_by_region_id;
    result.report["added_inside_removed_region"] = added_inside_removed_region;
    result.report["removed_suppressed_by_added"] = removed_suppressed_by_added;
    result.report["decision_by_confidence_source"] = decision_by_confidence_source;
    result.report["decision_by_boundary_refine"] = decision_by_boundary_refine;
    result.report["source_input_statistics"] = sourceInputStatisticsJson(source_input_stats);
    result.report["time_alignment_summary"] = buildTimeAlignmentSummary(time_alignment_summary);
    const std::uint64_t accounted_voxels =
        fused_added_voxels + fused_removed_voxels + conflict_voxels +
        insufficient_evidence_voxels;
    if (accounted_voxels != evidence_table.size()) {
        throw std::runtime_error("fusion decision accounting does not close");
    }
    result.report["decision_accounting"]["accounted_voxels"] =
        Json::UInt64(accounted_voxels);
    result.report["decision_accounting"]["unaccounted_voxels"] =
        Json::UInt64(evidence_table.size() - accounted_voxels);
    result.report["single_source_added"] = Json::UInt64(single_source_added);
    result.report["multi_source_added"] = Json::UInt64(multi_source_added);
    result.report["single_source_removed"] = Json::UInt64(single_source_removed);
    result.report["multi_source_removed"] = Json::UInt64(multi_source_removed);
    result.report["isolated_added_voxels"] = Json::UInt64(isolated_added);
    result.report["isolated_removed_voxels"] = Json::UInt64(isolated_removed);
    result.report["excluded_added_voxels"] = Json::UInt64(excluded_added);
    result.report["excluded_removed_voxels"] = Json::UInt64(excluded_removed);
    result.report["output_counts"]["fused_added_points"] = Json::UInt64(result.fused_added.size());
    result.report["output_counts"]["fused_removed_points"] = Json::UInt64(result.fused_removed.size());
    result.report["output_counts"]["conflict_points"] = Json::UInt64(result.conflicts.size());
    if (result.fused_added.size() != fused_added_voxels - excluded_added) {
        throw std::runtime_error("fused added output count does not close");
    }
    if (result.fused_removed.size() != fused_removed_voxels - excluded_removed) {
        throw std::runtime_error("fused removed output count does not close");
    }
    if (config.report_mode == "full" || config.report_mode == "per_voxel") {
        result.report["per_voxel_records"] = rows;
    } else {
        result.report["per_voxel_records"] = Json::arrayValue;
    }
    timing.overall_fusion_seconds = secondsSince(overall_start);
    result.report["timing"] = timing.toJson();
    result.report["resource_statistics"]["peak_rss_mb"] = peakRssMb();
    result.report["resource_statistics"]["peak_rss_source"] =
        "getrusage_ru_maxrss";
    return result;
}

} // namespace multi_source_fusion
