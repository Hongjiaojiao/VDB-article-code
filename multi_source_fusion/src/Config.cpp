#include "multi_source_fusion/MultiSourceFusion.h"

#include "multi_source_fusion/internal/Utils.h"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace multi_source_fusion {
namespace iu = internal;
namespace {

void requirePath(const std::filesystem::path& path, const std::string& field) {
    if (path.empty()) throw std::runtime_error("missing config field: " + field);
}

void validateTimeWindow(double start, double end, const std::string& context) {
    if (!std::isfinite(start) || !std::isfinite(end) || !(end > start)) {
        throw std::runtime_error(context + " requires finite T_end > T_start");
    }
}

void validateTimeReference(const std::string& value, const std::string& context) {
    if (value != "T_start" && value != "T_end") {
        throw std::runtime_error(context + " unknown time_reference: " + value);
    }
}

void validateUnitRange(double value, const std::string& field) {
    if (!std::isfinite(value) || value < 0.0 || value > 1.0) {
        throw std::runtime_error(field + " must be finite in [0,1]");
    }
}

struct SourceTimeAlignmentEntry {
    std::string source_id;
    std::filesystem::path observation_export_report_path;
    double task_start_offset_seconds{0.0};
    double scale{1.0};
};

Json::Value readJson(const std::filesystem::path& path, const std::string& context) {
    if (path.empty()) throw std::runtime_error(context + " path is empty");
    return readJsonFile(path);
}

double requireFiniteJsonDouble(
    const Json::Value& root,
    const std::string& key,
    const std::string& context) {
    if (!root.isMember(key)) {
        throw std::runtime_error(context + " missing JSON field: " + key);
    }
    const double value = root[key].asDouble();
    if (!std::isfinite(value)) {
        throw std::runtime_error(context + " JSON field is not finite: " + key);
    }
    return value;
}

std::uint64_t requireJsonUInt64(
    const Json::Value& root,
    const std::string& key,
    const std::string& context) {
    if (!root.isMember(key)) {
        throw std::runtime_error(context + " missing JSON field: " + key);
    }
    return root[key].asUInt64();
}

} // namespace

FusionConfig loadFusionConfig(const std::filesystem::path& config_path) {
    YAML::Node root = YAML::LoadFile(config_path.string());
    FusionConfig config;
    config.map_id = iu::requireString(root["map"]["map_id"], "map.map_id");
    config.target_version_id =
        iu::requireString(root["map"]["target_version_id"], "map.target_version_id");
    config.metadata_path = iu::getPath(root["map"]["metadata_path"]);
    config.manifest_path = iu::getPath(root["map"]["manifest_path"]);
    config.task_id = iu::getString(root["fusion_task"]["task_id"], "");
    config.T_start = iu::getDouble(root["fusion_task"]["T_start"], 0.0);
    config.T_end = iu::getDouble(root["fusion_task"]["T_end"], 0.0);
    config.time_reference = iu::getString(root["fusion_task"]["time_reference"], "T_end");
    validateTimeWindow(config.T_start, config.T_end, "fusion_task");
    validateTimeReference(config.time_reference, "fusion_task");
    requirePath(config.metadata_path, "map.metadata_path");
    requirePath(config.manifest_path, "map.manifest_path");
    if (!root["sources"] || !root["sources"].IsSequence()) {
        throw std::runtime_error("sources must be a non-empty sequence: " + config_path.string());
    }
    for (const auto& source_node : root["sources"]) {
        SourceInput source;
        source.source_id = iu::requireString(source_node["source_id"], "sources[].source_id");
        source.source_mask = source_node["source_mask"].as<int>();
        if (source.source_mask <= 0) {
            throw std::runtime_error("sources[].source_mask must be positive: " + source.source_id);
        }
        source.added_pcd = iu::getPath(source_node["added_pcd"]);
        source.added_metadata = iu::getPath(source_node["added_metadata"]);
        source.removed_pcd = iu::getPath(source_node["removed_pcd"]);
        source.removed_metadata = iu::getPath(source_node["removed_metadata"]);
        requirePath(source.added_pcd, "sources[].added_pcd");
        requirePath(source.added_metadata, "sources[].added_metadata");
        requirePath(source.removed_pcd, "sources[].removed_pcd");
        requirePath(source.removed_metadata, "sources[].removed_metadata");
        config.sources.push_back(source);
    }
    if (config.sources.empty()) {
        throw std::runtime_error("sources must be a non-empty sequence: " + config_path.string());
    }
    const YAML::Node fusion_params = root["fusion_params"];
    if (!fusion_params) {
        throw std::runtime_error("missing config field: fusion_params");
    }
    if (fusion_params["theta_conflict"] || fusion_params["consistency_bonus"] ||
        fusion_params["consistency_bonus_max"] ||
        fusion_params["remove_confidence_filter"] ||
        fusion_params["single_source_remove_min_confidence_gap"] ||
        fusion_params["multi_source_remove_min_confidence_gap"]) {
        throw std::runtime_error(
            "legacy fusion fields are not supported; use confidence_mode, "
            "tau_source_evidence, tau_add, tau_remove and tau_conflict");
    }
    config.confidence_mode =
        iu::getString(fusion_params["confidence_mode"], "time_distance");
    config.tau_source_evidence =
        iu::getDouble(fusion_params["tau_source_evidence"], 0.10);
    config.tau_add = iu::getDouble(fusion_params["tau_add"], 0.50);
    config.tau_remove = iu::getDouble(fusion_params["tau_remove"], 0.65);
    config.tau_conflict = iu::getDouble(fusion_params["tau_conflict"], 0.20);
    if (config.confidence_mode != "none" &&
        config.confidence_mode != "time_only" &&
        config.confidence_mode != "distance_only" &&
        config.confidence_mode != "time_distance") {
        throw std::runtime_error("unknown confidence_mode: " + config.confidence_mode);
    }
    validateUnitRange(config.tau_source_evidence, "fusion_params.tau_source_evidence");
    validateUnitRange(config.tau_add, "fusion_params.tau_add");
    validateUnitRange(config.tau_remove, "fusion_params.tau_remove");
    validateUnitRange(config.tau_conflict, "fusion_params.tau_conflict");
    if (!(config.tau_remove > config.tau_add)) {
        throw std::runtime_error("fusion_params requires tau_remove > tau_add");
    }
    config.isolated_neighbor_threshold =
        iu::getInt(root["fusion_params"]["isolated_neighbor_threshold"], 2);
    if (config.isolated_neighbor_threshold < 0 || config.isolated_neighbor_threshold > 26) {
        throw std::runtime_error("fusion_params.isolated_neighbor_threshold must be in [0,26]");
    }
    config.isolated_noise_policy =
        iu::getString(root["fusion_params"]["isolated_noise_policy"], "mark_only");
    config.missing_removed_support_policy =
        iu::getString(root["fusion_params"]["missing_removed_support_policy"], "error");
    config.report_mode = iu::getString(root["fusion_params"]["report_mode"], "summary");
    if (config.isolated_noise_policy != "mark_only" &&
        config.isolated_noise_policy != "exclude_from_update") {
        throw std::runtime_error("unknown isolated_noise_policy: " + config.isolated_noise_policy);
    }
    if (config.missing_removed_support_policy != "error" &&
        config.missing_removed_support_policy != "exclude") {
        throw std::runtime_error(
            "unknown missing_removed_support_policy: " +
            config.missing_removed_support_policy);
    }
    if (config.report_mode != "summary" && config.report_mode != "full" &&
        config.report_mode != "per_voxel") {
        throw std::runtime_error("unknown report_mode: " + config.report_mode);
    }
    config.map_update_time_mode =
        iu::getString(root["update"]["map_update_time_mode"], "now_or_after_last_update");
    config.map_update_time_delta_seconds =
        iu::getDouble(root["update"]["map_update_time_delta_seconds"], 0.001);
    config.map_update_time = iu::getDouble(root["update"]["map_update_time"], 0.0);
    config.fused_added_points = iu::getPath(root["outputs"]["fused_added_points"]);
    config.fused_removed_points = iu::getPath(root["outputs"]["fused_removed_points"]);
    config.fused_all_with_attr = iu::getPath(root["outputs"]["fused_all_with_attr"]);
    config.conflict_voxels = iu::getPath(root["outputs"]["conflict_voxels"]);
    config.fusion_report = iu::getPath(root["outputs"]["fusion_report"]);
    requirePath(config.fused_added_points, "outputs.fused_added_points");
    requirePath(config.fused_removed_points, "outputs.fused_removed_points");
    requirePath(config.fusion_report, "outputs.fusion_report");
    return config;
}

SourceMetadataBuildConfig loadSourceMetadataBuildConfig(const std::filesystem::path& config_path) {
    YAML::Node root = YAML::LoadFile(config_path.string());
    SourceMetadataBuildConfig config;
    config.source_id = iu::requireString(root["source"]["source_id"], "source.source_id");
    config.source_mask = root["source"]["source_mask"].as<int>();
    config.observations_path = iu::getPath(root["source"]["observations_path"]);
    if (root["source"]["observation_summary_json"]) {
        throw std::runtime_error(
            "source.observation_summary_json is no longer supported; "
            "use source.observations_path with MSF_OBS_BIN_V2 .bin");
    }
    config.observation_export_report_path =
        iu::getPath(root["source"]["observation_export_report"]);
    config.added_pcd = iu::getPath(root["change"]["added_pcd"]);
    config.removed_pcd = iu::getPath(root["change"]["removed_pcd"]);
    config.summary_json = iu::getPath(root["change"]["summary_json"]);
    config.metadata_path = iu::getPath(root["map"]["metadata_path"]);
    config.T_start = iu::getDouble(root["fusion_task"]["T_start"], 0.0);
    config.T_end = iu::getDouble(root["fusion_task"]["T_end"], 0.0);
    config.time_reference = iu::getString(root["fusion_task"]["time_reference"], "T_end");
    validateTimeWindow(config.T_start, config.T_end, "fusion_task");
    validateTimeReference(config.time_reference, "fusion_task");
    if (root["time_alignment"]) {
        config.time_alignment_enabled = true;
        config.time_alignment_id =
            iu::requireString(root["time_alignment"]["alignment_id"], "time_alignment.alignment_id");
        config.time_alignment_mode =
            iu::getString(root["time_alignment"]["mode"], "global_source_offset");
        if (config.time_alignment_mode != "global_source_offset") {
            throw std::runtime_error(
                "time_alignment.mode must be global_source_offset");
        }
        config.out_of_window_policy =
            iu::getString(root["time_alignment"]["out_of_window_policy"], "error");
        if (config.out_of_window_policy != "error") {
            throw std::runtime_error(
                "time_alignment.out_of_window_policy must be error");
        }
        if (root["time_alignment"]["scale"]) {
            config.time_alignment_scale =
                root["time_alignment"]["scale"].as<double>();
            if (!std::isfinite(config.time_alignment_scale) ||
                std::abs(config.time_alignment_scale - 1.0) > 1e-12) {
                throw std::runtime_error("time_alignment.scale must equal 1.0");
            }
        }
    }
    std::vector<SourceTimeAlignmentEntry> alignment_sources;
    if (root["sources"]) {
        if (!root["sources"].IsSequence()) {
            throw std::runtime_error("sources must be a sequence in source metadata config");
        }
        for (const auto& node : root["sources"]) {
            SourceTimeAlignmentEntry entry;
            entry.source_id = iu::requireString(node["source_id"], "sources[].source_id");
            entry.observation_export_report_path =
                iu::getPath(node["observation_export_report"]);
            entry.task_start_offset_seconds =
                iu::getDouble(node["task_start_offset_seconds"], 0.0);
            entry.scale = iu::getDouble(node["scale"], 1.0);
            alignment_sources.push_back(entry);
        }
        if (!alignment_sources.empty()) {
            config.time_alignment_enabled = true;
        }
    }
    if (root["source"]["task_start_offset_seconds"]) {
        config.task_start_offset_seconds =
            root["source"]["task_start_offset_seconds"].as<double>();
    }
    if (root["source"]["scale"]) {
        config.time_alignment_scale = root["source"]["scale"].as<double>();
    }
    if (config.time_alignment_enabled) {
        if (config.time_alignment_id.empty()) {
            throw std::runtime_error("time_alignment.alignment_id is required");
        }
        bool found_source = false;
        double max_required_window = 0.0;
        if (alignment_sources.empty()) {
            SourceTimeAlignmentEntry entry;
            entry.source_id = config.source_id;
            entry.observation_export_report_path = config.observation_export_report_path;
            entry.task_start_offset_seconds = config.task_start_offset_seconds;
            entry.scale = config.time_alignment_scale;
            alignment_sources.push_back(entry);
        }
        for (const auto& entry : alignment_sources) {
            if (!std::isfinite(entry.task_start_offset_seconds)) {
                throw std::runtime_error(
                    "sources[].task_start_offset_seconds must be finite for " +
                    entry.source_id);
            }
            if (!std::isfinite(entry.scale) ||
                std::abs(entry.scale - 1.0) > 1e-12) {
                throw std::runtime_error("time alignment scale must equal 1.0 for " + entry.source_id);
            }
            requirePath(
                entry.observation_export_report_path,
                "sources[].observation_export_report");
            const Json::Value report = readJson(
                entry.observation_export_report_path,
                "sources[].observation_export_report");
            if (report.get("schema_version", "").asString() !=
                "observation_export_report_v1") {
                throw std::runtime_error(
                    "observation export report schema_version mismatch for " +
                    entry.source_id);
            }
            if (report.get("status", "").asString() != "success") {
                throw std::runtime_error(
                    "observation export report status is not success for " +
                    entry.source_id);
            }
            if (report.get("source_id", "").asString() != entry.source_id) {
                throw std::runtime_error(
                    "observation export report source_id mismatch for " +
                    entry.source_id);
            }
            const Json::Value& coverage = report["time_coverage"];
            const double raw_start = requireFiniteJsonDouble(
                coverage, "raw_effective_start",
                "observation report time_coverage for " + entry.source_id);
            const double raw_end = requireFiniteJsonDouble(
                coverage, "raw_effective_end",
                "observation report time_coverage for " + entry.source_id);
            const double raw_duration = requireFiniteJsonDouble(
                coverage, "raw_effective_duration",
                "observation report time_coverage for " + entry.source_id);
            if (!(raw_end > raw_start) || !(raw_duration > 0.0)) {
                throw std::runtime_error(
                    "observation export report raw_duration must be positive for " +
                    entry.source_id);
            }
            if (std::abs((raw_end - raw_start) - raw_duration) > 1e-6) {
                throw std::runtime_error(
                    "observation export report raw duration does not match raw_end - raw_start for " +
                    entry.source_id);
            }
            max_required_window =
                std::max(max_required_window, entry.task_start_offset_seconds + raw_duration);
            if (entry.source_id == config.source_id) {
                found_source = true;
                config.observation_export_report_path = entry.observation_export_report_path;
                config.task_start_offset_seconds = entry.task_start_offset_seconds;
                config.time_alignment_scale = entry.scale;
                config.raw_effective_start = raw_start;
                config.raw_effective_end = raw_end;
                config.raw_effective_duration = raw_duration;
                config.time_alignment_offset =
                    config.T_start + config.task_start_offset_seconds - raw_start;
                config.expected_observation_records = requireJsonUInt64(
                    report["statistics"],
                    "observation_records_written",
                    "observation report statistics for " + entry.source_id);
                if (config.expected_observation_records == 0) {
                    throw std::runtime_error(
                        "observation export report observation_records_written must be positive for " +
                        entry.source_id);
                }
            }
        }
        if (!found_source) {
            throw std::runtime_error(
                "current source_id not found in time_alignment sources: " +
                config.source_id);
        }
        const double window = config.T_end - config.T_start;
        if (window + 1e-9 < max_required_window) {
            throw std::runtime_error(
                "fusion window is too short for aligned source durations");
        }
        if (!std::isfinite(config.time_alignment_scale) ||
            std::abs(config.time_alignment_scale - 1.0) > 1e-12) {
            throw std::runtime_error("time alignment scale must equal 1.0");
        }
    }
    const YAML::Node confidence = root["confidence"];
    if (confidence["lambda_d"] || confidence["C_dist_min"] || confidence["C_time_min"]) {
        throw std::runtime_error(
            "legacy confidence fields are not supported; use lambda_time and lambda_distance");
    }
    config.lambda_time = iu::getDouble(confidence["lambda_time"], 60.0);
    config.lambda_distance = iu::getDouble(confidence["lambda_distance"], 30.0);
    config.support_cell_size = iu::getDouble(root["confidence"]["support_cell_size"], 0.50);
    if (config.source_mask <= 0) {
        throw std::runtime_error("source.source_mask must be positive: " + config.source_id);
    }
    requirePath(config.observations_path, "source.observations_path");
    if (config.time_alignment_enabled) {
        requirePath(
            config.observation_export_report_path,
            "source/sources observation_export_report");
    }
    requirePath(config.added_pcd, "change.added_pcd");
    requirePath(config.removed_pcd, "change.removed_pcd");
    requirePath(config.summary_json, "change.summary_json");
    requirePath(config.metadata_path, "map.metadata_path");
    if (!std::isfinite(config.lambda_time) || config.lambda_time <= 0.0) {
        throw std::runtime_error("confidence.lambda_time must be positive");
    }
    if (!std::isfinite(config.lambda_distance) || config.lambda_distance <= 0.0) {
        throw std::runtime_error("confidence.lambda_distance must be positive");
    }
    if (!std::isfinite(config.support_cell_size) || config.support_cell_size <= 0.0) {
        throw std::runtime_error("confidence.support_cell_size must be positive");
    }
    config.height_axis = iu::getString(root["confidence"]["height_axis"], "z");
    config.removed_support_aggregation =
        iu::getString(root["confidence"]["removed_support_aggregation"], "max");
    config.missing_removed_support_policy =
        iu::getString(root["confidence"]["missing_removed_support_policy"], "error");
    config.missing_added_observation_policy =
        iu::getString(root["confidence"]["missing_added_observation_policy"], "error");
    config.metadata_record_format =
        iu::getString(root["outputs"]["metadata_record_format"], "json");
    if (config.missing_removed_support_policy != "error" &&
        config.missing_removed_support_policy != "exclude") {
        throw std::runtime_error(
            "unknown missing_removed_support_policy: " +
            config.missing_removed_support_policy);
    }
    if (config.missing_added_observation_policy != "error" &&
        config.missing_added_observation_policy != "mark_missing") {
        throw std::runtime_error(
            "unknown missing_added_observation_policy: " +
            config.missing_added_observation_policy);
    }
    if (config.metadata_record_format != "json" &&
        config.metadata_record_format != "jsonl" &&
        config.metadata_record_format != "bin") {
        throw std::runtime_error(
            "unknown outputs.metadata_record_format: " +
            config.metadata_record_format);
    }
    config.added_metadata_output = iu::getPath(root["outputs"]["added_metadata"]);
    config.removed_metadata_output = iu::getPath(root["outputs"]["removed_metadata"]);
    requirePath(config.added_metadata_output, "outputs.added_metadata");
    requirePath(config.removed_metadata_output, "outputs.removed_metadata");
    return config;
}

} // namespace multi_source_fusion
