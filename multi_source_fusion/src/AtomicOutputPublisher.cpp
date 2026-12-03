#include "multi_source_fusion/MultiSourceFusion.h"

#include "multi_source_fusion/internal/Utils.h"

#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

namespace multi_source_fusion {
namespace {

using SteadyClock = std::chrono::steady_clock;

double secondsSince(const SteadyClock::time_point& start) {
    return std::chrono::duration<double>(SteadyClock::now() - start).count();
}

std::uint64_t requireUInt64(
    const Json::Value& root,
    const std::string& key,
    const std::string& context) {
    if (!root.isMember(key)) throw std::runtime_error(context + " missing report field: " + key);
    return root[key].asUInt64();
}

std::uint64_t pcdHeaderPointCount(const std::filesystem::path& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) throw std::runtime_error("failed to open staged PCD for count check: " + path.string());
    std::string line;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty() || line[0] == '#') continue;
        const auto words = internal::splitWords(line);
        if (words.empty()) continue;
        if (words[0] == "POINTS") {
            if (words.size() != 2) {
                throw std::runtime_error("invalid PCD POINTS header: " + path.string());
            }
            return std::stoull(words[1]);
        }
        if (words[0] == "DATA") break;
    }
    throw std::runtime_error("PCD POINTS header missing: " + path.string());
}

void ensureTimingDefaults(Json::Value& report) {
    static const std::vector<std::string> keys = {
        "config_load_seconds",
        "source_input_load_seconds",
        "input_validation_seconds",
        "evidence_table_build_seconds",
        "fusion_decision_seconds",
        "isolated_noise_analysis_seconds",
        "output_write_seconds",
        "report_write_seconds",
        "overall_fusion_seconds"};
    if (!report["timing"].isObject()) report["timing"] = Json::objectValue;
    for (const auto& key : keys) {
        if (!report["timing"].isMember(key) || report["timing"][key].isNull()) {
            report["timing"][key] = 0.0;
        }
        if (report["timing"][key].asDouble() < 0.0) {
            throw std::runtime_error("report timing field is negative: " + key);
        }
    }
}

void validateReportClosure(
    const Json::Value& report,
    std::uint64_t added_points,
    std::uint64_t removed_points,
    std::optional<std::uint64_t> conflict_points) {
    if (!report.isMember("total_evidence_voxels")) return;
    const std::uint64_t total = requireUInt64(report, "total_evidence_voxels", "fusion_report");
    const std::uint64_t added = requireUInt64(report, "fused_added_voxels", "fusion_report");
    const std::uint64_t removed = requireUInt64(report, "fused_removed_voxels", "fusion_report");
    const std::uint64_t conflicts = requireUInt64(report, "conflict_voxels", "fusion_report");
    const std::uint64_t insufficient =
        requireUInt64(report, "insufficient_evidence_voxels", "fusion_report");
    if (total != added + removed + conflicts + insufficient) {
        throw std::runtime_error("fusion_report decision counts do not close");
    }
    const std::uint64_t excluded_added =
        requireUInt64(report, "excluded_added_voxels", "fusion_report");
    const std::uint64_t excluded_removed =
        requireUInt64(report, "excluded_removed_voxels", "fusion_report");
    if (excluded_added > added || excluded_removed > removed) {
        throw std::runtime_error("fusion_report excluded counts exceed decision counts");
    }
    const Json::Value& output_counts = report["output_counts"];
    if (!output_counts.isObject()) {
        throw std::runtime_error("fusion_report output_counts missing");
    }
    const std::uint64_t expected_added = added - excluded_added;
    const std::uint64_t expected_removed = removed - excluded_removed;
    if (output_counts.get("fused_added_points", Json::UInt64(0)).asUInt64() != expected_added) {
        throw std::runtime_error("output_counts.fused_added_points does not close");
    }
    if (output_counts.get("fused_removed_points", Json::UInt64(0)).asUInt64() != expected_removed) {
        throw std::runtime_error("output_counts.fused_removed_points does not close");
    }
    if (added_points != output_counts.get("fused_added_points", Json::UInt64(0)).asUInt64()) {
        throw std::runtime_error("fused_added_points PCD POINTS mismatch with fusion_report");
    }
    if (removed_points != output_counts.get("fused_removed_points", Json::UInt64(0)).asUInt64()) {
        throw std::runtime_error("fused_removed_points PCD POINTS mismatch with fusion_report");
    }
    if (conflict_points &&
        *conflict_points != output_counts.get("conflict_points", Json::UInt64(0)).asUInt64()) {
        throw std::runtime_error("conflict_voxels PCD POINTS mismatch with fusion_report");
    }
}

void writeAnalysisPcd(const std::filesystem::path& path, const Json::Value& rows) {
    std::error_code ec;
    std::filesystem::create_directories(path.parent_path(), ec);
    std::ofstream out(path);
    if (!out) throw std::runtime_error("failed to open analysis PCD: " + path.string());
    out << "# .PCD v0.7 - Point Cloud Data file format\n"
        << "VERSION 0.7\n"
        << "FIELDS x y z voxel_i voxel_j voxel_k S_add S_remove confidence confidence_gap source_count add_source_mask remove_source_mask decision_code isolated_noise\n"
        << "SIZE 4 4 4 4 4 4 4 4 4 4 4 4 4 4 4\n"
        << "TYPE F F F I I I F F F F U U U I U\n"
        << "COUNT 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1\n"
        << "WIDTH " << rows.size() << "\n"
        << "HEIGHT 1\n"
        << "VIEWPOINT 0 0 0 1 0 0 0\n"
        << "POINTS " << rows.size() << "\n"
        << "DATA ascii\n";
    for (const auto& row : rows) {
        out << std::setprecision(9)
            << row["x"].asDouble() << ' '
            << row["y"].asDouble() << ' '
            << row["z"].asDouble() << ' '
            << row["voxel_i"].asInt() << ' '
            << row["voxel_j"].asInt() << ' '
            << row["voxel_k"].asInt() << ' '
            << row["S_add"].asDouble() << ' '
            << row["S_remove"].asDouble() << ' '
            << row["confidence"].asDouble() << ' '
            << row["confidence_gap"].asDouble() << ' '
            << row["source_count"].asUInt() << ' '
            << row["add_source_mask"].asUInt() << ' '
            << row["remove_source_mask"].asUInt() << ' '
            << row["decision_code"].asInt() << ' '
            << row["isolated_noise"].asUInt() << '\n';
    }
    if (!out) throw std::runtime_error("failed to write analysis PCD: " + path.string());
}

} // namespace

void publishFusionOutputs(const FusionConfig& config, const FusionResult& result) {
    if (config.fused_added_points.empty() || config.fused_removed_points.empty() ||
        config.fusion_report.empty()) {
        throw std::runtime_error("fused_added_points, fused_removed_points and fusion_report are required outputs");
    }
    const auto parent = internal::commonPublishParent(config);
    std::error_code ec;
    std::filesystem::create_directories(parent, ec);
    const auto tmp_dir = parent / (".multi_source_fusion_tmp_" + std::to_string(internal::nowNanos()));
    std::filesystem::create_directories(tmp_dir, ec);
    if (ec) throw std::runtime_error("failed to create temporary output directory: " + ec.message());
    std::vector<std::pair<std::filesystem::path, std::filesystem::path>> publish_list;
    try {
        const auto output_write_start = SteadyClock::now();
        auto stage = [&](const std::filesystem::path& target) {
            const auto tmp = internal::stagePathFor(tmp_dir, publish_list.size(), target);
            for (const auto& [existing_tmp, _] : publish_list) {
                if (existing_tmp == tmp) {
                    throw std::runtime_error("duplicate staged output path: " + tmp.string());
                }
            }
            return tmp;
        };
        const auto added_tmp = stage(config.fused_added_points);
        writePcdXYZ(added_tmp, result.fused_added);
        publish_list.push_back({added_tmp, config.fused_added_points});
        const auto removed_tmp = stage(config.fused_removed_points);
        writePcdXYZ(removed_tmp, result.fused_removed);
        publish_list.push_back({removed_tmp, config.fused_removed_points});
        std::optional<std::filesystem::path> conflict_tmp_path;
        if (!config.fused_all_with_attr.empty()) {
            const auto attr_tmp = stage(config.fused_all_with_attr);
            writeAnalysisPcd(attr_tmp, result.analysis_rows);
            publish_list.push_back({attr_tmp, config.fused_all_with_attr});
        }
        if (!config.conflict_voxels.empty()) {
            const auto conflict_tmp = stage(config.conflict_voxels);
            writePcdXYZ(conflict_tmp, result.conflicts);
            publish_list.push_back({conflict_tmp, config.conflict_voxels});
            conflict_tmp_path = conflict_tmp;
        }
        const double output_write_seconds = secondsSince(output_write_start);
        Json::Value report = result.report;
        ensureTimingDefaults(report);
        report["timing"]["output_write_seconds"] =
            report["timing"].get("output_write_seconds", 0.0).asDouble() +
            output_write_seconds;
        Json::Value published(Json::arrayValue);
        for (const auto& [_, target] : publish_list) published.append(target.string());
        published.append(config.fusion_report.string());
        report["published_outputs"] = published;
        const std::uint64_t added_points = pcdHeaderPointCount(added_tmp);
        const std::uint64_t removed_points = pcdHeaderPointCount(removed_tmp);
        std::optional<std::uint64_t> conflict_points;
        if (conflict_tmp_path) {
            conflict_points = pcdHeaderPointCount(*conflict_tmp_path);
        }
        validateReportClosure(report, added_points, removed_points, conflict_points);
        const auto report_tmp = stage(config.fusion_report);
        const double prior_overall =
            report["timing"].get("overall_fusion_seconds", 0.0).asDouble();
        report["timing"]["overall_fusion_seconds"] = prior_overall + output_write_seconds;
        report["timing"]["report_write_seconds"] = 0.0;
        const auto report_write_start = SteadyClock::now();
        writeJsonFileAtomic(report_tmp, report);
        const double report_write_seconds = secondsSince(report_write_start);
        report["timing"]["report_write_seconds"] = report_write_seconds;
        report["timing"]["overall_fusion_seconds"] =
            prior_overall + output_write_seconds + report_write_seconds;
        validateReportClosure(report, added_points, removed_points, conflict_points);
        writeJsonFileAtomic(report_tmp, report);
        publish_list.push_back({report_tmp, config.fusion_report});
        std::vector<std::pair<std::filesystem::path, std::filesystem::path>> backups;
        std::vector<std::filesystem::path> published_targets;
        auto rollback = [&]() {
            std::error_code rollback_ec;
            for (auto it = published_targets.rbegin(); it != published_targets.rend(); ++it) {
                std::filesystem::remove(*it, rollback_ec);
            }
            for (auto it = backups.rbegin(); it != backups.rend(); ++it) {
                if (std::filesystem::exists(it->first, rollback_ec)) {
                    std::filesystem::rename(it->first, it->second, rollback_ec);
                }
            }
        };
        for (std::size_t i = 0; i < publish_list.size(); ++i) {
            const auto& tmp = publish_list[i].first;
            const auto& target = publish_list[i].second;
            std::filesystem::create_directories(target.parent_path(), ec);
            if (ec) {
                rollback();
                throw std::runtime_error("failed to create output directory for " +
                                         target.string() + ": " + ec.message());
            }
            ec.clear();
            if (std::filesystem::exists(target, ec)) {
                const auto backup = tmp_dir / (".backup_" + std::to_string(i) + "_" +
                                               internal::outputFileNameFor(target));
                std::filesystem::rename(target, backup, ec);
                if (ec) {
                    rollback();
                    throw std::runtime_error("failed to stage existing output " +
                                             target.string() + ": " + ec.message());
                }
                backups.push_back({backup, target});
            } else if (ec) {
                rollback();
                throw std::runtime_error("failed to check output target " +
                                         target.string() + ": " + ec.message());
            }
            ec.clear();
            std::filesystem::rename(tmp, target, ec);
            if (ec) {
                rollback();
                throw std::runtime_error("failed to publish " + target.string() +
                                         ": " + ec.message());
            }
            published_targets.push_back(target);
        }
        std::filesystem::remove_all(tmp_dir, ec);
    } catch (...) {
        std::filesystem::remove_all(tmp_dir, ec);
        throw;
    }
}

} // namespace multi_source_fusion
