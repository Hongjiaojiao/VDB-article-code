#!/usr/bin/env python3
"""Diagnose merged observed-add temporal filtering against a reference PLY."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from compare_ab_cell_dz import build_cell_stats, cell_mean


def read_pcd_binary_xyz(path: Path) -> np.ndarray:
    point_count: int | None = None
    with path.open("rb") as stream:
        while True:
            line = stream.readline()
            if not line:
                raise RuntimeError(f"missing DATA line in PCD: {path}")
            text = line.decode("ascii", errors="replace").strip()
            if text.startswith("POINTS "):
                point_count = int(text.split()[1])
            if text.startswith("DATA "):
                if text != "DATA binary":
                    raise RuntimeError(f"only binary PCD is supported: {path}")
                break
        if point_count is None:
            raise RuntimeError(f"missing POINTS in PCD: {path}")
        data = stream.read()
    values = np.frombuffer(data, dtype="<f4", count=point_count * 3)
    if values.size != point_count * 3:
        raise RuntimeError(f"truncated PCD: {path}")
    return values.reshape((-1, 3)).astype(np.float64, copy=False)


def parse_float_list(value: str) -> list[float]:
    values = [float(item.strip()) for item in value.split(",") if item.strip()]
    if not values or any(item < 0.0 or not np.isfinite(item) for item in values):
        raise argparse.ArgumentTypeError(
            "match tolerances must be finite non-negative numbers")
    return values


def packed_float32_rows(points: np.ndarray) -> np.ndarray:
    contiguous = np.ascontiguousarray(points, dtype="<f4")
    return contiguous.view(np.dtype((np.void, contiguous.dtype.itemsize * 3))).reshape(-1)


def audit_merged_output(
    path: Path,
    metadata_path: Path,
    batch_points: np.ndarray,
    xy_resolution: float,
    origin_x: float,
    origin_y: float,
) -> dict[str, Any]:
    merged = read_pcd_binary_xyz(path)
    batch_rows = np.unique(packed_float32_rows(batch_points))
    merged_rows = packed_float32_rows(merged)
    observed_subset = np.isin(merged_rows, batch_rows)

    canonical_xy = merged[:, :2].astype("<f4").astype(np.float64)
    xy_keys = np.floor(
        (canonical_xy - np.asarray([origin_x, origin_y])) / xy_resolution + 0.5,
    ).astype(np.int64)
    unique_xy = np.unique(xy_keys, axis=0)

    metadata_count = 0
    invalid_source = 0
    invalid_support = 0
    invalid_role = 0
    with metadata_path.open("r", encoding="utf-8") as stream:
        for line in stream:
            metadata = json.loads(line)
            metadata_count += 1
            if (metadata.get("source_type") != "VEHICLE_LIDAR"
                    or int(metadata.get("keyframe_id", -1)) <= 0):
                invalid_source += 1
            if (not bool(metadata.get("replacement_for_remove"))
                    or int(metadata.get("supported_remove_points", 0)) <= 0):
                invalid_support += 1
            hole_fill = bool(metadata.get("observed_hole_fill"))
            expected_role = (
                "ROLE_NEW_SURFACE_HOLE_FILL" if hole_fill else "ROLE_NEW_SURFACE")
            if metadata.get("change_role") != expected_role:
                invalid_role += 1

    return {
        "path": str(path),
        "metadata_path": str(metadata_path),
        "points": len(merged),
        "metadata_records": metadata_count,
        "all_points_are_batch_observations": bool(np.all(observed_subset)),
        "points_not_found_in_batch_observations": int(np.count_nonzero(~observed_subset)),
        "target_xy_columns": len(unique_xy),
        "duplicate_target_xy_columns": len(merged) - len(unique_xy),
        "invalid_source_records": invalid_source,
        "invalid_remove_support_records": invalid_support,
        "invalid_role_records": invalid_role,
        "passed": bool(
            metadata_count == len(merged)
            and np.all(observed_subset)
            and len(unique_xy) == len(merged)
            and invalid_source == 0
            and invalid_support == 0
            and invalid_role == 0
        ),
    }


def grouped_percentile(
    keys: np.ndarray,
    values: np.ndarray,
    percentile: float,
) -> tuple[np.ndarray, np.ndarray]:
    if len(keys) != len(values):
        raise RuntimeError("group key/value length mismatch")
    if len(keys) == 0:
        return np.empty((0, keys.shape[1]), dtype=np.int64), np.empty((0,))
    order = np.lexsort(tuple(keys[:, index] for index in reversed(range(keys.shape[1]))))
    ordered_keys = keys[order]
    ordered_values = values[order]
    starts = np.empty(len(ordered_keys), dtype=bool)
    starts[0] = True
    starts[1:] = np.any(ordered_keys[1:] != ordered_keys[:-1], axis=1)
    begin = np.flatnonzero(starts)
    end = np.append(begin[1:], len(ordered_keys))
    unique_keys = ordered_keys[begin]
    heights = np.empty(len(begin), dtype=np.float64)
    for index, (lo, hi) in enumerate(zip(begin, end)):
        heights[index] = float(np.percentile(ordered_values[lo:hi], percentile))
    return unique_keys, heights


def load_batch_candidates(
    batch_dir: Path,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, list[dict[str, Any]]]:
    point_arrays: list[np.ndarray] = []
    batch_arrays: list[np.ndarray] = []
    direct_support_arrays: list[np.ndarray] = []
    batches: list[dict[str, Any]] = []
    point_paths = sorted(batch_dir.glob("added_points_*.pcd"))
    if not point_paths:
        raise RuntimeError(f"no added_points_*.pcd files in {batch_dir}")
    for batch_index, point_path in enumerate(point_paths):
        prefix = "added_points_"
        if not point_path.stem.startswith(prefix):
            raise RuntimeError(f"unexpected batch PCD name: {point_path}")
        suffix = point_path.stem[len(prefix):]
        summary_path = batch_dir / f"summary_{suffix}.json"
        metadata_path = batch_dir / f"add_metadata_{suffix}.jsonl"
        if not summary_path.is_file():
            raise RuntimeError(f"missing matching batch summary: {summary_path}")
        if not metadata_path.is_file():
            raise RuntimeError(f"missing matching add metadata: {metadata_path}")
        with summary_path.open("r", encoding="utf-8") as stream:
            summary = json.load(stream)
        points = read_pcd_binary_xyz(point_path)
        expected = int(summary["added_points"])
        if len(points) != expected:
            raise RuntimeError(
                f"batch point count mismatch for {point_path}: {len(points)} != {expected}")
        direct_support: list[bool] = []
        with metadata_path.open("r", encoding="utf-8") as stream:
            for line in stream:
                metadata = json.loads(line)
                direct_support.append(
                    bool(metadata.get("replacement_for_remove"))
                    and int(metadata.get("supported_remove_points", 0)) > 0
                    and int(metadata.get("remove_support_radius_cells", 0)) == 0
                    and not bool(metadata.get("observed_hole_fill")))
        if len(direct_support) != len(points):
            raise RuntimeError(
                f"batch metadata count mismatch for {metadata_path}: "
                f"{len(direct_support)} != {len(points)}")
        point_arrays.append(points)
        batch_arrays.append(np.full(len(points), batch_index, dtype=np.int32))
        direct_support_arrays.append(np.asarray(direct_support, dtype=bool))
        batches.append(
            {
                "suffix": suffix,
                "batch_index": batch_index,
                "batch_start_time": float(summary["batch_start_time"]),
                "batch_end_time": float(summary["batch_end_time"]),
                "points": len(points),
            })
    return (
        np.vstack(point_arrays),
        np.concatenate(batch_arrays),
        np.concatenate(direct_support_arrays),
        batches,
    )


def follows_stable_local_slope(
    cell: tuple[int, int],
    cell_heights: dict[tuple[int, int], float],
    stable: set[tuple[int, int]],
    grid_resolution: float,
    radius_cells: int,
    min_cells: int,
    max_plane_rmse: float,
    max_residual: float,
) -> bool:
    samples: list[tuple[float, float, float]] = []
    for du in range(-radius_cells, radius_cells + 1):
        for dv in range(-radius_cells, radius_cells + 1):
            if du == 0 and dv == 0:
                continue
            neighbor = (cell[0] + du, cell[1] + dv)
            if neighbor not in stable:
                continue
            samples.append((
                float(du) * grid_resolution,
                float(dv) * grid_resolution,
                cell_heights[neighbor],
            ))
    if len(samples) < min_cells:
        return False
    values = np.asarray(samples, dtype=np.float64)
    design = np.column_stack((values[:, 0], values[:, 1], np.ones(len(values))))
    plane, _, rank, _ = np.linalg.lstsq(design, values[:, 2], rcond=None)
    if rank < 3:
        return False
    residuals = values[:, 2] - design @ plane
    rmse = float(np.sqrt(np.mean(residuals * residuals)))
    return (
        rmse <= max_plane_rmse + 1.0e-9
        and abs(cell_heights[cell] - float(plane[2])) <= max_residual + 1.0e-9
    )


def classify_against_reference(
    cells: set[tuple[int, int]],
    cell_heights: dict[tuple[int, int], float],
    reference_heights: dict[tuple[int, int], float],
    tolerance: float,
) -> dict[str, Any]:
    available = sorted(cell for cell in cells if cell in reference_heights)
    missing = len(cells) - len(available)
    if not available:
        return {
            "cells": len(cells),
            "reference_available_cells": 0,
            "reference_missing_cells": missing,
            "aligned_cells": 0,
            "candidate_above_reference_cells": 0,
            "candidate_below_reference_cells": 0,
        }
    dz = np.asarray(
        [cell_heights[cell] - reference_heights[cell] for cell in available],
        dtype=np.float64,
    )
    return {
        "cells": len(cells),
        "reference_available_cells": len(available),
        "reference_missing_cells": missing,
        "aligned_cells": int(np.count_nonzero(np.abs(dz) <= tolerance)),
        "candidate_above_reference_cells": int(np.count_nonzero(dz > tolerance)),
        "candidate_below_reference_cells": int(np.count_nonzero(dz < -tolerance)),
        "dz_median_m": float(np.median(dz)),
        "dz_p05_m": float(np.percentile(dz, 5)),
        "dz_p95_m": float(np.percentile(dz, 95)),
    }


def evaluate_filter(
    cell_heights: dict[tuple[int, int], float],
    batch_heights: dict[tuple[int, int], list[float]],
    reference_heights: dict[tuple[int, int], float],
    match_tolerance: float,
    min_support_batches: int,
    anchor_radius: int,
    anchor_min_cells: int,
    anchor_percentile: float,
    max_above_anchor: float,
    reference_tolerance: float,
    direct_support_cells: set[tuple[int, int]],
    protect_direct_slope: bool,
    grid_resolution: float,
    direct_slope_radius: int,
    direct_slope_min_cells: int,
    direct_slope_max_plane_rmse: float,
    direct_slope_max_residual: float,
) -> tuple[dict[str, Any], set[tuple[int, int]], set[tuple[int, int]]]:
    support_counts = {
        cell: sum(
            abs(height - cell_heights[cell]) <= match_tolerance + 1.0e-9
            for height in heights)
        for cell, heights in batch_heights.items()
    }
    stable = {
        cell for cell, count in support_counts.items()
        if count >= min_support_batches
    }
    rejected: set[tuple[int, int]] = set()
    protected: set[tuple[int, int]] = set()
    anchor_supported_unstable = 0
    for cell in cell_heights:
        if cell in stable:
            continue
        anchors: list[float] = []
        for du in range(-anchor_radius, anchor_radius + 1):
            for dv in range(-anchor_radius, anchor_radius + 1):
                if du == 0 and dv == 0:
                    continue
                neighbor = (cell[0] + du, cell[1] + dv)
                if neighbor in stable:
                    anchors.append(cell_heights[neighbor])
        if len(anchors) < anchor_min_cells:
            continue
        anchor_supported_unstable += 1
        reference_height = float(np.percentile(anchors, anchor_percentile))
        if cell_heights[cell] > reference_height + max_above_anchor:
            if (
                protect_direct_slope
                and cell in direct_support_cells
                and follows_stable_local_slope(
                    cell,
                    cell_heights,
                    stable,
                    grid_resolution,
                    direct_slope_radius,
                    direct_slope_min_cells,
                    direct_slope_max_plane_rmse,
                    direct_slope_max_residual,
                )
            ):
                protected.add(cell)
            else:
                rejected.add(cell)

    accepted = set(cell_heights) - rejected
    summary = {
        "match_tolerance_m": match_tolerance,
        "surface_cells": len(cell_heights),
        "temporally_stable_cells": len(stable),
        "unstable_cells": len(cell_heights) - len(stable),
        "anchor_supported_unstable_cells": anchor_supported_unstable,
        "rejected_cells": len(rejected),
        "direct_support_cells": len(direct_support_cells),
        "protected_direct_slope_cells": len(protected),
        "accepted_cells": len(accepted),
        "rejected_reference_classification": classify_against_reference(
            rejected,
            cell_heights,
            reference_heights,
            reference_tolerance,
        ),
        "protected_reference_classification": classify_against_reference(
            protected,
            cell_heights,
            reference_heights,
            reference_tolerance,
        ),
        "accepted_reference_classification": classify_against_reference(
            accepted,
            cell_heights,
            reference_heights,
            reference_tolerance,
        ),
    }
    return summary, rejected, protected


def save_rejected_plot(
    output_path: Path,
    rejected: set[tuple[int, int]],
    cell_heights: dict[tuple[int, int], float],
    reference_heights: dict[tuple[int, int], float],
    grid_resolution: float,
    reference_tolerance: float,
) -> None:
    fig, axis = plt.subplots(figsize=(10, 8))
    groups: dict[str, list[tuple[float, float]]] = {
        "aligned with reference": [],
        "candidate above reference": [],
        "candidate below reference": [],
        "reference has no cell": [],
    }
    for cell in sorted(rejected):
        point = ((cell[0] + 0.5) * grid_resolution, (cell[1] + 0.5) * grid_resolution)
        if cell not in reference_heights:
            groups["reference has no cell"].append(point)
            continue
        dz = cell_heights[cell] - reference_heights[cell]
        if abs(dz) <= reference_tolerance:
            groups["aligned with reference"].append(point)
        elif dz > reference_tolerance:
            groups["candidate above reference"].append(point)
        else:
            groups["candidate below reference"].append(point)
    colors = {
        "aligned with reference": "#2ca02c",
        "candidate above reference": "#d62728",
        "candidate below reference": "#1f77b4",
        "reference has no cell": "#222222",
    }
    for label, points in groups.items():
        if not points:
            continue
        values = np.asarray(points)
        axis.scatter(
            values[:, 0],
            values[:, 1],
            s=12,
            color=colors[label],
            linewidths=0,
            label=f"{label} ({len(points)})",
        )
    axis.set_aspect("equal", adjustable="box")
    axis.set_xlabel("x")
    axis.set_ylabel("y")
    axis.set_title("Temporally rejected observed-add surface cells")
    axis.grid(True, alpha=0.2)
    axis.legend(loc="best")
    fig.tight_layout()
    fig.savefig(output_path, dpi=180)
    plt.close(fig)


def save_temporal_decision_plot(
    output_path: Path,
    rejected: set[tuple[int, int]],
    protected: set[tuple[int, int]],
    grid_resolution: float,
) -> None:
    fig, axis = plt.subplots(figsize=(10, 8))
    for cells, color, marker, label in (
        (rejected, "#d62728", "x", "rejected"),
        (protected, "#2ca02c", "o", "protected direct slope"),
    ):
        if not cells:
            continue
        values = np.asarray([
            ((cell[0] + 0.5) * grid_resolution,
             (cell[1] + 0.5) * grid_resolution)
            for cell in sorted(cells)
        ])
        axis.scatter(
            values[:, 0],
            values[:, 1],
            s=24,
            color=color,
            marker=marker,
            linewidths=0.8,
            label=f"{label} ({len(cells)})",
        )
    axis.set_aspect("equal", adjustable="box")
    axis.set_xlabel("x")
    axis.set_ylabel("y")
    axis.set_title("Observed-add temporal decisions")
    axis.grid(True, alpha=0.2)
    axis.legend(loc="best")
    fig.tight_layout()
    fig.savefig(output_path, dpi=180)
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Compare merged observed-add temporal rejection with a reference PLY")
    parser.add_argument("--batch-dir", required=True, type=Path)
    parser.add_argument("--reference", required=True, type=Path)
    parser.add_argument("--output-dir", required=True, type=Path)
    parser.add_argument(
        "--grid-resolution",
        type=float,
        default=0.5,
        help="Merged surface cell size; defaults to detector grid_resolution_m",
    )
    parser.add_argument("--surface-percentile", type=float, default=20.0)
    parser.add_argument(
        "--match-tolerances", type=parse_float_list, default=[0.35, 0.5, 0.75])
    parser.add_argument("--min-support-batches", type=int, default=2)
    parser.add_argument("--anchor-radius-cells", type=int, default=8)
    parser.add_argument("--anchor-min-cells", type=int, default=6)
    parser.add_argument("--anchor-percentile", type=float, default=75.0)
    parser.add_argument("--max-above-anchor", type=float, default=1.0)
    parser.add_argument("--disable-direct-slope-protection", action="store_true")
    parser.add_argument("--direct-slope-radius-cells", type=int, default=5)
    parser.add_argument("--direct-slope-min-cells", type=int, default=6)
    parser.add_argument("--direct-slope-max-plane-rmse", type=float, default=0.5)
    parser.add_argument("--direct-slope-max-residual", type=float, default=0.5)
    parser.add_argument("--reference-tolerance", type=float, default=0.5)
    parser.add_argument(
        "--merged-add",
        type=Path,
        help="Merged added_points.pcd; defaults to the parent of --batch-dir",
    )
    parser.add_argument("--xy-resolution", type=float, default=0.05)
    parser.add_argument("--origin-x", type=float, default=0.025)
    parser.add_argument("--origin-y", type=float, default=0.025)
    args = parser.parse_args()

    if not np.isfinite(args.grid_resolution) or args.grid_resolution <= 0.0:
        parser.error("--grid-resolution must be a finite positive number")
    if (not np.isfinite(args.surface_percentile)
            or not 0.0 <= args.surface_percentile <= 100.0):
        parser.error("--surface-percentile must be in [0, 100]")
    if args.min_support_batches < 1:
        parser.error("--min-support-batches must be positive")
    if args.anchor_radius_cells < 0:
        parser.error("--anchor-radius-cells must be non-negative")
    if args.anchor_min_cells < 1:
        parser.error("--anchor-min-cells must be positive")
    if (not np.isfinite(args.anchor_percentile)
            or not 0.0 <= args.anchor_percentile <= 100.0):
        parser.error("--anchor-percentile must be in [0, 100]")
    if not np.isfinite(args.max_above_anchor) or args.max_above_anchor < 0.0:
        parser.error("--max-above-anchor must be finite and non-negative")
    if args.direct_slope_radius_cells < 0:
        parser.error("--direct-slope-radius-cells must be non-negative")
    if args.direct_slope_min_cells < 3:
        parser.error("--direct-slope-min-cells must be at least 3")
    if (not np.isfinite(args.direct_slope_max_plane_rmse)
            or args.direct_slope_max_plane_rmse < 0.0):
        parser.error("--direct-slope-max-plane-rmse must be finite and non-negative")
    if (not np.isfinite(args.direct_slope_max_residual)
            or args.direct_slope_max_residual < 0.0):
        parser.error("--direct-slope-max-residual must be finite and non-negative")
    if (not np.isfinite(args.reference_tolerance)
            or args.reference_tolerance < 0.0):
        parser.error("--reference-tolerance must be finite and non-negative")
    if not np.isfinite(args.xy_resolution) or args.xy_resolution <= 0.0:
        parser.error("--xy-resolution must be finite and positive")
    if not np.isfinite(args.origin_x) or not np.isfinite(args.origin_y):
        parser.error("--origin-x and --origin-y must be finite")

    points, batch_ids, direct_support, batches = load_batch_candidates(args.batch_dir)
    cell_keys = np.floor(points[:, :2] / args.grid_resolution).astype(np.int64)
    direct_support_cells = {
        (int(cell[0]), int(cell[1]))
        for cell in cell_keys[direct_support]
    }
    unique_cells, cell_values = grouped_percentile(
        cell_keys,
        points[:, 2],
        args.surface_percentile,
    )
    cell_heights = {
        (int(cell[0]), int(cell[1])): float(height)
        for cell, height in zip(unique_cells, cell_values)
    }
    cell_batch_keys = np.column_stack((cell_keys, batch_ids.astype(np.int64)))
    unique_cell_batches, batch_values = grouped_percentile(
        cell_batch_keys,
        points[:, 2],
        args.surface_percentile,
    )
    batch_heights: dict[tuple[int, int], list[float]] = {}
    for key, height in zip(unique_cell_batches, batch_values):
        batch_heights.setdefault((int(key[0]), int(key[1])), []).append(float(height))

    reference_stats = build_cell_stats(
        args.reference,
        args.grid_resolution,
        None,
    )
    reference_heights = {
        cell: cell_mean(stats) for cell, stats in reference_stats.items()
    }
    merged_add_path = args.merged_add or args.batch_dir.parent / "added_points.pcd"
    merged_metadata_path = merged_add_path.parent / "add_metadata.jsonl"
    if not merged_add_path.is_file() or not merged_metadata_path.is_file():
        parser.error(
            f"merged add output or metadata is missing: "
            f"{merged_add_path}, {merged_metadata_path}")
    merged_output_audit = audit_merged_output(
        merged_add_path,
        merged_metadata_path,
        points,
        args.xy_resolution,
        args.origin_x,
        args.origin_y,
    )

    results: list[dict[str, Any]] = []
    rejected_by_tolerance: dict[float, set[tuple[int, int]]] = {}
    protected_by_tolerance: dict[float, set[tuple[int, int]]] = {}
    for tolerance in args.match_tolerances:
        summary, rejected, protected = evaluate_filter(
            cell_heights,
            batch_heights,
            reference_heights,
            tolerance,
            args.min_support_batches,
            args.anchor_radius_cells,
            args.anchor_min_cells,
            args.anchor_percentile,
            args.max_above_anchor,
            args.reference_tolerance,
            direct_support_cells,
            not args.disable_direct_slope_protection,
            args.grid_resolution,
            args.direct_slope_radius_cells,
            args.direct_slope_min_cells,
            args.direct_slope_max_plane_rmse,
            args.direct_slope_max_residual,
        )
        results.append(summary)
        rejected_by_tolerance[tolerance] = rejected
        protected_by_tolerance[tolerance] = protected

    baseline_tolerance = args.match_tolerances[0]
    baseline_rejected = rejected_by_tolerance[baseline_tolerance]
    for result in results[1:]:
        tolerance = float(result["match_tolerance_m"])
        recovered = baseline_rejected - rejected_by_tolerance[tolerance]
        result["recovered_from_baseline"] = classify_against_reference(
            recovered,
            cell_heights,
            reference_heights,
            args.reference_tolerance,
        )

    args.output_dir.mkdir(parents=True, exist_ok=True)
    report = {
        "schema_version": "car_detection_add_temporal_filter_diagnostic_v1",
        "batch_dir": str(args.batch_dir),
        "reference": str(args.reference),
        "input_points": len(points),
        "batches": batches,
        "grid_resolution_m": args.grid_resolution,
        "surface_percentile": args.surface_percentile,
        "min_support_batches": args.min_support_batches,
        "anchor_radius_cells": args.anchor_radius_cells,
        "anchor_min_cells": args.anchor_min_cells,
        "anchor_percentile": args.anchor_percentile,
        "max_above_anchor_m": args.max_above_anchor,
        "protect_direct_slope": not args.disable_direct_slope_protection,
        "direct_slope_radius_cells": args.direct_slope_radius_cells,
        "direct_slope_min_cells": args.direct_slope_min_cells,
        "direct_slope_max_plane_rmse_m": args.direct_slope_max_plane_rmse,
        "direct_slope_max_residual_m": args.direct_slope_max_residual,
        "reference_tolerance_m": args.reference_tolerance,
        "xy_resolution_m": args.xy_resolution,
        "xy_origin": [args.origin_x, args.origin_y],
        "merged_output_audit": merged_output_audit,
        "results": results,
    }
    report_path = args.output_dir / "temporal_filter_diagnostic.json"
    report_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    save_rejected_plot(
        args.output_dir / "baseline_rejected_cells.png",
        baseline_rejected,
        cell_heights,
        reference_heights,
        args.grid_resolution,
        args.reference_tolerance,
    )
    save_temporal_decision_plot(
        args.output_dir / "temporal_decision_cells.png",
        baseline_rejected,
        protected_by_tolerance[baseline_tolerance],
        args.grid_resolution,
    )
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
