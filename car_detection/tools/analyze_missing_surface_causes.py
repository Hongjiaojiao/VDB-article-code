#!/usr/bin/env python3
"""Trace reference-only XY cells through prior, add filtering, and map update."""

from __future__ import annotations

import argparse
import json
import math
from collections import Counter, defaultdict, deque
from pathlib import Path
from typing import Any

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from analyze_merged_add_temporal_filter import (
    evaluate_filter,
    grouped_percentile,
    load_batch_candidates,
    read_pcd_binary_xyz,
)
from compare_ab_cell_dz import build_cell_stats, cell_mean


CAUSE_LABELS = {
    "preexisting_prior_gap": "pre-existing prior gap",
    "detector_no_batch_add_for_removed_prior": "remove had no batch add",
    "merge_surface_band_rejection": "surface-band rejection",
    "merge_temporal_cell_rejection": "temporal cell rejection",
    "merge_mixed_band_and_temporal": "surface-band + temporal rejection",
    "merge_xy_selection_or_mapping": "accepted batch add missing after merge",
    "map_update_or_query_loss": "merged add missing after VDB update",
    "unexpected_prior_loss_without_remove": "prior cell lost without remove",
    "no_prior_or_observed_add": "no prior or observed add",
}


def cell_keys(points: np.ndarray, resolution: float) -> np.ndarray:
    return np.floor(points[:, :2] / resolution).astype(np.int64)


def key_set(keys: np.ndarray) -> set[tuple[int, int]]:
    return {(int(key[0]), int(key[1])) for key in keys}


def stats_roi(
    stats: dict[tuple[int, int], list[float]],
    resolution: float,
) -> tuple[float, float, float, float]:
    if not stats:
        raise RuntimeError("reference has no finite XY cells")
    xs = [key[0] for key in stats]
    ys = [key[1] for key in stats]
    return (
        min(xs) * resolution,
        (max(xs) + 1) * resolution,
        min(ys) * resolution,
        (max(ys) + 1) * resolution,
    )


def connected_components(cells: set[tuple[int, int]]) -> list[set[tuple[int, int]]]:
    remaining = set(cells)
    components: list[set[tuple[int, int]]] = []
    while remaining:
        seed = remaining.pop()
        component = {seed}
        queue = deque([seed])
        while queue:
            x, y = queue.popleft()
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    if dx == 0 and dy == 0:
                        continue
                    neighbor = (x + dx, y + dy)
                    if neighbor not in remaining:
                        continue
                    remaining.remove(neighbor)
                    component.add(neighbor)
                    queue.append(neighbor)
        components.append(component)
    components.sort(key=len, reverse=True)
    return components


def nearest_chebyshev_bins(
    cells: set[tuple[int, int]],
    targets: set[tuple[int, int]],
    max_radius: int = 8,
) -> dict[str, int]:
    bins: Counter[str] = Counter()
    for x, y in cells:
        found = False
        for radius in range(max_radius + 1):
            for dx in range(-radius, radius + 1):
                for dy in range(-radius, radius + 1):
                    if max(abs(dx), abs(dy)) != radius:
                        continue
                    if (x + dx, y + dy) in targets:
                        bins[str(radius)] += 1
                        found = True
                        break
                if found:
                    break
            if found:
                break
        if not found:
            bins[f">{max_radius}"] += 1
    return dict(sorted(bins.items(), key=lambda item: int(item[0].lstrip(">"))))


def describe_values(values: list[float]) -> dict[str, float] | None:
    if not values:
        return None
    array = np.asarray(values, dtype=np.float64)
    return {
        "median": float(np.median(array)),
        "p05": float(np.percentile(array, 5)),
        "p95": float(np.percentile(array, 95)),
    }


def save_cause_plot(
    path: Path,
    reference_cells: set[tuple[int, int]],
    causes: dict[tuple[int, int], str],
    resolution: float,
) -> None:
    palette = {
        "preexisting_prior_gap": "#616161",
        "detector_no_batch_add_for_removed_prior": "#d32f2f",
        "merge_surface_band_rejection": "#f57c00",
        "merge_temporal_cell_rejection": "#7b1fa2",
        "merge_mixed_band_and_temporal": "#ec407a",
        "merge_xy_selection_or_mapping": "#00838f",
        "map_update_or_query_loss": "#1565c0",
        "unexpected_prior_loss_without_remove": "#000000",
        "no_prior_or_observed_add": "#795548",
    }
    fig, axis = plt.subplots(figsize=(11, 9))
    background = np.asarray(sorted(reference_cells), dtype=np.float64)
    axis.scatter(
        (background[:, 0] + 0.5) * resolution,
        (background[:, 1] + 0.5) * resolution,
        s=0.25,
        color="#dddddd",
        linewidths=0,
        label=f"reference coverage ({len(reference_cells):,})",
    )
    grouped: dict[str, list[tuple[int, int]]] = defaultdict(list)
    for cell, cause in causes.items():
        grouped[cause].append(cell)
    for cause in CAUSE_LABELS:
        cells = grouped.get(cause, [])
        if not cells:
            continue
        values = np.asarray(cells, dtype=np.float64)
        axis.scatter(
            (values[:, 0] + 0.5) * resolution,
            (values[:, 1] + 0.5) * resolution,
            s=7,
            color=palette[cause],
            linewidths=0,
            label=f"{CAUSE_LABELS[cause]} ({len(cells):,})",
        )
    axis.set_aspect("equal", adjustable="box")
    axis.set_xlabel("x")
    axis.set_ylabel("y")
    axis.set_title(f"Missing surface causes ({resolution:g} m XY cells)")
    axis.grid(True, alpha=0.18)
    axis.legend(markerscale=2.2, loc="best")
    fig.tight_layout()
    fig.savefig(path, dpi=220)
    plt.close(fig)


def save_baseline_delta_plot(
    path: Path,
    reference_cells: set[tuple[int, int]],
    current_missing: set[tuple[int, int]],
    baseline_missing: set[tuple[int, int]],
    resolution: float,
) -> None:
    retained = current_missing & baseline_missing
    recovered = baseline_missing - current_missing
    newly_missing = current_missing - baseline_missing
    fig, axis = plt.subplots(figsize=(11, 9))
    background = np.asarray(sorted(reference_cells), dtype=np.float64)
    axis.scatter(
        (background[:, 0] + 0.5) * resolution,
        (background[:, 1] + 0.5) * resolution,
        s=0.25,
        color="#e0e0e0",
        linewidths=0,
    )
    for cells, color, marker, label in (
        (retained, "#212121", "o", "retained holes"),
        (recovered, "#2e7d32", "+", "recovered by current run"),
        (newly_missing, "#c62828", "x", "new holes in current run"),
    ):
        if not cells:
            continue
        values = np.asarray(sorted(cells), dtype=np.float64)
        axis.scatter(
            (values[:, 0] + 0.5) * resolution,
            (values[:, 1] + 0.5) * resolution,
            s=10,
            color=color,
            marker=marker,
            linewidths=0.8,
            label=f"{label} ({len(cells):,})",
        )
    axis.set_aspect("equal", adjustable="box")
    axis.set_xlabel("x")
    axis.set_ylabel("y")
    axis.set_title(f"Missing-surface delta vs baseline ({resolution:g} m XY cells)")
    axis.grid(True, alpha=0.18)
    axis.legend(markerscale=2.0, loc="best")
    fig.tight_layout()
    fig.savefig(path, dpi=220)
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--prior", required=True, type=Path)
    parser.add_argument("--updated", required=True, type=Path)
    parser.add_argument("--reference", required=True, type=Path)
    parser.add_argument("--removed", required=True, type=Path)
    parser.add_argument("--batch-dir", required=True, type=Path)
    parser.add_argument("--merged-add", required=True, type=Path)
    parser.add_argument("--output-dir", required=True, type=Path)
    parser.add_argument("--baseline-updated", type=Path)
    parser.add_argument("--map-update-report", type=Path)
    parser.add_argument("--grid-resolution", type=float, default=0.2)
    parser.add_argument("--surface-resolution", type=float, default=0.5)
    parser.add_argument("--surface-percentile", type=float, default=20.0)
    parser.add_argument("--surface-band", type=float, default=0.35)
    parser.add_argument("--temporal-match-tolerance", type=float, default=0.35)
    parser.add_argument("--temporal-min-support-batches", type=int, default=2)
    parser.add_argument("--temporal-anchor-radius-cells", type=int, default=8)
    parser.add_argument("--temporal-anchor-min-cells", type=int, default=6)
    parser.add_argument("--temporal-anchor-percentile", type=float, default=75.0)
    parser.add_argument("--max-above-temporal-anchor", type=float, default=1.0)
    parser.add_argument("--direct-slope-radius-cells", type=int, default=5)
    parser.add_argument("--direct-slope-min-cells", type=int, default=6)
    parser.add_argument("--direct-slope-max-plane-rmse", type=float, default=0.5)
    parser.add_argument("--direct-slope-max-residual", type=float, default=0.5)
    args = parser.parse_args()

    if not math.isfinite(args.grid_resolution) or args.grid_resolution <= 0.0:
        parser.error("--grid-resolution must be finite and positive")
    if not math.isfinite(args.surface_resolution) or args.surface_resolution <= 0.0:
        parser.error("--surface-resolution must be finite and positive")

    reference_stats = build_cell_stats(args.reference, args.grid_resolution, None)
    reference_cells = set(reference_stats)
    roi = stats_roi(reference_stats, args.grid_resolution)
    prior_cells = set(build_cell_stats(args.prior, args.grid_resolution, roi))
    updated_cells = set(build_cell_stats(args.updated, args.grid_resolution, roi))
    missing = reference_cells - updated_cells

    removed_points = read_pcd_binary_xyz(args.removed)
    merged_add_points = read_pcd_binary_xyz(args.merged_add)
    removed_cells = key_set(cell_keys(removed_points, args.grid_resolution))
    merged_add_cells = key_set(cell_keys(merged_add_points, args.grid_resolution))

    batch_points, batch_ids, direct_support, _ = load_batch_candidates(args.batch_dir)
    batch_grid_keys = cell_keys(batch_points, args.grid_resolution)
    batch_cells = key_set(batch_grid_keys)
    surface_keys = cell_keys(batch_points, args.surface_resolution)
    unique_surface, surface_values = grouped_percentile(
        surface_keys,
        batch_points[:, 2],
        args.surface_percentile,
    )
    surface_heights = {
        (int(key[0]), int(key[1])): float(value)
        for key, value in zip(unique_surface, surface_values)
    }
    cell_batch_keys = np.column_stack((surface_keys, batch_ids.astype(np.int64)))
    unique_cell_batches, batch_values = grouped_percentile(
        cell_batch_keys,
        batch_points[:, 2],
        args.surface_percentile,
    )
    batch_heights: dict[tuple[int, int], list[float]] = defaultdict(list)
    for key, value in zip(unique_cell_batches, batch_values):
        batch_heights[(int(key[0]), int(key[1]))].append(float(value))
    direct_cells = key_set(surface_keys[direct_support])
    reference_surface_stats = build_cell_stats(
        args.reference,
        args.surface_resolution,
        None,
    )
    reference_surface_heights = {
        key: cell_mean(value) for key, value in reference_surface_stats.items()
    }
    _, temporal_rejected, protected = evaluate_filter(
        surface_heights,
        batch_heights,
        reference_surface_heights,
        args.temporal_match_tolerance,
        args.temporal_min_support_batches,
        args.temporal_anchor_radius_cells,
        args.temporal_anchor_min_cells,
        args.temporal_anchor_percentile,
        args.max_above_temporal_anchor,
        0.5,
        direct_cells,
        True,
        args.surface_resolution,
        args.direct_slope_radius_cells,
        args.direct_slope_min_cells,
        args.direct_slope_max_plane_rmse,
        args.direct_slope_max_residual,
    )

    in_band_cells: set[tuple[int, int]] = set()
    outside_band_cells: set[tuple[int, int]] = set()
    temporal_rejected_cells: set[tuple[int, int]] = set()
    accepted_cells: set[tuple[int, int]] = set()
    candidate_z_by_missing: dict[tuple[int, int], list[float]] = defaultdict(list)
    for point, grid_key, surface_key_array in zip(
        batch_points,
        batch_grid_keys,
        surface_keys,
    ):
        grid_key_tuple = (int(grid_key[0]), int(grid_key[1]))
        surface_key_tuple = (int(surface_key_array[0]), int(surface_key_array[1]))
        if grid_key_tuple in missing:
            candidate_z_by_missing[grid_key_tuple].append(float(point[2]))
        if abs(float(point[2]) - surface_heights[surface_key_tuple]) > args.surface_band + 1.0e-9:
            outside_band_cells.add(grid_key_tuple)
            continue
        in_band_cells.add(grid_key_tuple)
        if surface_key_tuple in temporal_rejected:
            temporal_rejected_cells.add(grid_key_tuple)
        else:
            accepted_cells.add(grid_key_tuple)

    causes: dict[tuple[int, int], str] = {}
    for cell in missing:
        if cell not in prior_cells:
            cause = "preexisting_prior_gap"
        elif cell in merged_add_cells:
            cause = "map_update_or_query_loss"
        elif cell in batch_cells:
            has_temporal = cell in temporal_rejected_cells
            has_band = cell in in_band_cells
            if cell in accepted_cells:
                cause = "merge_xy_selection_or_mapping"
            elif has_temporal:
                cause = (
                    "merge_mixed_band_and_temporal"
                    if cell in outside_band_cells
                    else "merge_temporal_cell_rejection"
                )
            elif has_band:
                cause = "merge_temporal_cell_rejection"
            else:
                cause = "merge_surface_band_rejection"
        elif cell in removed_cells:
            cause = "detector_no_batch_add_for_removed_prior"
        elif cell in prior_cells:
            cause = "unexpected_prior_loss_without_remove"
        else:
            cause = "no_prior_or_observed_add"
        causes[cell] = cause

    cause_counts = Counter(causes.values())
    cause_quality: dict[str, Any] = {}
    for cause in CAUSE_LABELS:
        cells = {cell for cell, value in causes.items() if value == cause}
        if not cells:
            continue
        best_abs_dz: list[float] = []
        candidate_counts: list[float] = []
        for cell in cells:
            values = candidate_z_by_missing.get(cell, [])
            candidate_counts.append(float(len(values)))
            if values:
                reference_height = cell_mean(reference_stats[cell])
                best_abs_dz.append(min(abs(value - reference_height) for value in values))
        cause_quality[cause] = {
            "cells": len(cells),
            "reference_points": int(sum(reference_stats[cell][0] for cell in cells)),
            "batch_candidate_count": describe_values(candidate_counts),
            "best_candidate_abs_dz_to_reference_m": describe_values(best_abs_dz),
        }

    components = connected_components(missing)
    largest_components = []
    for component in components[:20]:
        xs = [cell[0] for cell in component]
        ys = [cell[1] for cell in component]
        largest_components.append({
            "cells": len(component),
            "reference_points": int(sum(reference_stats[cell][0] for cell in component)),
            "cause_counts": dict(Counter(causes[cell] for cell in component)),
            "bbox_xy_m": [
                min(xs) * args.grid_resolution,
                (max(xs) + 1) * args.grid_resolution,
                min(ys) * args.grid_resolution,
                (max(ys) + 1) * args.grid_resolution,
            ],
        })

    map_update_snapshot = None
    if args.map_update_report:
        with args.map_update_report.open("r", encoding="utf-8") as stream:
            report = json.load(stream)
        map_update_snapshot = {
            "input": report.get("input"),
            "update_result": report.get("update_result"),
            "quantitative_analysis": report.get("quantitative_analysis"),
        }

    baseline_delta = None
    if args.baseline_updated:
        baseline_cells = set(build_cell_stats(
            args.baseline_updated,
            args.grid_resolution,
            roi,
        ))
        baseline_missing = reference_cells - baseline_cells
        baseline_delta = {
            "baseline_missing_cells": len(baseline_missing),
            "current_missing_cells": len(missing),
            "retained_missing_cells": len(missing & baseline_missing),
            "recovered_cells": len(baseline_missing - missing),
            "newly_missing_cells": len(missing - baseline_missing),
        }
    else:
        baseline_missing = set()

    args.output_dir.mkdir(parents=True, exist_ok=True)
    cause_plot = args.output_dir / "missing_surface_causes.png"
    save_cause_plot(cause_plot, reference_cells, causes, args.grid_resolution)
    baseline_plot = None
    if args.baseline_updated:
        baseline_plot = args.output_dir / "baseline_hole_delta.png"
        save_baseline_delta_plot(
            baseline_plot,
            reference_cells,
            missing,
            baseline_missing,
            args.grid_resolution,
        )

    no_batch_add = {
        cell for cell, cause in causes.items()
        if cause == "detector_no_batch_add_for_removed_prior"
    }
    summary = {
        "schema_version": "car_detection_missing_surface_cause_v2",
        "grid_resolution_m": args.grid_resolution,
        "inputs": {
            "prior": str(args.prior),
            "updated": str(args.updated),
            "reference": str(args.reference),
            "removed": str(args.removed),
            "batch_dir": str(args.batch_dir),
            "merged_add": str(args.merged_add),
            "baseline_updated": str(args.baseline_updated) if args.baseline_updated else None,
            "map_update_report": str(args.map_update_report) if args.map_update_report else None,
        },
        "reference_cells": len(reference_cells),
        "prior_reference_coverage_cells": len(reference_cells & prior_cells),
        "preexisting_prior_gap_cells": len(reference_cells - prior_cells),
        "updated_reference_coverage_cells": len(reference_cells & updated_cells),
        "missing_cells": len(missing),
        "update_induced_missing_cells": len(missing & prior_cells),
        "missing_reference_points": int(sum(reference_stats[cell][0] for cell in missing)),
        "cause_counts": dict(cause_counts),
        "cause_quality": cause_quality,
        "no_batch_add_nearest_batch_cell_chebyshev_bins": nearest_chebyshev_bins(
            no_batch_add,
            batch_cells,
        ),
        "temporal_rejected_surface_cells": len(temporal_rejected),
        "protected_direct_slope_surface_cells": len(protected),
        "largest_components": largest_components,
        "baseline_delta": baseline_delta,
        "map_update_report_snapshot": map_update_snapshot,
        "outputs": {
            "cause_plot": str(cause_plot),
            "baseline_delta_plot": str(baseline_plot) if baseline_plot else None,
        },
    }
    output_json = args.output_dir / "missing_surface_cause.json"
    with output_json.open("w", encoding="utf-8") as stream:
        json.dump(summary, stream, ensure_ascii=False, indent=2, sort_keys=True)
        stream.write("\n")
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
