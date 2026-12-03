#!/usr/bin/env python3
"""Compare an A prior PLY and B observation PLY by XY cells and plot dz maps."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


PLY_NUMPY_TYPES = {
    "char": "i1", "int8": "i1", "uchar": "u1", "uint8": "u1",
    "short": "<i2", "int16": "<i2", "ushort": "<u2", "uint16": "<u2",
    "int": "<i4", "int32": "<i4", "uint": "<u4", "uint32": "<u4",
    "float": "<f4", "float32": "<f4", "double": "<f8", "float64": "<f8",
}

def read_ply_header(path: Path) -> tuple[int, np.dtype, int]:
    vertex_count = 0
    properties: list[tuple[str, str]] = []
    header_bytes = 0
    in_vertex = False
    with path.open("rb") as stream:
        while True:
            line = stream.readline()
            if not line:
                raise RuntimeError(f"missing end_header in {path}")
            header_bytes += len(line)
            text = line.decode("ascii").strip()
            if text.startswith("element "):
                fields = text.split()
                in_vertex = fields[1] == "vertex"
                if in_vertex:
                    vertex_count = int(fields[2])
            elif text.startswith("property ") and in_vertex:
                fields = text.split()
                if fields[1] == "list" or fields[1] not in PLY_NUMPY_TYPES:
                    raise RuntimeError(f"unsupported PLY vertex property: {text}")
                properties.append((fields[2], PLY_NUMPY_TYPES[fields[1]]))
            elif text == "end_header":
                break
    if vertex_count <= 0 or [p[0] for p in properties[:3]] != ["x", "y", "z"]:
        raise RuntimeError(f"PLY must begin with x/y/z vertex data: {path}")
    return vertex_count, np.dtype(properties, align=False), header_bytes

def update_cell_stats(
    cells: dict[tuple[int, int], list[float]],
    points: np.ndarray,
    grid_resolution: float,
) -> None:
    cell_ids = np.floor(points[:, :2] / grid_resolution).astype(np.int64)
    for cell, z in zip(cell_ids, points[:, 2]):
        key = (int(cell[0]), int(cell[1]))
        stats = cells.setdefault(key, [0.0, math.inf, -math.inf, 0.0])
        stats[0] += 1.0
        stats[1] = min(stats[1], float(z))
        stats[2] = max(stats[2], float(z))
        stats[3] += float(z)


def build_cell_stats(
    path: Path,
    grid_resolution: float,
    roi: tuple[float, float, float, float] | None,
) -> dict[tuple[int, int], list[float]]:
    vertex_count, vertex_dtype, header_bytes = read_ply_header(path)
    stats: dict[tuple[int, int], list[float]] = {}
    chunk_vertices = 1_000_000
    with path.open("rb") as stream:
        stream.seek(header_bytes)
        remaining = vertex_count
        while remaining:
            count = min(chunk_vertices, remaining)
            raw = np.fromfile(stream, dtype=vertex_dtype, count=count)
            if raw.size != count:
                raise RuntimeError(f"truncated PLY: {path}")
            points = np.column_stack((raw["x"], raw["y"], raw["z"])).astype(np.float64, copy=False)
            finite = np.isfinite(points).all(axis=1)
            if roi is not None:
                x_min, x_max, y_min, y_max = roi
                finite &= (
                    (points[:, 0] >= x_min)
                    & (points[:, 0] <= x_max)
                    & (points[:, 1] >= y_min)
                    & (points[:, 1] <= y_max)
                )
            if np.any(finite):
                update_cell_stats(stats, points[finite], grid_resolution)
            remaining -= count
    return stats


def cell_mean(stats: list[float]) -> float:
    return stats[3] / max(stats[0], 1.0)


def compare_cells(
    prior_stats: dict[tuple[int, int], list[float]],
    b_stats: dict[tuple[int, int], list[float]],
) -> dict[str, Any]:
    candidate_cells = set(prior_stats)
    reference_cells = set(b_stats)
    common_cells = sorted(candidate_cells.intersection(reference_cells))
    candidate_only_cells = sorted(candidate_cells - reference_cells)
    reference_only_cells = sorted(reference_cells - candidate_cells)
    rows = []
    weighted_values = []
    for cell in common_cells:
        a = prior_stats[cell]
        b = b_stats[cell]
        dz_mean = cell_mean(b) - cell_mean(a)
        dz_min = b[1] - a[1]
        dz_max = b[2] - a[2]
        weight = min(a[0], b[0])
        rows.append((cell[0], cell[1], dz_mean, dz_min, dz_max, a[0], b[0], weight))
        weighted_values.extend([dz_mean] * int(min(weight, 50.0)))

    arr = np.asarray(rows, dtype=np.float64) if rows else np.empty((0, 8), dtype=np.float64)
    weighted = np.asarray(weighted_values, dtype=np.float64)
    candidate_only = (
        np.asarray(candidate_only_cells, dtype=np.int64).reshape((-1, 2))
        if candidate_only_cells
        else np.empty((0, 2), dtype=np.int64)
    )
    reference_only = (
        np.asarray(reference_only_cells, dtype=np.int64).reshape((-1, 2))
        if reference_only_cells
        else np.empty((0, 2), dtype=np.int64)
    )
    coverage_ratio = (
        float(len(common_cells)) / float(len(reference_cells))
        if reference_cells
        else None
    )
    overlap_ratio = (
        float(len(common_cells)) / float(len(candidate_cells))
        if candidate_cells
        else None
    )
    if len(arr) == 0:
        return {
            "common_cells": 0,
            "cell_array": arr,
            "weighted_dz": weighted,
            "candidate_only_cells": candidate_only,
            "reference_only_cells": reference_only,
            "summary": {
                "candidate_cells": len(candidate_cells),
                "reference_cells": len(reference_cells),
                "common_cells": 0,
                "candidate_only_cells": len(candidate_only_cells),
                "reference_only_cells": len(reference_only_cells),
                "reference_coverage_ratio": coverage_ratio,
                "candidate_overlap_ratio": overlap_ratio,
            },
        }

    dz = arr[:, 2]
    median_dz = float(np.median(dz))
    near_median_0p5 = float(np.mean(np.abs(dz - median_dz) <= 0.5))
    near_zero_0p5 = float(np.mean(np.abs(dz) <= 0.5))
    summary = {
        "candidate_cells": int(len(candidate_cells)),
        "reference_cells": int(len(reference_cells)),
        "candidate_only_cells": int(len(candidate_only_cells)),
        "reference_only_cells": int(len(reference_only_cells)),
        "reference_coverage_ratio": coverage_ratio,
        "candidate_overlap_ratio": overlap_ratio,
        # Retain the original field names for existing reports.
        "prior_cells": int(len(prior_stats)),
        "b_cells": int(len(b_stats)),
        "common_cells": int(len(arr)),
        "cell_dz_mean_mean": float(np.mean(dz)),
        "cell_dz_mean_median": median_dz,
        "cell_dz_mean_std": float(np.std(dz)),
        "cell_dz_mean_p01": float(np.percentile(dz, 1)),
        "cell_dz_mean_p05": float(np.percentile(dz, 5)),
        "cell_dz_mean_p25": float(np.percentile(dz, 25)),
        "cell_dz_mean_p75": float(np.percentile(dz, 75)),
        "cell_dz_mean_p95": float(np.percentile(dz, 95)),
        "cell_dz_mean_p99": float(np.percentile(dz, 99)),
        "cells_within_median_pm_0p5_ratio": near_median_0p5,
        "cells_within_zero_pm_0p5_ratio": near_zero_0p5,
        "cells_b_lower_than_a_by_0p5_ratio": float(np.mean(dz < -0.5)),
        "cells_b_higher_than_a_by_0p5_ratio": float(np.mean(dz > 0.5)),
        "candidate_above_reference_by_0p5_cells": int(np.count_nonzero(dz < -0.5)),
        "candidate_above_reference_by_0p5_ratio": float(np.mean(dz < -0.5)),
        "candidate_below_reference_by_0p5_cells": int(np.count_nonzero(dz > 0.5)),
        "candidate_below_reference_by_0p5_ratio": float(np.mean(dz > 0.5)),
    }
    if len(weighted) > 0:
        summary.update(
            {
                "weighted_dz_median": float(np.median(weighted)),
                "weighted_dz_p05": float(np.percentile(weighted, 5)),
                "weighted_dz_p95": float(np.percentile(weighted, 95)),
            }
        )
    return {
        "common_cells": int(len(arr)),
        "cell_array": arr,
        "weighted_dz": weighted,
        "candidate_only_cells": candidate_only,
        "reference_only_cells": reference_only,
        "summary": summary,
    }


def save_outputs(
    out_dir: Path,
    comparison: dict[str, Any],
    grid_resolution: float,
) -> dict[str, str]:
    out_dir.mkdir(parents=True, exist_ok=True)
    arr = comparison["cell_array"]
    outputs: dict[str, str] = {}
    csv_path = out_dir / "cell_dz.csv"
    np.savetxt(
        csv_path,
        arr,
        delimiter=",",
        header="cell_u,cell_v,dz_mean,dz_min,dz_max,prior_count,b_count,weight",
        comments="",
    )
    outputs["cell_dz_csv"] = str(csv_path)

    if len(arr) == 0:
        return outputs

    xs = (arr[:, 0] + 0.5) * grid_resolution
    ys = (arr[:, 1] + 0.5) * grid_resolution
    dz = arr[:, 2]

    fig, axis = plt.subplots(figsize=(10, 10))
    scatter = axis.scatter(
        xs,
        ys,
        c=dz,
        s=2.0,
        cmap="coolwarm",
        vmin=-8.0,
        vmax=8.0,
        linewidths=0,
    )
    axis.set_aspect("equal", adjustable="box")
    axis.set_xlabel("x")
    axis.set_ylabel("y")
    axis.set_title(
        f"Reference mean z - candidate mean z per {grid_resolution:g} m cell")
    axis.grid(True, alpha=0.2)
    fig.colorbar(scatter, ax=axis, label="dz (m)")
    fig.tight_layout()
    heatmap_path = out_dir / "b_prior_cell_dz_heatmap.png"
    fig.savefig(heatmap_path, dpi=220)
    plt.close(fig)
    outputs["heatmap_png"] = str(heatmap_path)

    fig, axis = plt.subplots(figsize=(10, 4.5))
    axis.hist(dz, bins=160, color="#4c78a8", alpha=0.85)
    axis.axvline(float(np.median(dz)), color="#d62728", linewidth=1.5, label="median")
    axis.axvline(0.0, color="black", linewidth=1.0, linestyle="--", label="zero")
    axis.set_xlabel("cell mean dz = B - prior (m)")
    axis.set_ylabel("cells")
    axis.set_title("Per-cell dz distribution")
    axis.grid(True, axis="y", alpha=0.25)
    axis.legend()
    fig.tight_layout()
    hist_path = out_dir / "b_prior_cell_dz_hist.png"
    fig.savefig(hist_path, dpi=180)
    plt.close(fig)
    outputs["hist_png"] = str(hist_path)

    candidate_only = comparison["candidate_only_cells"]
    reference_only = comparison["reference_only_cells"]
    aligned = np.abs(dz) <= 0.5
    candidate_high = dz < -0.5
    candidate_low = dz > 0.5

    fig, axis = plt.subplots(figsize=(10, 10))
    axis.scatter(
        xs[aligned],
        ys[aligned],
        s=0.8,
        color="#d6d6d6",
        linewidths=0,
        label=f"aligned |dz| <= 0.5 m ({int(np.count_nonzero(aligned)):,})",
    )
    axis.scatter(
        xs[candidate_high],
        ys[candidate_high],
        s=2.0,
        color="#c62828",
        linewidths=0,
        label=f"candidate high residue ({int(np.count_nonzero(candidate_high)):,})",
    )
    axis.scatter(
        xs[candidate_low],
        ys[candidate_low],
        s=2.0,
        color="#1565c0",
        linewidths=0,
        label=f"candidate below reference ({int(np.count_nonzero(candidate_low)):,})",
    )
    if len(reference_only) > 0:
        axis.scatter(
            (reference_only[:, 0] + 0.5) * grid_resolution,
            (reference_only[:, 1] + 0.5) * grid_resolution,
            s=3.0,
            color="#111111",
            linewidths=0,
            label=f"missing candidate coverage ({len(reference_only):,})",
        )
    if len(candidate_only) > 0:
        axis.scatter(
            (candidate_only[:, 0] + 0.5) * grid_resolution,
            (candidate_only[:, 1] + 0.5) * grid_resolution,
            s=0.7,
            color="#f9a825",
            alpha=0.25,
            linewidths=0,
            label=f"candidate-only coverage ({len(candidate_only):,})",
        )
    axis.set_aspect("equal", adjustable="box")
    axis.set_xlabel("x")
    axis.set_ylabel("y")
    axis.set_title(f"Surface alignment classification ({grid_resolution:g} m XY cells)")
    axis.grid(True, alpha=0.2)
    axis.legend(markerscale=4, loc="best")
    fig.tight_layout()
    classification_path = out_dir / "surface_alignment_classification.png"
    fig.savefig(classification_path, dpi=220)
    plt.close(fig)
    outputs["classification_png"] = str(classification_path)

    return outputs


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--prior", "--candidate", dest="prior", required=True, type=Path)
    parser.add_argument("--b", "--reference", dest="b", required=True, type=Path)
    parser.add_argument("--output_dir", required=True, type=Path)
    parser.add_argument("--grid_resolution", type=float, default=0.5)
    parser.add_argument("--roi", help="Optional xmin,xmax,ymin,ymax")
    args = parser.parse_args()

    if not math.isfinite(args.grid_resolution) or args.grid_resolution <= 0.0:
        parser.error("--grid_resolution must be a finite positive number")

    roi = None
    if args.roi:
        values = [float(item) for item in args.roi.split(",")]
        if len(values) != 4:
            raise ValueError("--roi must be xmin,xmax,ymin,ymax")
        if not all(math.isfinite(value) for value in values):
            parser.error("--roi values must be finite")
        if values[0] > values[1] or values[2] > values[3]:
            parser.error("--roi bounds must satisfy xmin<=xmax and ymin<=ymax")
        roi = (values[0], values[1], values[2], values[3])

    prior_stats = build_cell_stats(args.prior, args.grid_resolution, roi)
    b_stats = build_cell_stats(args.b, args.grid_resolution, roi)
    comparison = compare_cells(prior_stats, b_stats)
    outputs = save_outputs(args.output_dir, comparison, args.grid_resolution)
    summary = {
        "prior": str(args.prior),
        "b": str(args.b),
        "grid_resolution": args.grid_resolution,
        "roi": roi,
        **comparison["summary"],
        "outputs": outputs,
    }
    summary_path = args.output_dir / "summary.json"
    summary_path.write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(summary, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
