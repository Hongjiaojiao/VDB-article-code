#!/usr/bin/env python3
import argparse
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def read_ascii_pcd(path):
    with open(path, "r", encoding="ascii", errors="replace") as f:
        for i, line in enumerate(f):
            if line.startswith("DATA"):
                skip = i + 1
                break
        else:
            raise ValueError(f"missing DATA line: {path}")
    return np.loadtxt(path, skiprows=skip)


def sample_indices(mask, max_points, seed):
    idx = np.flatnonzero(mask)
    if idx.size > max_points:
        idx = np.random.default_rng(seed).choice(idx, size=max_points, replace=False)
    return idx


def scatter_xy(ax, x, y, mask, color, label, size=1.0, alpha=0.55, max_points=220000, seed=1):
    idx = sample_indices(mask, max_points, seed)
    if idx.size:
        ax.scatter(
            x[idx],
            y[idx],
            s=size,
            c=color,
            alpha=alpha,
            label=f"{label} ({int(mask.sum())})",
            linewidths=0,
        )


def scatter_xz(ax, x, z, mask, color, label, size=1.0, alpha=0.55, max_points=220000, seed=1):
    idx = sample_indices(mask, max_points, seed)
    if idx.size:
        ax.scatter(
            x[idx],
            z[idx],
            s=size,
            c=color,
            alpha=alpha,
            label=f"{label} ({int(mask.sum())})",
            linewidths=0,
        )


def finish_xy(fig, ax, title):
    ax.set_title(title)
    ax.set_xlabel("x")
    ax.set_ylabel("y")
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, linewidth=0.3, alpha=0.3)
    ax.legend(markerscale=4, loc="best")
    fig.tight_layout()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--pcd", required=True)
    parser.add_argument("--output_dir", required=True)
    parser.add_argument("--single_source_threshold", type=float, required=True)
    parser.add_argument("--multi_source_threshold", type=float, required=True)
    args = parser.parse_args()

    pcd = Path(args.pcd)
    out = Path(args.output_dir)
    out.mkdir(parents=True, exist_ok=True)
    arr = read_ascii_pcd(pcd)

    x, y, z = arr[:, 0], arr[:, 1], arr[:, 2]
    confidence_gap = arr[:, 9]
    remove_mask = arr[:, 12].astype(int)
    decision = arr[:, 13].astype(int)
    removed = decision == 2

    suffix = (
        f"single={args.single_source_threshold:.4f}, "
        f"multi={args.multi_source_threshold:.4f}"
    )

    fig, ax = plt.subplots(figsize=(14, 10), dpi=180)
    scatter_xy(ax, x, y, decision == 0, "#bdbdbd", "no_decision", alpha=0.35, max_points=130000, seed=1)
    scatter_xy(ax, x, y, decision == 2, "#d62728", "fused_removed", alpha=0.55, max_points=220000, seed=2)
    scatter_xy(ax, x, y, decision == 1, "#1f77b4", "fused_added", alpha=0.55, max_points=180000, seed=3)
    scatter_xy(ax, x, y, decision == 3, "#ffbf00", "conflict", size=5, alpha=0.95, max_points=50000, seed=4)
    finish_xy(fig, ax, f"Multi-source fusion debug: decision types after remove confidence filter ({suffix})")
    fig.savefig(out / "fusion_debug_decision_bev.png")
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(14, 10), dpi=180)
    idx = sample_indices(decision != 3, 420000, 5)
    sc = ax.scatter(
        x[idx],
        y[idx],
        c=confidence_gap[idx],
        cmap="viridis",
        s=1,
        alpha=0.65,
        linewidths=0,
        vmin=0,
        vmax=max(0.75, float(np.nanmax(confidence_gap))),
    )
    scatter_xy(ax, x, y, decision == 3, "#ffbf00", "conflict", size=6, alpha=0.95, max_points=50000, seed=6)
    ax.set_title(f"Multi-source fusion debug: confidence_gap heatmap after remove confidence filter ({suffix})")
    ax.set_xlabel("x")
    ax.set_ylabel("y")
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, linewidth=0.3, alpha=0.3)
    ax.legend(markerscale=4, loc="best")
    fig.colorbar(sc, ax=ax).set_label("confidence_gap")
    fig.tight_layout()
    fig.savefig(out / "fusion_debug_confidence_gap_bev.png")
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(14, 10), dpi=180)
    scatter_xy(ax, x, y, removed & (remove_mask == 1), "#2ca02c", "loader-only removed", alpha=0.55, max_points=180000, seed=7)
    scatter_xy(ax, x, y, removed & (remove_mask == 2), "#9467bd", "truck-only removed", alpha=0.75, max_points=180000, seed=8)
    scatter_xy(ax, x, y, removed & (remove_mask == 3), "#111111", "loader+truck removed", alpha=0.45, max_points=220000, seed=9)
    scatter_xy(ax, x, y, decision == 0, "#bdbdbd", "no_decision", alpha=0.28, max_points=120000, seed=10)
    finish_xy(fig, ax, f"Multi-source fusion debug: removed source masks after remove confidence filter ({suffix})")
    fig.savefig(out / "fusion_debug_source_masks_bev.png")
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(14, 7), dpi=180)
    scatter_xz(ax, x, z, decision == 0, "#bdbdbd", "no_decision", alpha=0.35, max_points=130000, seed=11)
    scatter_xz(ax, x, z, decision == 2, "#d62728", "fused_removed", alpha=0.55, max_points=220000, seed=12)
    scatter_xz(ax, x, z, decision == 1, "#1f77b4", "fused_added", alpha=0.55, max_points=180000, seed=13)
    scatter_xz(ax, x, z, decision == 3, "#ffbf00", "conflict", size=5, alpha=0.95, max_points=50000, seed=14)
    ax.set_title(f"Multi-source fusion debug: X/Z decision types after remove confidence filter ({suffix})")
    ax.set_xlabel("x")
    ax.set_ylabel("z")
    ax.grid(True, linewidth=0.3, alpha=0.3)
    ax.legend(markerscale=4, loc="best")
    fig.tight_layout()
    fig.savefig(out / "fusion_debug_decision_xz.png")
    plt.close(fig)

    conflict = decision == 3
    if conflict.any():
        margin = 5.0
        xmin, xmax = x[conflict].min() - margin, x[conflict].max() + margin
        ymin, ymax = y[conflict].min() - margin, y[conflict].max() + margin
        box = (x >= xmin) & (x <= xmax) & (y >= ymin) & (y <= ymax)
        fig, ax = plt.subplots(figsize=(12, 9), dpi=180)
        scatter_xy(ax, x, y, box & (decision == 0), "#bdbdbd", "no_decision", alpha=0.35, max_points=100000, seed=15)
        scatter_xy(ax, x, y, box & (decision == 2), "#d62728", "fused_removed", alpha=0.55, max_points=180000, seed=16)
        scatter_xy(ax, x, y, box & (decision == 1), "#1f77b4", "fused_added", alpha=0.55, max_points=180000, seed=17)
        scatter_xy(ax, x, y, box & (decision == 3), "#ffbf00", "conflict", size=6, alpha=0.95, max_points=50000, seed=18)
        finish_xy(fig, ax, f"Multi-source fusion debug: conflict zoom after remove confidence filter ({suffix})")
        fig.savefig(out / "fusion_debug_conflict_zoom_bev.png")
        plt.close(fig)

    summary = {
        "schema_version": "fusion_debug_visualization_summary_v3",
        "source_pcd": str(pcd),
        "remove_confidence_filter": {
            "score": "confidence_gap",
            "single_source_resolved_threshold": args.single_source_threshold,
            "multi_source_resolved_threshold": args.multi_source_threshold,
        },
        "decision_counts": {
            "no_decision": int((decision == 0).sum()),
            "fused_added": int((decision == 1).sum()),
            "fused_removed": int((decision == 2).sum()),
            "conflict": int((decision == 3).sum()),
        },
        "removed_source_masks": {
            "loader_only": int((removed & (remove_mask == 1)).sum()),
            "truck_only": int((removed & (remove_mask == 2)).sum()),
            "loader_truck_both": int((removed & (remove_mask == 3)).sum()),
        },
        "figures": [
            "fusion_debug_decision_bev.png",
            "fusion_debug_confidence_gap_bev.png",
            "fusion_debug_source_masks_bev.png",
            "fusion_debug_decision_xz.png",
            "fusion_debug_conflict_zoom_bev.png",
        ],
    }
    with open(out / "debug_visualization_summary.json", "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)


if __name__ == "__main__":
    main()
