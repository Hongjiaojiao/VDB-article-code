#!/usr/bin/env python3
"""Generate an offline debug report for run_car_detection_bag outputs."""

from __future__ import annotations

import argparse
import html
import json
import math
from pathlib import Path
from typing import Any

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def load_json(path: Path) -> dict[str, Any]:
    with path.open("r", encoding="utf-8") as stream:
        return json.load(stream)


def load_jsonl(path: Path) -> list[dict[str, Any]]:
    rows: list[dict[str, Any]] = []
    with path.open("r", encoding="utf-8") as stream:
        for line in stream:
            line = line.strip()
            if not line:
                continue
            rows.append(json.loads(line))
    return rows


def read_pcd_binary_xyz(path: Path) -> np.ndarray:
    header: list[str] = []
    with path.open("rb") as stream:
        while True:
            line = stream.readline()
            if not line:
                raise RuntimeError(f"missing DATA line in PCD: {path}")
            decoded = line.decode("ascii", errors="replace").strip()
            header.append(decoded)
            if decoded.startswith("DATA "):
                if decoded != "DATA binary":
                    raise RuntimeError(f"only binary PCD is supported: {path}")
                break
        data = stream.read()

    point_count = None
    for line in header:
        if line.startswith("POINTS "):
            point_count = int(line.split()[1])
            break
    if point_count is None:
        raise RuntimeError(f"missing POINTS in PCD header: {path}")

    xyz = np.frombuffer(data, dtype=np.float32, count=point_count * 3)
    if xyz.size != point_count * 3:
        raise RuntimeError(f"PCD data size does not match header: {path}")
    return xyz.reshape((-1, 3)).astype(np.float64, copy=False)


def ensure_dir(path: Path) -> None:
    path.mkdir(parents=True, exist_ok=True)


def elapsed_minutes(stamps: np.ndarray, bag_start: float) -> np.ndarray:
    return (stamps - bag_start) / 60.0


def save_detection_timeline(
    debug_rows: list[dict[str, Any]],
    bag_start: float,
    out_path: Path,
) -> None:
    times = elapsed_minutes(
        np.array([float(row["stamp"]) for row in debug_rows], dtype=np.float64),
        bag_start,
    )
    raw = np.array([int(row["raw_candidate_cells"]) for row in debug_rows])
    confirmed = np.array([int(row["confirmed_cells"]) for row in debug_rows])
    accepted = np.array([int(row["accepted_cells"]) for row in debug_rows])
    remove_updates = np.array([int(row["remove_updates"]) for row in debug_rows])
    add_updates = np.array([int(row.get("add_updates", 0)) for row in debug_rows])

    fig, axes = plt.subplots(2, 1, figsize=(12, 8), sharex=True)
    axes[0].plot(times, raw, label="raw candidate cells", color="#7b61ff", linewidth=1.7)
    axes[0].plot(times, confirmed, label="confirmed cells", color="#008f7a", linewidth=1.7)
    axes[0].plot(times, accepted, label="accepted cells", color="#d35400", linewidth=1.7)
    axes[0].set_ylabel("cells")
    axes[0].grid(True, alpha=0.25)
    axes[0].legend(loc="upper left")

    axes[1].bar(times - 0.015, remove_updates, width=0.03, color="#345995", label="remove updates")
    axes[1].bar(times + 0.015, add_updates, width=0.03, color="#d17a22", label="add updates")
    axes[1].set_ylabel("updates")
    axes[1].set_xlabel("elapsed time (min)")
    axes[1].grid(True, axis="y", alpha=0.25)
    axes[1].legend(loc="upper left")

    for ax in axes:
        for minute in (3, 6, 9):
            ax.axvline(minute, color="#222222", linestyle="--", linewidth=1, alpha=0.35)
            ax.text(minute + 0.02, ax.get_ylim()[1] * 0.92, f"{minute}min", fontsize=8)

    fig.suptitle("5s detection timeline")
    fig.tight_layout()
    fig.savefig(out_path, dpi=160)
    plt.close(fig)


def save_snapshot_load_timeline(
    debug_rows: list[dict[str, Any]],
    bag_start: float,
    out_path: Path,
) -> None:
    times = elapsed_minutes(
        np.array([float(row["stamp"]) for row in debug_rows], dtype=np.float64),
        bag_start,
    )
    active_keyframes = np.array([int(row["active_keyframes"]) for row in debug_rows])
    snapshot_points_m = np.array([int(row["snapshot_points"]) for row in debug_rows]) / 1e6
    grid_cells_k = np.array([int(row["grid_cells"]) for row in debug_rows]) / 1e3

    fig, axis_left = plt.subplots(figsize=(12, 5))
    axis_right = axis_left.twinx()

    axis_left.plot(times, active_keyframes, color="#1f77b4", label="active keyframes", linewidth=1.8)
    axis_left.plot(times, grid_cells_k, color="#9467bd", label="grid cells (k)", linewidth=1.8)
    axis_right.plot(times, snapshot_points_m, color="#e67e22", label="snapshot points (M)", linewidth=1.8)

    axis_left.set_xlabel("elapsed time (min)")
    axis_left.set_ylabel("keyframes / grid cells (k)")
    axis_right.set_ylabel("snapshot points (M)")
    axis_left.grid(True, alpha=0.25)

    handles_left, labels_left = axis_left.get_legend_handles_labels()
    handles_right, labels_right = axis_right.get_legend_handles_labels()
    axis_left.legend(handles_left + handles_right, labels_left + labels_right, loc="upper left")

    for minute in (3, 6, 9):
        axis_left.axvline(minute, color="#222222", linestyle="--", linewidth=1, alpha=0.35)

    fig.suptitle("snapshot workload per detection")
    fig.tight_layout()
    fig.savefig(out_path, dpi=160)
    plt.close(fig)


def save_batch_counts(summary: dict[str, Any], out_path: Path) -> None:
    batches = summary.get("batches", [])
    labels = [batch["label"] for batch in batches]
    remove_counts = np.array([int(batch["removed_points"]) for batch in batches])
    add_counts = np.array([int(batch.get("added_points", 0)) for batch in batches])

    fig, axis = plt.subplots(figsize=(8, 5))
    x = np.arange(len(labels))
    width = 0.38
    remove_bars = axis.bar(x - width / 2.0, remove_counts, width, color="#48639c", label="remove")
    add_bars = axis.bar(x + width / 2.0, add_counts, width, color="#d17a22", label="add")
    axis.set_xticks(x)
    axis.set_xticklabels(labels)
    axis.set_ylabel("points")
    axis.set_title("remove/add output per batch")
    axis.grid(True, axis="y", alpha=0.25)
    axis.legend(loc="upper left")
    for bars, counts in ((remove_bars, remove_counts), (add_bars, add_counts)):
        for bar, count in zip(bars, counts):
            axis.text(
                bar.get_x() + bar.get_width() / 2.0,
                bar.get_height(),
                f"{int(count):,}",
                ha="center",
                va="bottom",
                fontsize=8,
                rotation=90,
            )
    fig.tight_layout()
    fig.savefig(out_path, dpi=160)
    plt.close(fig)


def downsample_for_scatter(points: np.ndarray, max_points: int) -> np.ndarray:
    if len(points) <= max_points:
        return points
    step = int(math.ceil(len(points) / max_points))
    return points[::step]


def save_points_topdown(
    batch_points: list[tuple[str, np.ndarray]],
    out_path: Path,
    max_points_per_batch: int,
    title: str,
) -> None:
    batch_points = [(label, points) for label, points in batch_points if len(points) > 0]
    if not batch_points:
        return
    colors = ["#28536b", "#c44900", "#3a7d44", "#7b2cbf", "#a62639"]
    all_points = np.vstack([points[:, :2] for _, points in batch_points if len(points) > 0])
    x_min, y_min = all_points.min(axis=0)
    x_max, y_max = all_points.max(axis=0)

    fig, axis = plt.subplots(figsize=(9, 9))
    for idx, (label, points) in enumerate(batch_points):
        sampled = downsample_for_scatter(points, max_points_per_batch)
        axis.scatter(
            sampled[:, 0],
            sampled[:, 1],
            s=0.15,
            alpha=0.55,
            color=colors[idx % len(colors)],
            label=f"{label} ({len(points):,})",
            linewidths=0,
        )
    axis.set_aspect("equal", adjustable="box")
    axis.set_xlim(x_min, x_max)
    axis.set_ylim(y_min, y_max)
    axis.set_xlabel("x")
    axis.set_ylabel("y")
    axis.set_title(title)
    axis.grid(True, alpha=0.2)
    axis.legend(markerscale=12, loc="best")
    fig.tight_layout()
    fig.savefig(out_path, dpi=200)
    plt.close(fig)


def save_points_height_hist(
    batch_points: list[tuple[str, np.ndarray]],
    out_path: Path,
    title: str,
) -> None:
    batch_points = [(label, points) for label, points in batch_points if len(points) > 0]
    if not batch_points:
        return
    fig, axis = plt.subplots(figsize=(10, 5))
    for label, points in batch_points:
        axis.hist(points[:, 2], bins=80, histtype="step", linewidth=1.5, label=label)
    axis.set_xlabel("z")
    axis.set_ylabel("point count")
    axis.set_title(title)
    axis.grid(True, axis="y", alpha=0.25)
    axis.legend()
    fig.tight_layout()
    fig.savefig(out_path, dpi=160)
    plt.close(fig)


def save_points_side_profile(
    batch_points: list[tuple[str, np.ndarray]],
    out_path: Path,
    max_points_per_batch: int,
    title: str,
) -> None:
    batch_points = [(label, points) for label, points in batch_points if len(points) > 0]
    if not batch_points:
        return

    all_xy = np.vstack([points[:, :2] for _, points in batch_points])
    centered_xy = all_xy - np.mean(all_xy, axis=0)
    covariance = centered_xy.T @ centered_xy / max(1, len(centered_xy) - 1)
    eigvals, eigvecs = np.linalg.eigh(covariance)
    horizontal_axis = eigvecs[:, int(np.argmax(eigvals))]

    colors = ["#59a14f", "#f28e2b", "#4c78a8", "#7b2cbf", "#a62639"]
    fig, axis = plt.subplots(figsize=(13, 5))
    for idx, (label, points) in enumerate(batch_points):
        xy = points[:, :2]
        s = (xy - np.mean(all_xy, axis=0)) @ horizontal_axis
        sampled_indices = np.arange(len(points))
        if len(points) > max_points_per_batch:
            step = int(math.ceil(len(points) / max_points_per_batch))
            sampled_indices = sampled_indices[::step]
        axis.scatter(
            s[sampled_indices],
            points[sampled_indices, 2],
            s=0.18,
            alpha=0.62,
            color=colors[idx % len(colors)],
            label=f"{label} ({len(points):,})",
            linewidths=0,
        )

    axis.set_xlabel("horizontal principal axis (m)")
    axis.set_ylabel("z")
    axis.set_title(title)
    axis.grid(True, alpha=0.25)
    axis.legend(markerscale=12, loc="best")
    fig.tight_layout()
    fig.savefig(out_path, dpi=180)
    plt.close(fig)


def save_batch_topdowns(
    batch_points: list[tuple[str, np.ndarray]],
    out_dir: Path,
    max_points_per_batch: int,
    prefix: str,
) -> list[Path]:
    paths: list[Path] = []
    for label, points in batch_points:
        if len(points) == 0:
            continue
        sampled = downsample_for_scatter(points, max_points_per_batch)
        fig, axis = plt.subplots(figsize=(7, 7))
        axis.scatter(sampled[:, 0], sampled[:, 1], s=0.18, alpha=0.65, linewidths=0)
        axis.set_aspect("equal", adjustable="box")
        axis.set_xlabel("x")
        axis.set_ylabel("y")
        axis.set_title(f"{label} {prefix} top-down ({len(points):,} points)")
        axis.grid(True, alpha=0.2)
        path = out_dir / f"{prefix}_topdown_{label}.png"
        fig.tight_layout()
        fig.savefig(path, dpi=180)
        plt.close(fig)
        paths.append(path)
    return paths


def summarize_points(points: np.ndarray) -> dict[str, float]:
    return {
        "count": float(len(points)),
        "min_x": float(np.min(points[:, 0])),
        "max_x": float(np.max(points[:, 0])),
        "min_y": float(np.min(points[:, 1])),
        "max_y": float(np.max(points[:, 1])),
        "min_z": float(np.min(points[:, 2])),
        "max_z": float(np.max(points[:, 2])),
        "mean_z": float(np.mean(points[:, 2])),
    }


def html_img(path: Path, base_dir: Path, alt: str) -> str:
    rel = path.relative_to(base_dir).as_posix()
    return f'<figure><img src="{html.escape(rel)}" alt="{html.escape(alt)}"><figcaption>{html.escape(alt)}</figcaption></figure>'


def build_html_report(
    output_dir: Path,
    report_dir: Path,
    summary: dict[str, Any],
    debug_rows: list[dict[str, Any]],
    point_summaries: list[tuple[str, dict[str, float]]],
    image_paths: dict[str, Path],
    batch_image_paths: list[Path],
) -> None:
    total_removed = int(summary.get("total_removed_points", 0))
    total_added = int(summary.get("total_added_points", 0))
    batches = summary.get("batches", [])
    first_debug = debug_rows[0] if debug_rows else {}
    last_debug = debug_rows[-1] if debug_rows else {}

    batch_rows = "\n".join(
        "<tr>"
        f"<td>{html.escape(str(batch['label']))}</td>"
        f"<td>{int(batch['removed_points']):,}</td>"
        f"<td>{int(batch.get('added_points', 0)):,}</td>"
        f"<td>{html.escape(str(batch['removed_pcd']))}</td>"
        f"<td>{html.escape(str(batch.get('added_pcd', '')))}</td>"
        "</tr>"
        for batch in batches
    )
    point_rows = "\n".join(
        "<tr>"
        f"<td>{html.escape(label)}</td>"
        f"<td>{int(stats['count']):,}</td>"
        f"<td>{stats['min_x']:.3f} .. {stats['max_x']:.3f}</td>"
        f"<td>{stats['min_y']:.3f} .. {stats['max_y']:.3f}</td>"
        f"<td>{stats['min_z']:.3f} .. {stats['max_z']:.3f}</td>"
        f"<td>{stats['mean_z']:.3f}</td>"
        "</tr>"
        for label, stats in point_summaries
    )

    images = "\n".join(
        [
            html_img(image_paths["batch_counts"], report_dir, "3min batch remove counts"),
            html_img(image_paths["detection_timeline"], report_dir, "5s detection state transitions"),
            html_img(image_paths["workload"], report_dir, "active keyframes and snapshot workload"),
            html_img(image_paths["remove_topdown"], report_dir, "top-down remove overlay"),
            html_img(image_paths["add_topdown"], report_dir, "top-down add overlay"),
            html_img(image_paths["add_side_profile"], report_dir, "add side-height profile overlay"),
            html_img(image_paths["remove_height_hist"], report_dir, "remove height distribution"),
            html_img(image_paths["add_height_hist"], report_dir, "add height distribution"),
        ]
        + [
            html_img(path, report_dir, f"single batch top-down {path.stem}")
            for path in batch_image_paths
        ]
    )

    html_text = f"""<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <title>car_detection debug report</title>
  <style>
    body {{ margin: 0; font-family: -apple-system, BlinkMacSystemFont, Segoe UI, sans-serif; color: #17202a; background: #f5f7fa; }}
    main {{ max-width: 1180px; margin: 0 auto; padding: 28px; }}
    h1, h2 {{ margin: 0 0 14px; }}
    section {{ background: white; border: 1px solid #dfe6ee; border-radius: 8px; padding: 20px; margin: 18px 0; }}
    .grid {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(220px, 1fr)); gap: 12px; }}
    .metric {{ border: 1px solid #e1e7ef; border-radius: 6px; padding: 12px; background: #fbfcfe; }}
    .metric strong {{ display: block; font-size: 24px; margin-top: 4px; }}
    table {{ width: 100%; border-collapse: collapse; font-size: 14px; }}
    th, td {{ border-bottom: 1px solid #e1e7ef; padding: 8px; text-align: left; vertical-align: top; }}
    img {{ max-width: 100%; border: 1px solid #dde4ed; border-radius: 6px; background: white; }}
    figure {{ margin: 20px 0; }}
    figcaption {{ color: #52606d; font-size: 13px; margin-top: 6px; }}
    code {{ background: #eef2f7; padding: 2px 4px; border-radius: 4px; }}
    ol li {{ margin: 9px 0; }}
  </style>
</head>
<body>
<main>
  <h1>car_detection debug report</h1>
  <section>
    <h2>Run overview</h2>
    <div class="grid">
      <div class="metric">total batches<strong>{int(summary.get("total_batches", 0))}</strong></div>
      <div class="metric">total remove points<strong>{total_removed:,}</strong></div>
      <div class="metric">total add points<strong>{total_added:,}</strong></div>
      <div class="metric">saved keyframes<strong>{int(summary.get("keyframes_saved", 0)):,}</strong></div>
      <div class="metric">detections<strong>{int(summary.get("detections_run", 0)):,}</strong></div>
      <div class="metric">cloud messages<strong>{int(summary.get("cloud_messages_in_window", 0)):,}</strong></div>
      <div class="metric">prior points used<strong>{int(summary.get("prior_points_used", 0)):,}</strong></div>
    </div>
  </section>

  <section>
    <h2>Step-by-step pipeline</h2>
    <ol>
      <li>Load prior map from <code>{html.escape(summary.get("prior_ply", ""))}</code>. Prior crop enabled: <code>{html.escape(str(summary.get("prior_crop_enabled", "")))}</code>.</li>
      <li>Load odometry and raw LiDAR from <code>{html.escape(summary.get("bag_path", ""))}</code>. Cloud topic: <code>{html.escape(summary.get("cloud_topic", ""))}</code>.</li>
      <li>Align all points to the initial_vdb_builder voxel-center contract from <code>{html.escape(summary.get("target_metadata_path", ""))}</code>.</li>
      <li>Save vehicle keyframes only when translation is at least {float(summary.get("keyframe_distance_m", 0.0)):.3f} m or rotation is at least {float(summary.get("keyframe_angle_rad", 0.0)):.3f} rad.</li>
      <li>Run terrain-change detection every {float(summary.get("detection_interval_s", 0.0)):.3f} s. Debug snapshots record candidate cells, confirmed cells, accepted regions, remove updates, and add updates.</li>
      <li>Export remove/add batches every {float(summary.get("export_interval_s", 0.0)):.3f} s. Final incomplete tail export: <code>{html.escape(str(summary.get("export_final_incomplete", "")))}</code>.</li>
    </ol>
  </section>

  <section>
    <h2>Batch outputs</h2>
    <table>
      <thead><tr><th>label</th><th>removed points</th><th>added points</th><th>remove PCD</th><th>add PCD</th></tr></thead>
      <tbody>{batch_rows}</tbody>
    </table>
  </section>

  <section>
    <h2>Point bounds</h2>
    <table>
      <thead><tr><th>batch</th><th>count</th><th>x range</th><th>y range</th><th>z range</th><th>mean z</th></tr></thead>
      <tbody>{point_rows}</tbody>
    </table>
  </section>

  <section>
    <h2>Detection snapshots</h2>
    <p>First snapshot id: {html.escape(str(first_debug.get("snapshot_id", "")))}. Last snapshot id: {html.escape(str(last_debug.get("snapshot_id", "")))}.</p>
    <p>Last snapshot raw candidates: {int(last_debug.get("raw_candidate_cells", 0)):,}; confirmed cells: {int(last_debug.get("confirmed_cells", 0)):,}; accepted cells: {int(last_debug.get("accepted_cells", 0)):,}; remove updates: {int(last_debug.get("remove_updates", 0)):,}; add updates: {int(last_debug.get("add_updates", 0)):,}.</p>
  </section>

  <section>
    <h2>Figures</h2>
    {images}
  </section>
</main>
</body>
</html>
"""
    (report_dir / "index.html").write_text(html_text, encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output_dir", required=True, type=Path)
    parser.add_argument("--report_dir", type=Path)
    parser.add_argument("--max_scatter_points", type=int, default=250_000)
    args = parser.parse_args()

    output_dir = args.output_dir.resolve()
    report_dir = (args.report_dir or (output_dir / "debug_visualization")).resolve()
    ensure_dir(report_dir)

    summary = load_json(output_dir / "summary.json")
    debug_rows = load_jsonl(output_dir / "debug_detections.jsonl")
    if not debug_rows:
        raise RuntimeError("debug_detections.jsonl is empty")

    image_paths = {
        "detection_timeline": report_dir / "detection_timeline.png",
        "workload": report_dir / "snapshot_workload.png",
        "batch_counts": report_dir / "batch_counts.png",
        "remove_topdown": report_dir / "remove_topdown_overlay.png",
        "add_topdown": report_dir / "add_topdown_overlay.png",
        "add_side_profile": report_dir / "add_side_profile_overlay.png",
        "remove_height_hist": report_dir / "remove_height_hist.png",
        "add_height_hist": report_dir / "add_height_hist.png",
    }

    save_detection_timeline(debug_rows, float(summary["bag_start_time"]), image_paths["detection_timeline"])
    save_snapshot_load_timeline(debug_rows, float(summary["bag_start_time"]), image_paths["workload"])
    save_batch_counts(summary, image_paths["batch_counts"])

    remove_batch_points: list[tuple[str, np.ndarray]] = []
    add_batch_points: list[tuple[str, np.ndarray]] = []
    point_summaries: list[tuple[str, dict[str, float]]] = []
    for batch in summary.get("batches", []):
        label = str(batch["label"])
        remove_points = read_pcd_binary_xyz(Path(batch["removed_pcd"]))
        add_points = read_pcd_binary_xyz(Path(batch["added_pcd"]))
        remove_batch_points.append((label, remove_points))
        add_batch_points.append((label, add_points))
        if len(remove_points) > 0:
            point_summaries.append((f"{label} remove", summarize_points(remove_points)))
        if len(add_points) > 0:
            point_summaries.append((f"{label} add", summarize_points(add_points)))

    save_points_topdown(
        remove_batch_points,
        image_paths["remove_topdown"],
        args.max_scatter_points,
        "remove points top-down overlay")
    save_points_topdown(
        add_batch_points,
        image_paths["add_topdown"],
        args.max_scatter_points,
        "add points top-down overlay")
    save_points_height_hist(
        remove_batch_points,
        image_paths["remove_height_hist"],
        "remove point height distribution")
    save_points_height_hist(
        add_batch_points,
        image_paths["add_height_hist"],
        "add point height distribution")
    save_points_side_profile(
        add_batch_points,
        image_paths["add_side_profile"],
        args.max_scatter_points,
        "add points side-height overlay")
    batch_image_paths = []
    batch_image_paths += save_batch_topdowns(
        remove_batch_points,
        report_dir,
        args.max_scatter_points,
        "remove")
    batch_image_paths += save_batch_topdowns(
        add_batch_points,
        report_dir,
        args.max_scatter_points,
        "add")
    if add_batch_points:
        middle_label, middle_points = add_batch_points[len(add_batch_points) // 2]
        middle_side_path = report_dir / f"add_side_profile_{middle_label}.png"
        save_points_side_profile(
            [(middle_label, middle_points)],
            middle_side_path,
            args.max_scatter_points,
            f"{middle_label} add side-height profile")
        batch_image_paths.append(middle_side_path)

    build_html_report(
        output_dir,
        report_dir,
        summary,
        debug_rows,
        point_summaries,
        image_paths,
        batch_image_paths,
    )

    print(f"wrote report: {report_dir / 'index.html'}")
    for path in image_paths.values():
        print(f"wrote figure: {path}")
    for path in batch_image_paths:
        print(f"wrote figure: {path}")


if __name__ == "__main__":
    main()
