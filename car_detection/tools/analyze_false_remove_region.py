#!/usr/bin/env python3
"""Local debug visualization for false remove regions."""

from __future__ import annotations

import argparse
import csv
import json
import math
import struct
from bisect import bisect_left
from pathlib import Path
from typing import Any

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import rosbag


POINT_DTYPE = np.dtype(
    {
        "names": ["x", "y", "z", "intensity", "time"],
        "formats": ["<f4", "<f4", "<f4", "<f4", "<f4"],
        "offsets": [0, 4, 8, 12, 18],
        "itemsize": 22,
    }
)


def parse_roi(value: str) -> tuple[float, float, float, float]:
    parts = [float(item) for item in value.split(",")]
    if len(parts) != 4:
        raise argparse.ArgumentTypeError("ROI must be x_min,x_max,y_min,y_max")
    x_min, x_max, y_min, y_max = parts
    if x_min >= x_max or y_min >= y_max:
        raise argparse.ArgumentTypeError("ROI min must be smaller than max")
    return x_min, x_max, y_min, y_max


def load_json(path: Path) -> dict[str, Any]:
    with path.open("r", encoding="utf-8") as stream:
        return json.load(stream)


PLY_SCALAR_SIZES = {
    "char": 1, "int8": 1, "uchar": 1, "uint8": 1,
    "short": 2, "int16": 2, "ushort": 2, "uint16": 2,
    "int": 4, "int32": 4, "uint": 4, "uint32": 4,
    "float": 4, "float32": 4, "double": 8, "float64": 8,
}

def ply_header(path: Path) -> tuple[int, int, int]:
    property_names: list[str] = []
    vertex_stride = 0
    vertex_count = 0
    header_bytes = 0
    in_vertex = False
    with path.open("rb") as stream:
        while True:
            line = stream.readline()
            if not line:
                raise RuntimeError(f"missing end_header: {path}")
            header_bytes += len(line)
            text = line.decode("ascii").strip()
            if text.startswith("element "):
                fields = text.split()
                in_vertex = fields[1] == "vertex"
                if in_vertex:
                    vertex_count = int(fields[2])
            elif text.startswith("property ") and in_vertex:
                fields = text.split()
                if fields[1] == "list" or fields[1] not in PLY_SCALAR_SIZES:
                    raise RuntimeError(f"unsupported PLY vertex property: {text}")
                property_names.append(fields[-1])
                vertex_stride += PLY_SCALAR_SIZES[fields[1]]
            elif text == "end_header":
                break
    if property_names[:3] != ["x", "y", "z"]:
        raise RuntimeError(f"PLY must begin with x/y/z properties: {path}")
    return vertex_count, vertex_stride, header_bytes

def read_ply_roi(path: Path, roi: tuple[float, float, float, float], margin: float) -> np.ndarray:
    x_min, x_max, y_min, y_max = roi
    x_min -= margin
    x_max += margin
    y_min -= margin
    y_max += margin
    vertex_count, stride, header_bytes = ply_header(path)
    points: list[tuple[float, float, float]] = []
    with path.open("rb") as stream:
        stream.seek(header_bytes)
        for _ in range(vertex_count):
            record = stream.read(stride)
            if len(record) != stride:
                raise RuntimeError(f"truncated PLY: {path}")
            x, y, z = struct.unpack_from("<fff", record, 0)
            if x_min <= x <= x_max and y_min <= y <= y_max:
                points.append((x, y, z))
    if not points:
        return np.empty((0, 3), dtype=np.float64)
    return np.asarray(points, dtype=np.float64)


def read_pcd_binary_xyz(path: Path) -> np.ndarray:
    point_count = None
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
    points = np.frombuffer(data, dtype=np.float32, count=point_count * 3)
    return points.reshape((-1, 3)).astype(np.float64, copy=False)


def filter_roi(points: np.ndarray, roi: tuple[float, float, float, float], margin: float = 0.0) -> np.ndarray:
    x_min, x_max, y_min, y_max = roi
    mask = (
        (points[:, 0] >= x_min - margin)
        & (points[:, 0] <= x_max + margin)
        & (points[:, 1] >= y_min - margin)
        & (points[:, 1] <= y_max + margin)
    )
    return points[mask]


def quat_to_matrix(q: np.ndarray) -> np.ndarray:
    x, y, z, w = q
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 1e-12:
        return np.eye(3)
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def quat_angle(q_prev: np.ndarray, q_cur: np.ndarray) -> float:
    q_prev = q_prev / max(np.linalg.norm(q_prev), 1e-12)
    q_cur = q_cur / max(np.linalg.norm(q_cur), 1e-12)
    dot = abs(float(np.dot(q_prev, q_cur)))
    dot = min(1.0, max(-1.0, dot))
    return 2.0 * math.acos(dot)


def load_odometry(
    bag_path: Path,
    odom_topic: str,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    stamps: list[float] = []
    positions: list[tuple[float, float, float]] = []
    quats: list[tuple[float, float, float, float]] = []
    with rosbag.Bag(str(bag_path)) as bag:
        for _, msg, _ in bag.read_messages(topics=[odom_topic]):
            stamp = msg.header.stamp.to_sec()
            if stamp <= 0.0:
                continue
            pose = msg.pose.pose
            stamps.append(stamp)
            positions.append((pose.position.x, pose.position.y, pose.position.z))
            quats.append(
                (
                    pose.orientation.x,
                    pose.orientation.y,
                    pose.orientation.z,
                    pose.orientation.w,
                )
            )
    order = np.argsort(np.asarray(stamps))
    return (
        np.asarray(stamps, dtype=np.float64)[order],
        np.asarray(positions, dtype=np.float64)[order],
        np.asarray(quats, dtype=np.float64)[order],
    )


def nearest_odom(
    stamp: float,
    stamps: np.ndarray,
    positions: np.ndarray,
    quats: np.ndarray,
    max_time_diff: float,
) -> tuple[np.ndarray, np.ndarray] | None:
    idx = bisect_left(stamps, stamp)
    choices: list[int] = []
    if idx < len(stamps):
        choices.append(idx)
    if idx > 0:
        choices.append(idx - 1)
    if not choices:
        return None
    best = min(choices, key=lambda item: abs(float(stamps[item]) - stamp))
    if abs(float(stamps[best]) - stamp) > max_time_diff:
        return None
    return positions[best], quats[best]


def align_to_vdb(points: np.ndarray, origin: float = 0.025, voxel_size: float = 0.05) -> np.ndarray:
    indices = np.floor((points - origin) / voxel_size + 0.5)
    return origin + indices * voxel_size


def downsample(points: np.ndarray, leaf_size: float) -> np.ndarray:
    if len(points) == 0:
        return points
    keys = np.floor(points / leaf_size).astype(np.int64)
    _, unique_indices = np.unique(keys, axis=0, return_index=True)
    return points[np.sort(unique_indices)]


def extract_current_keyframe_roi_points(
    bag_path: Path,
    cloud_topic: str,
    stamps: np.ndarray,
    positions: np.ndarray,
    quats: np.ndarray,
    start_time: float,
    end_time: float,
    roi: tuple[float, float, float, float],
    roi_margin: float,
    excluded_intensities: set[float],
    keyframe_distance: float,
    keyframe_angle: float,
    max_time_diff: float,
    leaf_size: float,
) -> tuple[np.ndarray, np.ndarray, int, int]:
    x_min, x_max, y_min, y_max = roi
    x_min -= roi_margin
    x_max += roi_margin
    y_min -= roi_margin
    y_max += roi_margin
    all_points: list[np.ndarray] = []
    all_keyframe_ids: list[np.ndarray] = []
    last_position: np.ndarray | None = None
    last_quat: np.ndarray | None = None
    keyframe_id = 0
    cloud_count = 0
    saved_keyframes = 0

    with rosbag.Bag(str(bag_path)) as bag:
        for _, msg, _ in bag.read_messages(topics=[cloud_topic]):
            cloud_stamp = msg.header.stamp.to_sec()
            if cloud_stamp <= 0.0:
                continue
            if cloud_stamp < start_time:
                continue
            if cloud_stamp > end_time:
                break
            cloud_count += 1
            odom = nearest_odom(cloud_stamp, stamps, positions, quats, max_time_diff)
            if odom is None:
                continue
            position, quat = odom
            should_save = last_position is None
            if last_position is not None and last_quat is not None:
                should_save = (
                    np.linalg.norm(position - last_position) >= keyframe_distance
                    or quat_angle(last_quat, quat) >= keyframe_angle
                )
            if not should_save:
                continue

            arr = np.ndarray(
                shape=(msg.width * msg.height,),
                dtype=POINT_DTYPE,
                buffer=msg.data,
            )
            local = np.column_stack((arr["x"], arr["y"], arr["z"])).astype(np.float64, copy=False)
            finite = np.isfinite(local).all(axis=1)
            range_sq = np.sum(local * local, axis=1)
            mask = finite & (range_sq >= 1.0) & (range_sq <= 180.0 * 180.0)
            if excluded_intensities:
                intensity = arr["intensity"].astype(np.float64, copy=False)
                keep_intensity = np.ones(len(arr), dtype=bool)
                for value in excluded_intensities:
                    keep_intensity &= intensity != value
                mask &= keep_intensity
            local = local[mask]
            if len(local) == 0:
                continue

            rotation = quat_to_matrix(quat)
            world = local @ rotation.T + position
            roi_mask = (
                (world[:, 0] >= x_min)
                & (world[:, 0] <= x_max)
                & (world[:, 1] >= y_min)
                & (world[:, 1] <= y_max)
            )
            world = world[roi_mask]
            if len(world) == 0:
                last_position = position
                last_quat = quat
                keyframe_id += 1
                saved_keyframes += 1
                continue

            world = downsample(world, leaf_size)
            world = align_to_vdb(world)
            all_points.append(world)
            all_keyframe_ids.append(np.full(len(world), keyframe_id, dtype=np.int32))

            last_position = position
            last_quat = quat
            keyframe_id += 1
            saved_keyframes += 1

    if not all_points:
        return np.empty((0, 3)), np.empty((0,), dtype=np.int32), cloud_count, saved_keyframes
    return (
        np.vstack(all_points),
        np.concatenate(all_keyframe_ids),
        cloud_count,
        saved_keyframes,
    )


def cell_indices(points: np.ndarray, grid_resolution: float) -> np.ndarray:
    return np.floor(points[:, :2] / grid_resolution).astype(np.int64)


def build_cell_stats(
    prior: np.ndarray,
    current: np.ndarray,
    current_keyframe_ids: np.ndarray,
    remove: np.ndarray,
    grid_resolution: float,
) -> list[dict[str, Any]]:
    stats: dict[tuple[int, int], dict[str, Any]] = {}

    def item_for(key: tuple[int, int]) -> dict[str, Any]:
        return stats.setdefault(
            key,
            {
                "cell_u": key[0],
                "cell_v": key[1],
                "prior_count": 0,
                "prior_z_min": math.inf,
                "prior_z_max": -math.inf,
                "current_count": 0,
                "current_z_min": math.inf,
                "current_z_max": -math.inf,
                "current_keyframes": set(),
                "remove_count": 0,
                "remove_z_min": math.inf,
                "remove_z_max": -math.inf,
            },
        )

    for points, name in ((prior, "prior"), (remove, "remove")):
        if len(points) == 0:
            continue
        cells = cell_indices(points, grid_resolution)
        for key_arr, point in zip(cells, points):
            key = (int(key_arr[0]), int(key_arr[1]))
            row = item_for(key)
            row[f"{name}_count"] += 1
            row[f"{name}_z_min"] = min(row[f"{name}_z_min"], float(point[2]))
            row[f"{name}_z_max"] = max(row[f"{name}_z_max"], float(point[2]))

    if len(current) > 0:
        cells = cell_indices(current, grid_resolution)
        for key_arr, point, keyframe_id in zip(cells, current, current_keyframe_ids):
            key = (int(key_arr[0]), int(key_arr[1]))
            row = item_for(key)
            row["current_count"] += 1
            row["current_z_min"] = min(row["current_z_min"], float(point[2]))
            row["current_z_max"] = max(row["current_z_max"], float(point[2]))
            row["current_keyframes"].add(int(keyframe_id))

    rows = []
    for row in stats.values():
        row["current_keyframe_count"] = len(row.pop("current_keyframes"))
        for key, value in list(row.items()):
            if isinstance(value, float) and not math.isfinite(value):
                row[key] = None
        if row["prior_z_max"] is not None and row["current_z_min"] is not None:
            row["prior_high_minus_current_low"] = row["prior_z_max"] - row["current_z_min"]
        else:
            row["prior_high_minus_current_low"] = None
        rows.append(row)
    rows.sort(key=lambda item: (-item["remove_count"], item["cell_u"], item["cell_v"]))
    return rows


def write_cell_csv(path: Path, rows: list[dict[str, Any]]) -> None:
    if not rows:
        path.write_text("", encoding="utf-8")
        return
    fields = [
        "cell_u",
        "cell_v",
        "prior_count",
        "prior_z_min",
        "prior_z_max",
        "current_count",
        "current_z_min",
        "current_z_max",
        "current_keyframe_count",
        "prior_high_minus_current_low",
        "remove_count",
        "remove_z_min",
        "remove_z_max",
    ]
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for row in rows:
            writer.writerow({field: row.get(field) for field in fields})


def save_topdown(
    path: Path,
    roi: tuple[float, float, float, float],
    prior: np.ndarray,
    current: np.ndarray,
    remove: np.ndarray,
) -> None:
    fig, axis = plt.subplots(figsize=(9, 9))
    if len(prior):
        axis.scatter(prior[:, 0], prior[:, 1], s=0.35, c="0.70", alpha=0.35, linewidths=0, label=f"prior ROI {len(prior):,}")
    if len(current):
        axis.scatter(current[:, 0], current[:, 1], s=0.7, c="#00a6d6", alpha=0.45, linewidths=0, label=f"0-3min current keyframe ROI {len(current):,}")
    if len(remove):
        axis.scatter(remove[:, 0], remove[:, 1], s=1.0, c="#d62728", alpha=0.75, linewidths=0, label=f"003min remove ROI {len(remove):,}")
    x_min, x_max, y_min, y_max = roi
    axis.plot([x_min, x_max, x_max, x_min, x_min], [y_min, y_min, y_max, y_max, y_min], "k--", lw=1)
    axis.set_aspect("equal", adjustable="box")
    axis.set_xlabel("x")
    axis.set_ylabel("y")
    axis.set_title("false-remove ROI: prior / current keyframes / 003min remove")
    axis.grid(True, alpha=0.25)
    axis.legend(markerscale=8, fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=200)
    plt.close(fig)


def save_height_scatter(
    path: Path,
    roi: tuple[float, float, float, float],
    prior: np.ndarray,
    current: np.ndarray,
    remove: np.ndarray,
) -> None:
    fig, axis = plt.subplots(figsize=(11, 6))
    if len(prior):
        axis.scatter(prior[:, 1], prior[:, 2], s=0.5, c="0.65", alpha=0.22, linewidths=0, label="prior")
    if len(current):
        axis.scatter(current[:, 1], current[:, 2], s=0.8, c="#00a6d6", alpha=0.35, linewidths=0, label="current")
    if len(remove):
        axis.scatter(remove[:, 1], remove[:, 2], s=1.0, c="#d62728", alpha=0.65, linewidths=0, label="remove")
    axis.set_xlabel("y")
    axis.set_ylabel("z")
    axis.set_title("ROI height profile by y")
    axis.grid(True, alpha=0.25)
    axis.legend(markerscale=8)
    _, _, y_min, y_max = roi
    axis.set_xlim(y_min, y_max)
    fig.tight_layout()
    fig.savefig(path, dpi=180)
    plt.close(fig)


def save_gap_heatmap(
    path: Path,
    roi: tuple[float, float, float, float],
    rows: list[dict[str, Any]],
    grid_resolution: float,
) -> None:
    cells = [
        row
        for row in rows
        if row["remove_count"] > 0 and row["prior_high_minus_current_low"] is not None
    ]
    fig, axis = plt.subplots(figsize=(9, 9))
    if cells:
        xs = np.array([(row["cell_u"] + 0.5) * grid_resolution for row in cells])
        ys = np.array([(row["cell_v"] + 0.5) * grid_resolution for row in cells])
        gaps = np.array([row["prior_high_minus_current_low"] for row in cells])
        sizes = np.clip(np.array([row["remove_count"] for row in cells], dtype=np.float64) / 8.0, 5.0, 80.0)
        sc = axis.scatter(xs, ys, c=gaps, s=sizes, cmap="inferno", alpha=0.85, linewidths=0)
        fig.colorbar(sc, ax=axis, label="prior max z - current min z (m)")
    x_min, x_max, y_min, y_max = roi
    axis.plot([x_min, x_max, x_max, x_min, x_min], [y_min, y_min, y_max, y_max, y_min], "k--", lw=1)
    axis.set_aspect("equal", adjustable="box")
    axis.set_xlabel("x")
    axis.set_ylabel("y")
    axis.set_title("remove cells colored by vertical gap")
    axis.grid(True, alpha=0.25)
    fig.tight_layout()
    fig.savefig(path, dpi=200)
    plt.close(fig)


def save_metadata_hist(path: Path, metadata_path: Path, roi_remove_count: int) -> tuple[dict[str, int], dict[str, int]]:
    weight_bins: dict[str, int] = {}
    confirmations: dict[str, int] = {}
    # Metadata is already in the same order as PCD, but this helper summarizes the full batch.
    # ROI-specific metadata requires index masks; full-batch distribution is enough to show the threshold behavior.
    with metadata_path.open("r", encoding="utf-8") as stream:
        for line in stream:
            record = json.loads(line)
            weight = float(record["valid_weight"])
            weight_key = f"{weight:.2f}"
            weight_bins[weight_key] = weight_bins.get(weight_key, 0) + 1
            conf_key = str(int(record["confirmations"]))
            confirmations[conf_key] = confirmations.get(conf_key, 0) + 1
    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    axes[0].bar(list(weight_bins.keys()), list(weight_bins.values()), color="#48639c")
    axes[0].set_title("full 003min valid_weight")
    axes[0].set_xlabel("valid_weight")
    axes[0].set_ylabel("points")
    axes[1].bar(list(confirmations.keys()), list(confirmations.values()), color="#4c956c")
    axes[1].set_title("full 003min confirmations")
    axes[1].set_xlabel("confirmations")
    axes[1].set_ylabel("points")
    fig.suptitle(f"metadata distribution; ROI remove count = {roi_remove_count:,}")
    fig.tight_layout()
    fig.savefig(path, dpi=160)
    plt.close(fig)
    return weight_bins, confirmations


def write_html(path: Path, image_paths: dict[str, Path], summary_lines: list[str], table_rows: list[dict[str, Any]]) -> None:
    rel = lambda p: p.relative_to(path.parent).as_posix()
    rows_html = "\n".join(
        "<tr>"
        f"<td>{row['cell_u']}</td>"
        f"<td>{row['cell_v']}</td>"
        f"<td>{row['remove_count']}</td>"
        f"<td>{row['prior_count']}</td>"
        f"<td>{row['current_count']}</td>"
        f"<td>{row['current_keyframe_count']}</td>"
        f"<td>{row['prior_high_minus_current_low']:.3f}</td>"
        f"<td>{row['prior_z_min']:.3f}..{row['prior_z_max']:.3f}</td>"
        f"<td>{row['current_z_min']:.3f}..{row['current_z_max']:.3f}</td>"
        "</tr>"
        for row in table_rows
        if row["prior_high_minus_current_low"] is not None
        and row["prior_z_min"] is not None
        and row["current_z_min"] is not None
    )
    images = "\n".join(
        f'<figure><img src="{rel(image)}"><figcaption>{name}</figcaption></figure>'
        for name, image in image_paths.items()
    )
    html = f"""<!doctype html>
<html><head><meta charset="utf-8"><title>false remove ROI debug</title>
<style>
body {{ font-family: sans-serif; margin: 24px; background: #f7f9fb; color: #1f2933; }}
section {{ background: white; border: 1px solid #dde4ed; border-radius: 8px; padding: 18px; margin: 16px 0; }}
img {{ max-width: 100%; border: 1px solid #dde4ed; border-radius: 6px; }}
table {{ border-collapse: collapse; width: 100%; font-size: 13px; }}
td, th {{ border-bottom: 1px solid #e6edf5; padding: 6px; text-align: right; }}
td:first-child, th:first-child {{ text-align: left; }}
code {{ background: #eef2f7; padding: 2px 4px; border-radius: 4px; }}
</style></head><body>
<h1>false remove ROI debug</h1>
<section><h2>Summary</h2><ul>{"".join(f"<li>{line}</li>" for line in summary_lines)}</ul></section>
<section><h2>Figures</h2>{images}</section>
<section><h2>Top remove cells in ROI</h2>
<table><thead><tr><th>cell_u</th><th>cell_v</th><th>remove</th><th>prior</th><th>current</th><th>current kfs</th><th>gap</th><th>prior z</th><th>current z</th></tr></thead>
<tbody>{rows_html}</tbody></table></section>
</body></html>
"""
    path.write_text(html, encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run_dir", required=True, type=Path)
    parser.add_argument("--roi", type=parse_roi, required=True)
    parser.add_argument("--out_dir", type=Path)
    parser.add_argument("--batch_label", default="003min")
    parser.add_argument("--roi_margin", type=float, default=1.0)
    parser.add_argument("--cloud_topic", default="/carla/loader_sensor_mount/lidar")
    parser.add_argument("--odom_topic", default="/carla/loader_sensor_mount/odometry")
    args = parser.parse_args()

    run_dir = args.run_dir.resolve()
    out_dir = (args.out_dir or (run_dir / "debug_visualization" / "false_remove_roi")).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    summary = load_json(run_dir / "summary.json")
    batch = next(item for item in summary["batches"] if item["label"] == args.batch_label)

    prior = read_ply_roi(Path(summary["prior_ply"]), args.roi, args.roi_margin)
    remove_full = read_pcd_binary_xyz(Path(batch["removed_pcd"]))
    remove = filter_roi(remove_full, args.roi, 0.0)

    stamps, positions, quats = load_odometry(Path(summary["bag_path"]), args.odom_topic)
    current, current_keyframes, cloud_count, saved_keyframes = extract_current_keyframe_roi_points(
        Path(summary["bag_path"]),
        args.cloud_topic,
        stamps,
        positions,
        quats,
        float(summary["bag_start_time"]),
        float(batch["batch_end_time"]),
        args.roi,
        args.roi_margin,
        {120.0, 90.0, 60.0},
        float(summary["keyframe_distance_m"]),
        float(summary["keyframe_angle_rad"]),
        0.10,
        0.20,
    )

    rows = build_cell_stats(prior, current, current_keyframes, remove, 0.5)
    write_cell_csv(out_dir / "roi_cell_stats.csv", rows)

    images = {
        "topdown prior/current/remove": out_dir / "roi_topdown_prior_current_remove.png",
        "height profile": out_dir / "roi_height_profile_yz.png",
        "cell vertical gap": out_dir / "roi_gap_cells.png",
        "metadata histogram": out_dir / "roi_metadata_hist.png",
    }
    save_topdown(images["topdown prior/current/remove"], args.roi, prior, current, remove)
    save_height_scatter(images["height profile"], args.roi, prior, current, remove)
    save_gap_heatmap(images["cell vertical gap"], args.roi, rows, 0.5)
    weight_bins, confirmations = save_metadata_hist(
        images["metadata histogram"],
        Path(batch["remove_metadata"]),
        len(remove),
    )

    triggering_rows = [
        row
        for row in rows
        if row["remove_count"] > 0
        and row["prior_high_minus_current_low"] is not None
        and row["prior_high_minus_current_low"] >= 1.0
        and row["current_count"] >= 12
        and row["current_keyframe_count"] >= 2
    ]
    summary_lines = [
        f"ROI x/y = {args.roi}",
        f"prior ROI points = {len(prior):,}",
        f"003min remove ROI points = {len(remove):,}",
        f"0-3min cloud messages read = {cloud_count:,}; saved keyframes by gate = {saved_keyframes:,}",
        f"current keyframe ROI points after filtering/downsample/alignment = {len(current):,}",
        f"remove cells in ROI = {sum(1 for row in rows if row['remove_count'] > 0):,}",
        f"remove cells with current lower support and >=1m prior-high/current-low gap = {len(triggering_rows):,}",
        f"full-batch valid_weight bins = {weight_bins}",
        f"full-batch confirmation bins = {confirmations}",
    ]
    write_html(out_dir / "index.html", images, summary_lines, rows[:80])

    print(f"wrote report: {out_dir / 'index.html'}")
    for line in summary_lines:
        print(line)


if __name__ == "__main__":
    main()
