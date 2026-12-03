#!/usr/bin/env python3
"""Verify bag keyframe coordinates against a prior map coordinate contract."""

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
        raise argparse.ArgumentTypeError("ROI must be xmin,xmax,ymin,ymax")
    if parts[0] >= parts[1] or parts[2] >= parts[3]:
        raise argparse.ArgumentTypeError("ROI min values must be smaller than max values")
    return parts[0], parts[1], parts[2], parts[3]


def load_json(path: Path) -> dict[str, Any]:
    with path.open("r", encoding="utf-8") as stream:
        return json.load(stream)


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


def matrix_to_quat(rotation: np.ndarray) -> np.ndarray:
    trace = float(np.trace(rotation))
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        return np.array(
            [
                (rotation[2, 1] - rotation[1, 2]) / s,
                (rotation[0, 2] - rotation[2, 0]) / s,
                (rotation[1, 0] - rotation[0, 1]) / s,
                0.25 * s,
            ],
            dtype=np.float64,
        )
    idx = int(np.argmax(np.diag(rotation)))
    if idx == 0:
        s = math.sqrt(1.0 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2]) * 2.0
        q = np.array(
            [
                0.25 * s,
                (rotation[0, 1] + rotation[1, 0]) / s,
                (rotation[0, 2] + rotation[2, 0]) / s,
                (rotation[2, 1] - rotation[1, 2]) / s,
            ],
            dtype=np.float64,
        )
    elif idx == 1:
        s = math.sqrt(1.0 + rotation[1, 1] - rotation[0, 0] - rotation[2, 2]) * 2.0
        q = np.array(
            [
                (rotation[0, 1] + rotation[1, 0]) / s,
                0.25 * s,
                (rotation[1, 2] + rotation[2, 1]) / s,
                (rotation[0, 2] - rotation[2, 0]) / s,
            ],
            dtype=np.float64,
        )
    else:
        s = math.sqrt(1.0 + rotation[2, 2] - rotation[0, 0] - rotation[1, 1]) * 2.0
        q = np.array(
            [
                (rotation[0, 2] + rotation[2, 0]) / s,
                (rotation[1, 2] + rotation[2, 1]) / s,
                0.25 * s,
                (rotation[1, 0] - rotation[0, 1]) / s,
            ],
            dtype=np.float64,
        )
    return q / max(np.linalg.norm(q), 1e-12)


def quat_slerp(q0: np.ndarray, q1: np.ndarray, alpha: float) -> np.ndarray:
    q0 = q0 / max(np.linalg.norm(q0), 1e-12)
    q1 = q1 / max(np.linalg.norm(q1), 1e-12)
    dot = float(np.dot(q0, q1))
    if dot < 0.0:
        q1 = -q1
        dot = -dot
    dot = min(1.0, max(-1.0, dot))
    if dot > 0.9995:
        q = q0 + alpha * (q1 - q0)
        return q / max(np.linalg.norm(q), 1e-12)
    theta_0 = math.acos(dot)
    theta = theta_0 * alpha
    sin_theta = math.sin(theta)
    sin_theta_0 = math.sin(theta_0)
    s0 = math.cos(theta) - dot * sin_theta / sin_theta_0
    s1 = sin_theta / sin_theta_0
    return s0 * q0 + s1 * q1


def quat_angle(q0: np.ndarray, q1: np.ndarray) -> float:
    q0 = q0 / max(np.linalg.norm(q0), 1e-12)
    q1 = q1 / max(np.linalg.norm(q1), 1e-12)
    dot = min(1.0, max(-1.0, abs(float(np.dot(q0, q1)))))
    return 2.0 * math.acos(dot)


def load_odometry(bag_path: Path, odom_topic: str) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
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
            quats.append((pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w))
    order = np.argsort(np.asarray(stamps, dtype=np.float64))
    return (
        np.asarray(stamps, dtype=np.float64)[order],
        np.asarray(positions, dtype=np.float64)[order],
        np.asarray(quats, dtype=np.float64)[order],
    )


def nearest_pose(
    stamp: float,
    stamps: np.ndarray,
    positions: np.ndarray,
    quats: np.ndarray,
    max_time_diff: float,
) -> tuple[np.ndarray, np.ndarray] | None:
    idx = bisect_left(stamps, stamp)
    candidates: list[int] = []
    if idx < len(stamps):
        candidates.append(idx)
    if idx > 0:
        candidates.append(idx - 1)
    if not candidates:
        return None
    best = min(candidates, key=lambda item: abs(float(stamps[item]) - stamp))
    if abs(float(stamps[best]) - stamp) > max_time_diff:
        return None
    return positions[best], quats[best]


def interpolated_pose(
    stamp: float,
    stamps: np.ndarray,
    positions: np.ndarray,
    quats: np.ndarray,
    max_time_diff: float,
) -> tuple[np.ndarray, np.ndarray] | None:
    idx = bisect_left(stamps, stamp)
    if idx == 0:
        return nearest_pose(stamp, stamps, positions, quats, max_time_diff)
    if idx >= len(stamps):
        return nearest_pose(stamp, stamps, positions, quats, max_time_diff)
    before = idx - 1
    after = idx
    best_diff = min(abs(float(stamps[before]) - stamp), abs(float(stamps[after]) - stamp))
    if best_diff > max_time_diff:
        return None
    span = float(stamps[after] - stamps[before])
    alpha = 0.0 if span <= 1e-12 else min(1.0, max(0.0, (stamp - float(stamps[before])) / span))
    position = positions[before] * (1.0 - alpha) + positions[after] * alpha
    quat = quat_slerp(quats[before], quats[after], alpha)
    return position, quat


def compose_pose(
    position: np.ndarray,
    quat: np.ndarray,
    extrinsic_t: np.ndarray,
    extrinsic_q: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    rotation = quat_to_matrix(quat)
    extrinsic_rotation = quat_to_matrix(extrinsic_q)
    composed_rotation = rotation @ extrinsic_rotation
    composed_translation = rotation @ extrinsic_t + position
    return composed_translation, matrix_to_quat(composed_rotation)


def align_to_vdb(points: np.ndarray, origin: np.ndarray, voxel_size: float) -> np.ndarray:
    indices = np.floor((points - origin) / voxel_size + 0.5)
    return origin + indices * voxel_size


def downsample(points: np.ndarray, leaf_size: float) -> np.ndarray:
    if len(points) == 0 or leaf_size <= 0.0:
        return points
    keys = np.floor(points / leaf_size).astype(np.int64)
    _, unique = np.unique(keys, axis=0, return_index=True)
    return points[np.sort(unique)]


PLY_NUMPY_TYPES = {
    "char": "i1", "int8": "i1", "uchar": "u1", "uint8": "u1",
    "short": "<i2", "int16": "<i2", "ushort": "<u2", "uint16": "<u2",
    "int": "<i4", "int32": "<i4", "uint": "<u4", "uint32": "<u4",
    "float": "<f4", "float32": "<f4", "double": "<f8", "float64": "<f8",
}

def ply_header(path: Path) -> tuple[int, np.dtype, int]:
    properties: list[tuple[str, str]] = []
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
                if fields[1] == "list" or fields[1] not in PLY_NUMPY_TYPES:
                    raise RuntimeError(f"unsupported PLY vertex property: {text}")
                properties.append((fields[2], PLY_NUMPY_TYPES[fields[1]]))
            elif text == "end_header":
                break
    if [p[0] for p in properties[:3]] != ["x", "y", "z"]:
        raise RuntimeError(f"PLY must begin with x/y/z properties: {path}")
    return vertex_count, np.dtype(properties, align=False), header_bytes

def build_prior_cell_stats(
    prior_ply: Path,
    grid_resolution: float,
    roi: tuple[float, float, float, float] | None,
    roi_margin: float,
) -> tuple[dict[tuple[int, int], list[float]], np.ndarray]:
    vertex_count, vertex_dtype, header_bytes = ply_header(prior_ply)
    cell_stats: dict[tuple[int, int], list[float]] = {}
    roi_points: list[np.ndarray] = []
    chunk_vertices = 1_000_000
    with prior_ply.open("rb") as stream:
        stream.seek(header_bytes)
        remaining = vertex_count
        while remaining > 0:
            count = min(chunk_vertices, remaining)
            data = np.fromfile(stream, dtype=vertex_dtype, count=count)
            if data.size != count:
                raise RuntimeError(f"truncated PLY: {prior_ply}")
            points = np.column_stack((data["x"], data["y"], data["z"])).astype(np.float64, copy=False)
            cells = np.floor(points[:, :2] / grid_resolution).astype(np.int64)
            for cell, z in zip(cells, points[:, 2]):
                key = (int(cell[0]), int(cell[1]))
                stats = cell_stats.setdefault(key, [0.0, math.inf, -math.inf, 0.0])
                stats[0] += 1.0
                stats[1] = min(stats[1], float(z))
                stats[2] = max(stats[2], float(z))
                stats[3] += float(z)
            if roi is not None:
                x_min, x_max, y_min, y_max = roi
                mask = (
                    (points[:, 0] >= x_min - roi_margin)
                    & (points[:, 0] <= x_max + roi_margin)
                    & (points[:, 1] >= y_min - roi_margin)
                    & (points[:, 1] <= y_max + roi_margin)
                )
                if np.any(mask):
                    roi_points.append(points[mask].copy())
            remaining -= count
    prior_roi = np.vstack(roi_points) if roi_points else np.empty((0, 3), dtype=np.float64)
    return cell_stats, prior_roi


def point_cloud_dtype(msg: Any) -> np.dtype:
    offsets = {field.name: field.offset for field in msg.fields}
    required = {"x", "y", "z", "intensity", "time"}
    if not required.issubset(offsets):
        missing = sorted(required.difference(offsets))
        raise RuntimeError(f"missing PointCloud2 fields: {missing}")
    return np.dtype(
        {
            "names": ["x", "y", "z", "intensity", "time"],
            "formats": ["<f4", "<f4", "<f4", "<f4", "<f4"],
            "offsets": [offsets["x"], offsets["y"], offsets["z"], offsets["intensity"], offsets["time"]],
            "itemsize": msg.point_step,
        }
    )


def compare_points_to_prior(
    points: np.ndarray,
    prior_stats: dict[tuple[int, int], list[float]],
    grid_resolution: float,
) -> dict[str, Any]:
    if len(points) == 0:
        return {"points": 0, "matched": 0}
    deltas_mean: list[float] = []
    deltas_min: list[float] = []
    deltas_max: list[float] = []
    cells = np.floor(points[:, :2] / grid_resolution).astype(np.int64)
    for cell, point in zip(cells, points):
        stats = prior_stats.get((int(cell[0]), int(cell[1])))
        if stats is None:
            continue
        count, z_min, z_max, z_sum = stats
        z_mean = z_sum / max(count, 1.0)
        deltas_mean.append(float(point[2]) - z_mean)
        deltas_min.append(float(point[2]) - z_min)
        deltas_max.append(float(point[2]) - z_max)
    if not deltas_mean:
        return {"points": int(len(points)), "matched": 0}
    arr_mean = np.asarray(deltas_mean)
    arr_min = np.asarray(deltas_min)
    arr_max = np.asarray(deltas_max)
    return {
        "points": int(len(points)),
        "matched": int(len(arr_mean)),
        "matched_ratio": float(len(arr_mean) / len(points)),
        "dz_mean_median": float(np.median(arr_mean)),
        "dz_mean_p05": float(np.percentile(arr_mean, 5)),
        "dz_mean_p95": float(np.percentile(arr_mean, 95)),
        "dz_to_prior_min_median": float(np.median(arr_min)),
        "dz_to_prior_max_median": float(np.median(arr_max)),
        "below_prior_min_0p5m": int(np.count_nonzero(arr_min < -0.5)),
        "above_prior_max_0p5m": int(np.count_nonzero(arr_max > 0.5)),
    }


def extract_keyframe_points(
    bag_path: Path,
    cloud_topic: str,
    stamps: np.ndarray,
    positions: np.ndarray,
    quats: np.ndarray,
    bag_start: float,
    duration: float,
    time_mode: str,
    keyframe_distance: float,
    keyframe_angle: float,
    leaf_size: float,
    origin: np.ndarray,
    voxel_size: float,
    prior_stats: dict[tuple[int, int], list[float]],
    grid_resolution: float,
    roi: tuple[float, float, float, float] | None,
    roi_margin: float,
    extrinsic_t: np.ndarray,
    extrinsic_q: np.ndarray,
) -> tuple[dict[str, Any], np.ndarray, list[dict[str, Any]]]:
    global_points_total = 0
    global_points_matched_sample: list[np.ndarray] = []
    roi_points: list[np.ndarray] = []
    per_keyframe: list[dict[str, Any]] = []
    last_keyframe_position: np.ndarray | None = None
    last_keyframe_quat: np.ndarray | None = None
    keyframe_id = 0
    saved_keyframes = 0
    cloud_messages = 0
    dtype: np.dtype | None = None

    with rosbag.Bag(str(bag_path)) as bag:
        for _, msg, _ in bag.read_messages(topics=[cloud_topic]):
            cloud_stamp = msg.header.stamp.to_sec()
            if cloud_stamp <= 0.0:
                continue
            if cloud_stamp < bag_start:
                continue
            if cloud_stamp > bag_start + duration:
                break
            cloud_messages += 1
            pose_for_gate = nearest_pose(cloud_stamp, stamps, positions, quats, 0.10)
            if pose_for_gate is None:
                continue
            gate_position, gate_quat = compose_pose(pose_for_gate[0], pose_for_gate[1], extrinsic_t, extrinsic_q)
            should_save = last_keyframe_position is None
            if last_keyframe_position is not None and last_keyframe_quat is not None:
                should_save = (
                    np.linalg.norm(gate_position - last_keyframe_position) >= keyframe_distance
                    or quat_angle(last_keyframe_quat, gate_quat) >= keyframe_angle
                )
            if not should_save:
                continue
            if dtype is None:
                dtype = point_cloud_dtype(msg)
            arr = np.ndarray((msg.width * msg.height,), dtype=dtype, buffer=msg.data)
            local = np.column_stack((arr["x"], arr["y"], arr["z"])).astype(np.float64, copy=False)
            finite = np.isfinite(local).all(axis=1)
            range_sq = np.sum(local * local, axis=1)
            intensity = arr["intensity"].astype(np.float64, copy=False)
            mask = (
                finite
                & (range_sq >= 1.0)
                & (range_sq <= 180.0 * 180.0)
                & (intensity != 120.0)
                & (intensity != 90.0)
                & (intensity != 60.0)
            )
            local = local[mask]
            point_times = arr["time"].astype(np.float64, copy=False)[mask]
            if len(local) == 0:
                continue

            world_chunks: list[np.ndarray] = []
            if time_mode == "none":
                pose = interpolated_pose(cloud_stamp, stamps, positions, quats, 0.10)
                if pose is None:
                    continue
                position, quat = compose_pose(pose[0], pose[1], extrinsic_t, extrinsic_q)
                world = local @ quat_to_matrix(quat).T + position
            else:
                if time_mode == "plus":
                    point_stamps = cloud_stamp + point_times
                elif time_mode == "minus":
                    point_stamps = cloud_stamp - point_times
                else:
                    raise ValueError(time_mode)
                millisecond_keys = np.round(point_stamps * 1000.0).astype(np.int64)
                for stamp_key in np.unique(millisecond_keys):
                    idx = millisecond_keys == stamp_key
                    point_stamp = float(stamp_key) / 1000.0
                    pose = interpolated_pose(point_stamp, stamps, positions, quats, 0.10)
                    if pose is None:
                        continue
                    position, quat = compose_pose(pose[0], pose[1], extrinsic_t, extrinsic_q)
                    world_chunks.append(local[idx] @ quat_to_matrix(quat).T + position)
                if not world_chunks:
                    continue
                world = np.vstack(world_chunks)

            world = downsample(world, leaf_size)
            world = align_to_vdb(world, origin, voxel_size)
            saved_keyframes += 1
            global_points_total += len(world)

            if len(world) > 0:
                sample_step = max(1, len(world) // 10_000)
                global_points_matched_sample.append(world[::sample_step])
            if roi is not None:
                x_min, x_max, y_min, y_max = roi
                roi_mask = (
                    (world[:, 0] >= x_min - roi_margin)
                    & (world[:, 0] <= x_max + roi_margin)
                    & (world[:, 1] >= y_min - roi_margin)
                    & (world[:, 1] <= y_max + roi_margin)
                )
                if np.any(roi_mask):
                    roi_points.append(world[roi_mask].copy())

            keyframe_compare = compare_points_to_prior(world, prior_stats, grid_resolution)
            keyframe_compare["keyframe_id"] = keyframe_id
            keyframe_compare["stamp"] = float(cloud_stamp)
            keyframe_compare["elapsed_s"] = float(cloud_stamp - bag_start)
            keyframe_compare["pose_x"] = float(gate_position[0])
            keyframe_compare["pose_y"] = float(gate_position[1])
            keyframe_compare["pose_z"] = float(gate_position[2])
            per_keyframe.append(keyframe_compare)

            last_keyframe_position = gate_position
            last_keyframe_quat = gate_quat
            keyframe_id += 1

    global_sample = np.vstack(global_points_matched_sample) if global_points_matched_sample else np.empty((0, 3))
    roi_all = np.vstack(roi_points) if roi_points else np.empty((0, 3))
    summary = compare_points_to_prior(global_sample, prior_stats, grid_resolution)
    summary["sampled_points"] = summary.pop("points", 0)
    summary["total_keyframe_points"] = int(global_points_total)
    summary["cloud_messages"] = int(cloud_messages)
    summary["saved_keyframes"] = int(saved_keyframes)
    summary["roi_points"] = int(len(roi_all))
    if len(roi_all):
        summary["roi"] = compare_points_to_prior(roi_all, prior_stats, grid_resolution)
    return summary, roi_all, per_keyframe


def write_pcd(path: Path, points: np.ndarray) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    points32 = points.astype("<f4", copy=False)
    with path.open("wb") as stream:
        header = (
            "# .PCD v0.7 - Point Cloud Data file format\n"
            "VERSION 0.7\n"
            "FIELDS x y z\n"
            "SIZE 4 4 4\n"
            "TYPE F F F\n"
            "COUNT 1 1 1\n"
            f"WIDTH {len(points32)}\n"
            "HEIGHT 1\n"
            "VIEWPOINT 0 0 0 1 0 0 0\n"
            f"POINTS {len(points32)}\n"
            "DATA binary\n"
        )
        stream.write(header.encode("ascii"))
        stream.write(points32.tobytes())


def write_csv(path: Path, rows: list[dict[str, Any]]) -> None:
    if not rows:
        path.write_text("", encoding="utf-8")
        return
    fields = sorted({key for row in rows for key in row.keys()})
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for row in rows:
            writer.writerow(row)


def save_figures(
    out_dir: Path,
    prior_roi: np.ndarray,
    roi_by_mode: dict[str, np.ndarray],
    summaries: dict[str, dict[str, Any]],
    prior_stats: dict[tuple[int, int], list[float]],
    grid_resolution: float,
) -> None:
    fig, axis = plt.subplots(figsize=(9, 9))
    if len(prior_roi):
        step = max(1, len(prior_roi) // 250_000)
        axis.scatter(prior_roi[::step, 0], prior_roi[::step, 1], s=0.15, c="0.7", alpha=0.35, linewidths=0, label="prior ROI")
    colors = {"plus": "#d62728", "none": "#1f77b4", "minus": "#2ca02c"}
    for mode, points in roi_by_mode.items():
        if len(points) == 0:
            continue
        step = max(1, len(points) // 180_000)
        axis.scatter(points[::step, 0], points[::step, 1], s=0.35, alpha=0.55, linewidths=0, c=colors[mode], label=f"{mode} ROI")
    axis.set_aspect("equal", adjustable="box")
    axis.set_xlabel("x")
    axis.set_ylabel("y")
    axis.set_title("ROI keyframe points under time handling modes")
    axis.grid(True, alpha=0.25)
    axis.legend(markerscale=10)
    fig.tight_layout()
    fig.savefig(out_dir / "roi_keyframes_topdown_modes.png", dpi=200)
    plt.close(fig)

    fig, axis = plt.subplots(figsize=(10, 5))
    if len(prior_roi):
        axis.hist(prior_roi[:, 2], bins=120, histtype="step", linewidth=1.4, label="prior ROI", color="0.35")
    for mode, points in roi_by_mode.items():
        if len(points):
            axis.hist(points[:, 2], bins=120, histtype="step", linewidth=1.4, label=f"{mode} keyframes", color=colors[mode])
    axis.set_xlabel("z")
    axis.set_ylabel("points")
    axis.set_title("ROI z distribution: prior vs keyframe coordinates")
    axis.grid(True, axis="y", alpha=0.25)
    axis.legend()
    fig.tight_layout()
    fig.savefig(out_dir / "roi_z_hist_modes.png", dpi=180)
    plt.close(fig)

    labels = list(summaries.keys())
    values = [
        summaries[label].get("roi", {}).get("dz_mean_median", math.nan)
        for label in labels
    ]
    low_outliers = [
        summaries[label].get("roi", {}).get("below_prior_min_0p5m", 0)
        for label in labels
    ]
    fig, axes = plt.subplots(1, 2, figsize=(10, 4))
    axes[0].bar(labels, values, color=[colors[label] for label in labels])
    axes[0].set_title("ROI median z - prior-cell mean")
    axes[0].set_ylabel("m")
    axes[0].grid(True, axis="y", alpha=0.25)
    axes[1].bar(labels, low_outliers, color=[colors[label] for label in labels])
    axes[1].set_title("ROI points below prior cell min by >0.5m")
    axes[1].grid(True, axis="y", alpha=0.25)
    fig.tight_layout()
    fig.savefig(out_dir / "roi_alignment_metrics_modes.png", dpi=180)
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run_dir", required=True, type=Path)
    parser.add_argument("--output_dir", type=Path)
    parser.add_argument("--roi", type=parse_roi)
    parser.add_argument("--duration", type=float, default=180.0)
    parser.add_argument("--grid_resolution", type=float, default=0.5)
    parser.add_argument("--roi_margin", type=float, default=1.0)
    parser.add_argument("--cloud_topic", default="/carla/loader_sensor_mount/lidar")
    parser.add_argument("--odom_topic", default="/carla/loader_sensor_mount/odometry")
    args = parser.parse_args()

    run_dir = args.run_dir.resolve()
    summary = load_json(run_dir / "summary.json")
    detail_summary = summary
    if "sensor_extrinsic_translation" not in detail_summary:
        batches = summary.get("batches", [])
        if batches:
            detail_summary = load_json(Path(batches[0]["summary_json"]))
    out_dir = (args.output_dir or (run_dir / "debug_visualization" / "keyframe_alignment_check")).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    origin = np.array(
        [
            summary["target_metadata_path"] and 0.025,
            0.025,
            0.025,
        ],
        dtype=np.float64,
    )
    target = load_json(Path(summary["target_metadata_path"]))
    coordinate = target["coordinate"]
    origin = np.array(
        [coordinate["origin_x"], coordinate["origin_y"], coordinate["origin_z"]],
        dtype=np.float64,
    )
    voxel_size = float(target["voxel_size"])

    extrinsic_t = np.array(
        [
            detail_summary["sensor_extrinsic_translation"]["x"],
            detail_summary["sensor_extrinsic_translation"]["y"],
            detail_summary["sensor_extrinsic_translation"]["z"],
        ],
        dtype=np.float64,
    )
    extrinsic_rotation = np.array(
        detail_summary["sensor_extrinsic_rotation_row_major"],
        dtype=np.float64,
    ).reshape((3, 3))
    extrinsic_q = matrix_to_quat(extrinsic_rotation)

    prior_stats, prior_roi = build_prior_cell_stats(
        Path(summary["prior_ply"]),
        args.grid_resolution,
        args.roi,
        args.roi_margin,
    )
    stamps, positions, quats = load_odometry(Path(summary["bag_path"]), args.odom_topic)

    summaries: dict[str, dict[str, Any]] = {}
    roi_by_mode: dict[str, np.ndarray] = {}
    per_keyframe_all: list[dict[str, Any]] = []
    for mode in ("plus", "none", "minus"):
        mode_summary, roi_points, per_keyframe = extract_keyframe_points(
            Path(summary["bag_path"]),
            args.cloud_topic,
            stamps,
            positions,
            quats,
            float(summary["bag_start_time"]),
            args.duration,
            mode,
            float(summary["keyframe_distance_m"]),
            float(summary["keyframe_angle_rad"]),
            0.20,
            origin,
            voxel_size,
            prior_stats,
            args.grid_resolution,
            args.roi,
            args.roi_margin,
            extrinsic_t,
            extrinsic_q,
        )
        summaries[mode] = mode_summary
        roi_by_mode[mode] = roi_points
        write_pcd(out_dir / f"current_keyframes_roi_{mode}.pcd", roi_points)
        for row in per_keyframe:
            row = dict(row)
            row["time_mode"] = mode
            per_keyframe_all.append(row)

    if len(prior_roi):
        write_pcd(out_dir / "prior_roi.pcd", prior_roi)
    write_csv(out_dir / "per_keyframe_alignment.csv", per_keyframe_all)
    save_figures(out_dir, prior_roi, roi_by_mode, summaries, prior_stats, args.grid_resolution)

    output_summary = {
        "run_dir": str(run_dir),
        "prior_ply": summary["prior_ply"],
        "bag_path": summary["bag_path"],
        "duration_s": args.duration,
        "roi": args.roi,
        "grid_resolution": args.grid_resolution,
        "voxel_origin": origin.tolist(),
        "voxel_size": voxel_size,
        "modes": summaries,
        "outputs": {
            "prior_roi_pcd": str(out_dir / "prior_roi.pcd"),
            "current_keyframes_roi_plus_pcd": str(out_dir / "current_keyframes_roi_plus.pcd"),
            "current_keyframes_roi_none_pcd": str(out_dir / "current_keyframes_roi_none.pcd"),
            "current_keyframes_roi_minus_pcd": str(out_dir / "current_keyframes_roi_minus.pcd"),
            "per_keyframe_alignment_csv": str(out_dir / "per_keyframe_alignment.csv"),
        },
    }
    (out_dir / "summary.json").write_text(json.dumps(output_summary, indent=2), encoding="utf-8")
    print(json.dumps(output_summary, indent=2))


if __name__ == "__main__":
    main()
