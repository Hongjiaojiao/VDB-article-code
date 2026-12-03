#!/usr/bin/env python3

from __future__ import annotations

import argparse
import struct
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable


@dataclass
class FragmentRecord:
    center: tuple[float, float, float]
    half_extent: tuple[float, float, float]
    face_indices: list[int]


@dataclass
class FragFile:
    version: int
    records: list[FragmentRecord]


def read_ply_header(fp) -> tuple[int, int]:
    vertex_count = 0
    face_count = 0
    while True:
        line = fp.readline()
        if not line:
            raise RuntimeError("unexpected EOF while reading PLY header")
        text = line.decode("latin1").strip()
        if text.startswith("element vertex "):
            vertex_count = int(text.split()[-1])
        elif text.startswith("element face "):
            face_count = int(text.split()[-1])
        elif text == "end_header":
            break
    return vertex_count, face_count


def load_frag(path: Path) -> FragFile:
    data = path.read_bytes()
    if len(data) < 8:
        raise RuntimeError(f"{path} is too small to be a Terra .frag file")

    version, fragment_count = struct.unpack("<2I", data[:8])
    cursor = 8

    bbox_values = struct.unpack("<" + "f" * (fragment_count * 6), data[cursor:cursor + fragment_count * 24]) if fragment_count else ()
    cursor += fragment_count * 24

    tail = struct.unpack("<" + "I" * ((len(data) - cursor) // 4), data[cursor:]) if cursor < len(data) else ()
    ids = list(tail[:fragment_count])
    counts = list(tail[fragment_count:fragment_count * 2])
    total_face_refs = tail[fragment_count * 2] if fragment_count else 0
    pool = list(tail[fragment_count * 2 + 1:])

    if ids and ids != list(range(2, fragment_count + 2)):
        raise RuntimeError(f"{path}: unexpected fragment id table {ids[:8]}")
    if sum(counts) != total_face_refs or total_face_refs != len(pool):
        raise RuntimeError(
            f"{path}: malformed tail, sum(counts)={sum(counts)} total={total_face_refs} pool={len(pool)}"
        )

    records: list[FragmentRecord] = []
    offset = 0
    for index, face_ref_count in enumerate(counts):
        box = bbox_values[index * 6:(index + 1) * 6]
        records.append(
            FragmentRecord(
                center=(box[0], box[1], box[2]),
                half_extent=(box[3], box[4], box[5]),
                face_indices=pool[offset:offset + face_ref_count],
            )
        )
        offset += face_ref_count

    return FragFile(version=version, records=records)


def load_ply_geometry(path: Path) -> tuple[list[tuple[float, float, float]], list[tuple[int, ...]]]:
    with path.open("rb") as fp:
        vertex_count, face_count = read_ply_header(fp)
        vertices = [struct.unpack("<3f", fp.read(12)) for _ in range(vertex_count)]
        faces: list[tuple[int, ...]] = []
        for _ in range(face_count):
            degree = struct.unpack("<B", fp.read(1))[0]
            indices = struct.unpack("<" + "I" * degree, fp.read(4 * degree))
            texcoord_count = struct.unpack("<B", fp.read(1))[0]
            fp.read(texcoord_count * 4)
            fp.read(4)  # texnumber
            faces.append(indices)
    return vertices, faces


def compute_fragment_bbox(record: FragmentRecord, vertices, faces) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    points = []
    for face_index in record.face_indices:
        for vertex_index in faces[face_index]:
            points.append(vertices[vertex_index])
    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    zs = [p[2] for p in points]
    center = ((min(xs) + max(xs)) * 0.5, (min(ys) + max(ys)) * 0.5, (min(zs) + max(zs)) * 0.5)
    half = ((max(xs) - min(xs)) * 0.5, (max(ys) - min(ys)) * 0.5, (max(zs) - min(zs)) * 0.5)
    return center, half


def format_vec3(vec: Iterable[float]) -> str:
    return "(" + ", ".join(f"{value:.4f}" for value in vec) + ")"


def main() -> int:
    parser = argparse.ArgumentParser(description="Inspect DJI Terra Block.frag files")
    parser.add_argument("frag", type=Path, help="Path to Block?.frag")
    parser.add_argument("--ply", type=Path, help="Matching Block?.ply for validation")
    parser.add_argument("--limit", type=int, default=8, help="How many fragment records to print")
    args = parser.parse_args()

    frag = load_frag(args.frag)
    print(f"file: {args.frag}")
    print(f"version: {frag.version}")
    print(f"fragment_count: {len(frag.records)}")
    print(f"face_ref_total: {sum(len(record.face_indices) for record in frag.records)}")

    vertices = faces = None
    if args.ply:
        vertices, faces = load_ply_geometry(args.ply)
        print(f"ply_face_count: {len(faces)}")

    for index, record in enumerate(frag.records[:args.limit]):
        print(
            f"[{index}] center={format_vec3(record.center)} "
            f"half_extent={format_vec3(record.half_extent)} "
            f"face_refs={len(record.face_indices)} "
            f"face_range=({min(record.face_indices) if record.face_indices else '-'}, "
            f"{max(record.face_indices) if record.face_indices else '-'})"
        )
        if vertices is not None and faces is not None and record.face_indices:
            center, half = compute_fragment_bbox(record, vertices, faces)
            print(f"     ply_bbox_center={format_vec3(center)} ply_bbox_half={format_vec3(half)}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
