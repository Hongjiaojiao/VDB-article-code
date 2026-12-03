#!/usr/bin/env python3
"""Check CARLA sensor-mount actor pose and local-axis contract before recording."""

import argparse
import math
import sys


def dot(a, b):
    return a.x * b.x + a.y * b.y + a.z * b.z


def norm(v):
    return math.sqrt(max(dot(v, v), 0.0))


def axis_angle_deg(a, b):
    denom = norm(a) * norm(b)
    if denom <= 0.0:
        return float("inf")
    value = max(-1.0, min(1.0, dot(a, b) / denom))
    return math.degrees(math.acos(value))


def find_actor(world, role_name):
    matches = []
    for actor in world.get_actors():
        try:
            role = actor.attributes.get("role_name", "")
        except RuntimeError:
            role = ""
        if role == role_name:
            matches.append(actor)
    return matches


def describe_actor(actor):
    transform = actor.get_transform()
    loc = transform.location
    rot = transform.rotation
    forward = transform.get_forward_vector()
    right = transform.get_right_vector()
    up = transform.get_up_vector()
    print(
        f"{actor.id} {actor.type_id} role={actor.attributes.get('role_name', '')} "
        f"loc=({loc.x:.6f},{loc.y:.6f},{loc.z:.6f}) "
        f"rot_rpy=({rot.roll:.6f},{rot.pitch:.6f},{rot.yaw:.6f})"
    )
    print(f"  forward=({forward.x:.6f},{forward.y:.6f},{forward.z:.6f})")
    print(f"  right=({right.x:.6f},{right.y:.6f},{right.z:.6f})")
    print(f"  up=({up.x:.6f},{up.y:.6f},{up.z:.6f})")
    return transform


def parse_args(argv):
    parser = argparse.ArgumentParser(
        description="Validate that a CARLA sensor-mount actor uses the expected parent frame."
    )
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--timeout", type=float, default=5.0)
    parser.add_argument("--target-role", default="loader_sensor_mount")
    parser.add_argument("--reference-role", default="sensor_mount")
    parser.add_argument("--max-axis-angle-deg", type=float, default=1.0)
    parser.add_argument("--allow-missing-reference", action="store_true")
    return parser.parse_args(argv)


def main(argv):
    args = parse_args(argv)
    try:
        import carla
    except ImportError as exc:
        print(f"failed to import carla Python API: {exc}", file=sys.stderr)
        return 2

    client = carla.Client(args.host, args.port)
    client.set_timeout(args.timeout)
    world = client.get_world()

    target_matches = find_actor(world, args.target_role)
    if len(target_matches) != 1:
        print(
            f"expected exactly one target actor role={args.target_role}, found {len(target_matches)}",
            file=sys.stderr,
        )
        return 1

    print("target:")
    target_tf = describe_actor(target_matches[0])

    reference_matches = find_actor(world, args.reference_role)
    if len(reference_matches) != 1:
        message = f"expected exactly one reference actor role={args.reference_role}, found {len(reference_matches)}"
        if args.allow_missing_reference:
            print(message)
            return 0
        print(message, file=sys.stderr)
        return 1

    print("reference:")
    reference_tf = describe_actor(reference_matches[0])

    checks = [
        ("forward", target_tf.get_forward_vector(), reference_tf.get_forward_vector()),
        ("right", target_tf.get_right_vector(), reference_tf.get_right_vector()),
        ("up", target_tf.get_up_vector(), reference_tf.get_up_vector()),
    ]
    failed = False
    for name, target_axis, reference_axis in checks:
        angle = axis_angle_deg(target_axis, reference_axis)
        print(f"axis_delta_deg.{name}={angle:.6f}")
        if angle > args.max_axis_angle_deg:
            failed = True

    if failed:
        print(
            f"axis contract mismatch: max allowed {args.max_axis_angle_deg:.3f} deg",
            file=sys.stderr,
        )
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
