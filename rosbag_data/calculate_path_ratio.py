#!/usr/bin/env python3
"""
Calculate planned and actual navigation path lengths from a ROS 2 bag.

Topics:
  /plan             nav_msgs/msg/Path
  /diff_cont/odom   nav_msgs/msg/Odometry

Default path-ratio definition:
  path_length_ratio = actual_odom_path_length / initial_planned_path_length

The first valid /plan message is used as the initial global plan. Repeated
identical plan messages are counted as duplicates. If the planner publishes
a different path later (e.g. after replanning), the script reports that
there were multiple distinct plans but does not silently replace the
initial plan.

Run in a sourced ROS 2 Humble environment:
  source /opt/ros/humble/setup.bash
  python3 calculate_path_ratio.py /path/to/rosbag_directory

Typical bag directory contains metadata.yaml and one or more .db3 files.
"""

import argparse
import math
import os
import sys
from typing import List, Tuple

try:
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
except ImportError as exc:
    print("ERROR: ROS 2 Python bag dependencies could not be imported.")
    print("Run: source /opt/ros/humble/setup.bash")
    print("Check that rosbag2_py, rclpy, and message packages are installed.")
    print(f"Import error: {exc}")
    sys.exit(2)


def stamp_to_seconds(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def distance_2d(a: Tuple[float, float], b: Tuple[float, float]) -> float:
    return math.hypot(b[0] - a[0], b[1] - a[1])


def path_length(points: List[Tuple[float, float]]) -> float:
    """Sum Euclidean distances between consecutive points."""
    if len(points) < 2:
        return 0.0
    return sum(distance_2d(points[i - 1], points[i])
               for i in range(1, len(points)))


def extract_plan_points(msg):
    points = []
    for pose_stamped in msg.poses:
        p = pose_stamped.pose.position
        x, y = float(p.x), float(p.y)
        if math.isfinite(x) and math.isfinite(y):
            points.append((x, y))
    return points


def plan_signature(points, precision=3):
    """Rounded signature used only to identify repeated plan messages."""
    return tuple((round(x, precision), round(y, precision)) for x, y in points)


def read_bag(args):
    storage_options = rosbag2_py.StorageOptions(
        uri=os.path.abspath(args.bag),
        storage_id=args.storage_id
    )
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format='cdr',
        output_serialization_format='cdr'
    )

    reader = rosbag2_py.SequentialReader()
    reader.open(storage_options, converter_options)

    topic_types = {t.name: t.type for t in reader.get_all_topics_and_types()}

    required = {
        args.plan_topic: 'nav_msgs/msg/Path',
        args.odom_topic: 'nav_msgs/msg/Odometry',
    }

    for topic, expected_type in required.items():
        actual_type = topic_types.get(topic)
        if actual_type is None:
            raise RuntimeError(
                f"Required topic '{topic}' is missing from the bag. "
                f"Available topics: {', '.join(sorted(topic_types))}"
            )
        if actual_type != expected_type:
            raise RuntimeError(
                f"Topic '{topic}' has type '{actual_type}', expected "
                f"'{expected_type}'."
            )

    message_classes = {
        args.plan_topic: get_message('nav_msgs/msg/Path'),
        args.odom_topic: get_message('nav_msgs/msg/Odometry'),
    }

    plans = []
    odom_samples = []
    plan_topic_count = 0
    odom_topic_count = 0

    while reader.has_next():
        topic, serialized_data, bag_timestamp = reader.read_next()

        if topic not in message_classes:
            continue

        msg = deserialize_message(serialized_data, message_classes[topic])

        if topic == args.plan_topic:
            plan_topic_count += 1
            points = extract_plan_points(msg)
            if len(points) >= 2:
                # Prefer the Path header timestamp; fall back to bag timestamp.
                stamp = stamp_to_seconds(msg.header.stamp)
                if stamp == 0.0:
                    stamp = float(bag_timestamp) * 1e-9
                plans.append((stamp, points))

        elif topic == args.odom_topic:
            odom_topic_count += 1
            p = msg.pose.pose.position
            x, y = float(p.x), float(p.y)
            if math.isfinite(x) and math.isfinite(y):
                # Prefer the odometry header timestamp; fall back to bag time.
                stamp = stamp_to_seconds(msg.header.stamp)
                if stamp == 0.0:
                    stamp = float(bag_timestamp) * 1e-9
                odom_samples.append((stamp, x, y))

    return plans, odom_samples, plan_topic_count, odom_topic_count


def select_initial_plan(plans):
    """Select the earliest valid plan and count unique plan geometries."""
    if not plans:
        raise RuntimeError("No valid /plan messages containing at least 2 poses.")

    plans.sort(key=lambda item: item[0])

    unique = {}
    for stamp, points in plans:
        sig = plan_signature(points)
        if sig not in unique:
            unique[sig] = (stamp, points)

    first_stamp, first_points = plans[0]
    return first_stamp, first_points, len(unique), len(plans)


def calculate_odom_length(samples, min_step):
    if len(samples) < 2:
        raise RuntimeError("Not enough /diff_cont/odom samples to calculate path length.")

    # Sort by message timestamp and remove duplicate timestamps.
    samples.sort(key=lambda item: item[0])
    ordered = []
    last_stamp = None
    for sample in samples:
        stamp = sample[0]
        if last_stamp is None or stamp > last_stamp:
            ordered.append(sample)
            last_stamp = stamp

    if len(ordered) < 2:
        raise RuntimeError("Fewer than two unique odometry timestamps were recorded.")

    total = 0.0
    accepted_segments = 0
    ignored_segments = 0
    cumulative_points = [(ordered[0][1], ordered[0][2])]

    for previous, current in zip(ordered[:-1], ordered[1:]):
        p0 = (previous[1], previous[2])
        p1 = (current[1], current[2])
        step = distance_2d(p0, p1)

        # Ignore tiny frame-to-frame changes, usually numerical/encoder noise.
        if step < min_step:
            ignored_segments += 1
            continue

        total += step
        accepted_segments += 1
        cumulative_points.append(p1)

    duration = ordered[-1][0] - ordered[0][0]
    return total, len(ordered), accepted_segments, ignored_segments, duration


def main():
    parser = argparse.ArgumentParser(
        description="Calculate planned/actual path length and path length ratio from a ROS 2 bag."
    )
    parser.add_argument("bag", help="Path to the rosbag2 directory (the directory containing metadata.yaml).")
    parser.add_argument("--plan-topic", default="/plan")
    parser.add_argument("--odom-topic", default="/diff_cont/odom")
    parser.add_argument("--storage-id", default="sqlite3",
                        help="rosbag2 storage plugin (default: sqlite3).")
    parser.add_argument("--min-step", type=float, default=0.001,
                        help="Ignore odometry segments shorter than this distance in metres (default: 0.001 m).")
    parser.add_argument("--plan-selection", choices=["first", "last", "longest"],
                        default="first",
                        help="Which distinct plan to use: first initial plan (default), last, or longest.")
    args = parser.parse_args()

    if args.min_step < 0:
        parser.error("--min-step must be non-negative.")
    if not os.path.isdir(args.bag):
        parser.error(f"Bag directory does not exist: {args.bag}")
    if not os.path.isfile(os.path.join(args.bag, "metadata.yaml")):
        parser.error(
            f"No metadata.yaml found in '{args.bag}'. "
            "Pass the rosbag2 directory, not the .db3 file."
        )

    try:
        plans, odom_samples, plan_count, odom_count = read_bag(args)
        if not plans:
            raise RuntimeError("No valid /plan messages were recorded.")

        plans.sort(key=lambda item: item[0])
        unique = {}
        for stamp, points in plans:
            sig = plan_signature(points)
            if sig not in unique:
                unique[sig] = (stamp, points)
        distinct_plans = list(unique.values())

        if args.plan_selection == "first":
            selected_stamp, selected_points = plans[0]
        elif args.plan_selection == "last":
            selected_stamp, selected_points = plans[-1]
        else:
            selected_stamp, selected_points = max(
                distinct_plans, key=lambda item: path_length(item[1])
            )

        planned_length = path_length(selected_points)
        actual_length, odom_used, accepted, ignored, odom_duration = (
            calculate_odom_length(odom_samples, args.min_step)
        )

        if planned_length <= 0.0:
            raise RuntimeError("Selected planned path has zero length.")

        ratio = actual_length / planned_length
        excess_percent = (ratio - 1.0) * 100.0

        print("\n========== NAVIGATION PATH METRICS ==========")
        print(f"Bag directory:                 {os.path.abspath(args.bag)}")
        print(f"Plan topic:                    {args.plan_topic}")
        print(f"Odometry topic:                {args.odom_topic}")
        print(f"Plan messages recorded:        {plan_count}")
        print(f"Valid plan messages:           {len(plans)}")
        print(f"Distinct plan geometries:      {len(distinct_plans)}")
        print(f"Selected plan:                 {args.plan_selection}")
        print(f"Selected plan pose count:      {len(selected_points)}")
        print(f"Selected plan timestamp:       {selected_stamp:.3f} s")
        print("---------------------------------------------")
        print(f"Planned path length:           {planned_length:.4f} m")
        print(f"Odometry messages recorded:    {odom_count}")
        print(f"Unique odometry samples used:  {odom_used}")
        print(f"Accepted odometry segments:    {accepted}")
        print(f"Ignored tiny segments:         {ignored}")
        print(f"Odometry recording span:       {odom_duration:.3f} s")
        print(f"Actual odometry path length:   {actual_length:.4f} m")
        print("---------------------------------------------")
        print(f"Path length ratio:             {ratio:.4f}")
        print(f"Path length excess:            {excess_percent:.2f} %")
        print("=============================================\n")

        print("Interpretation:")
        print("  Ratio = actual odometry path length / planned path length.")
        if ratio > 1.0:
            print(f"  Actual travel was {excess_percent:.2f}% longer than the selected plan.")
        elif ratio < 1.0:
            print(f"  Actual travel was {(1.0 - ratio) * 100.0:.2f}% shorter than the selected plan.")
        else:
            print("  Actual and planned path lengths are equal.")

        if len(distinct_plans) > 1:
            print("\nWARNING: Multiple distinct global plans were recorded.")
            print("The selected plan may not represent later replanning.")
            print("For a trial with replanning, inspect the plan sequence and")
            print("consider reporting the initial plan and replanned paths separately.")

        print("\nImportant:")
        print("- Path length is calculated from 2D x-y positions; z is ignored.")
        print("- Rigidly different map/odom frames do not change path length.")
        print("- The odometry length includes all recorded motion in this bag.")
        print("  Record only the trial, or trim unrelated robot movement.")
        print("- A nonzero --min-step suppresses tiny odometry increments/noise.")
        print("- This ratio is a descriptive metric, not a direct measure of tracking error.")

    except Exception as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
