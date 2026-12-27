#!/usr/bin/env python3
"""
Calculate final Nav2 pose error from a ROS 2 bag.

Default input:
  /amcl_pose : geometry_msgs/msg/PoseWithCovarianceStamped

Goal source:
  1. Explicit --goal-x, --goal-y, --goal-yaw arguments (recommended), OR
  2. --goal-topic, if a recorded geometry_msgs/msg/PoseStamped goal topic exists.

All goal and AMCL positions must be expressed in the same frame (normally map).
The script uses the standard signed-coordinate Euclidean distance:
  position_error = hypot(goal_x - final_x, goal_y - final_y)

Yaw error is the shortest wrapped angular difference in [-pi, pi].

Run:
  source /opt/ros/humble/setup.bash
  python3 final_pose_error.py BAG_DIR --goal-x 4.99787 --goal-y -2.99157 --goal-yaw 0.0406345

If /goal_pose was recorded:
  python3 final_pose_error.py BAG_DIR --goal-topic /goal_pose

Optional:
  --pose-topic /amcl_pose
  --position-tolerance 0.25
  --yaw-tolerance 0.25
  --last-seconds 10
"""

import argparse
import math
import os
import sys

try:
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
except ImportError as exc:
    print("ERROR: ROS 2 Python bag dependencies could not be imported.")
    print("Run: source /opt/ros/humble/setup.bash")
    print(f"Import error: {exc}")
    sys.exit(2)


def stamp_seconds(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def yaw_from_quaternion(q):
    # General planar yaw extraction from a quaternion.
    sin_yaw = 2.0 * (q.w * q.z + q.x * q.y)
    cos_yaw = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(sin_yaw, cos_yaw)


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def pose_components(pose):
    p = pose.position
    q = pose.orientation
    values = (float(p.x), float(p.y), yaw_from_quaternion(q))
    if not all(math.isfinite(v) for v in values):
        raise ValueError("Pose contains a non-finite position or orientation value.")
    return values


def open_reader(bag_dir, storage_id):
    reader = rosbag2_py.SequentialReader()
    storage_options = rosbag2_py.StorageOptions(
        uri=os.path.abspath(bag_dir), storage_id=storage_id
    )
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format="cdr",
        output_serialization_format="cdr"
    )
    reader.open(storage_options, converter_options)
    return reader


def main():
    parser = argparse.ArgumentParser(
        description="Calculate final position and orientation error from a ROS 2 bag."
    )
    parser.add_argument("bag", help="Rosbag2 directory containing metadata.yaml")
    parser.add_argument("--pose-topic", default="/amcl_pose",
                        help="Final robot pose topic (default: /amcl_pose)")
    parser.add_argument("--goal-topic", default=None,
                        help="Optional recorded PoseStamped goal topic, e.g. /goal_pose")
    parser.add_argument("--goal-x", type=float)
    parser.add_argument("--goal-y", type=float)
    parser.add_argument("--goal-yaw", type=float,
                        help="Goal yaw in radians")
    parser.add_argument("--position-tolerance", type=float, default=0.25,
                        help="Position tolerance in metres (default: 0.25)")
    parser.add_argument("--yaw-tolerance", type=float, default=0.25,
                        help="Yaw tolerance in radians (default: 0.25)")
    parser.add_argument("--last-seconds", type=float, default=None,
                        help="Use the latest pose within this many seconds of the last pose message.")
    parser.add_argument("--storage-id", default="sqlite3")
    args = parser.parse_args()

    goal_args = (args.goal_x, args.goal_y, args.goal_yaw)
    explicit_goal = all(v is not None for v in goal_args)
    partial_goal = any(v is not None for v in goal_args)

    if partial_goal and not explicit_goal:
        parser.error("Provide all three arguments: --goal-x, --goal-y, and --goal-yaw.")
    if not explicit_goal and not args.goal_topic:
        parser.error("Provide a goal using --goal-x/--goal-y/--goal-yaw or --goal-topic.")
    if args.position_tolerance < 0 or args.yaw_tolerance < 0:
        parser.error("Tolerances must be non-negative.")
    if args.last_seconds is not None and args.last_seconds <= 0:
        parser.error("--last-seconds must be greater than zero.")
    if not os.path.isdir(args.bag):
        parser.error(f"Bag directory does not exist: {args.bag}")
    if not os.path.isfile(os.path.join(args.bag, "metadata.yaml")):
        parser.error("Pass the rosbag2 directory containing metadata.yaml, not a .db3 file.")

    try:
        reader = open_reader(args.bag, args.storage_id)
        topic_types = {t.name: t.type for t in reader.get_all_topics_and_types()}

        if args.pose_topic not in topic_types:
            raise RuntimeError(
                f"Pose topic '{args.pose_topic}' is not in the bag. "
                f"Available topics: {', '.join(sorted(topic_types))}"
            )

        pose_type = topic_types[args.pose_topic]
        if pose_type != "geometry_msgs/msg/PoseWithCovarianceStamped":
            raise RuntimeError(
                f"'{args.pose_topic}' has type '{pose_type}', expected "
                "geometry_msgs/msg/PoseWithCovarianceStamped."
            )
        PoseMsg = get_message(pose_type)

        GoalMsg = None
        if args.goal_topic:
            if args.goal_topic not in topic_types:
                raise RuntimeError(
                    f"Goal topic '{args.goal_topic}' is not in the bag. "
                    f"Available topics: {', '.join(sorted(topic_types))}"
                )
            goal_type = topic_types[args.goal_topic]
            if goal_type != "geometry_msgs/msg/PoseStamped":
                raise RuntimeError(
                    f"Goal topic '{args.goal_topic}' has type '{goal_type}', "
                    "expected geometry_msgs/msg/PoseStamped."
                )
            GoalMsg = get_message(goal_type)

        pose_samples = []
        recorded_goals = []

        while reader.has_next():
            topic, data, bag_timestamp = reader.read_next()
            bag_time = float(bag_timestamp) * 1e-9

            if topic == args.pose_topic:
                msg = deserialize_message(data, PoseMsg)
                stamp = stamp_seconds(msg.header.stamp)
                if stamp == 0.0:
                    stamp = bag_time
                try:
                    x, y, yaw = pose_components(msg.pose.pose)
                    pose_samples.append({
                        "stamp": stamp,
                        "bag_time": bag_time,
                        "frame": msg.header.frame_id,
                        "x": x, "y": y, "yaw": yaw,
                        "covariance": msg.pose.covariance
                    })
                except ValueError:
                    continue

            elif args.goal_topic and topic == args.goal_topic:
                msg = deserialize_message(data, GoalMsg)
                stamp = stamp_seconds(msg.header.stamp)
                if stamp == 0.0:
                    stamp = bag_time
                try:
                    x, y, yaw = pose_components(msg.pose)
                    recorded_goals.append({
                        "stamp": stamp,
                        "frame": msg.header.frame_id,
                        "x": x, "y": y, "yaw": yaw
                    })
                except ValueError:
                    continue

        if not pose_samples:
            raise RuntimeError(f"No valid pose messages found on {args.pose_topic}.")

        pose_samples.sort(key=lambda s: s["stamp"])
        final_pose = pose_samples[-1]

        if args.last_seconds is not None:
            cutoff = final_pose["stamp"] - args.last_seconds
            candidates = [s for s in pose_samples if s["stamp"] >= cutoff]
            # Select latest valid sample in the requested final time window.
            final_pose = candidates[-1]

        if explicit_goal:
            goal = {
                "x": args.goal_x,
                "y": args.goal_y,
                "yaw": wrap_angle(args.goal_yaw),
                "frame": final_pose["frame"]
            }
        else:
            if not recorded_goals:
                raise RuntimeError(f"No valid goal messages found on {args.goal_topic}.")
            # Use the most recently recorded goal. This assumes the bag contains
            # one trial/one navigation goal.
            goal = recorded_goals[-1]

        if goal["frame"] and final_pose["frame"] and goal["frame"] != final_pose["frame"]:
            raise RuntimeError(
                f"Frame mismatch: goal frame='{goal['frame']}', "
                f"final pose frame='{final_pose['frame']}'. "
                "Transform one pose so both are in the same frame before comparing."
            )

        dx = goal["x"] - final_pose["x"]
        dy = goal["y"] - final_pose["y"]
        position_error = math.hypot(dx, dy)
        yaw_error = abs(wrap_angle(goal["yaw"] - final_pose["yaw"]))

        # For PoseWithCovarianceStamped, x/y/yaw diagonal entries are [0], [7], [35].
        cov = final_pose["covariance"]
        sigma_x = math.sqrt(max(0.0, float(cov[0]))) if len(cov) > 0 else float("nan")
        sigma_y = math.sqrt(max(0.0, float(cov[7]))) if len(cov) > 7 else float("nan")
        sigma_yaw = math.sqrt(max(0.0, float(cov[35]))) if len(cov) > 35 else float("nan")

        pos_pass = position_error <= args.position_tolerance
        yaw_pass = yaw_error <= args.yaw_tolerance

        print("\n========== FINAL POSE ERROR ==========")
        print(f"Bag:                         {os.path.abspath(args.bag)}")
        print(f"Pose topic:                  {args.pose_topic}")
        print(f"Pose messages read:          {len(pose_samples)}")
        print(f"Pose frame:                  {final_pose['frame'] or 'not specified'}")
        print(f"Final pose timestamp:        {final_pose['stamp']:.3f} s")
        print("--------------------------------------")
        print("FINAL AMCL POSE")
        print(f"  X:                          {final_pose['x']:.6f} m")
        print(f"  Y:                          {final_pose['y']:.6f} m")
        print(f"  Yaw:                        {final_pose['yaw']:.6f} rad "
              f"({math.degrees(final_pose['yaw']):.3f} deg)")
        print("--------------------------------------")
        print("GOAL POSE")
        print(f"  X:                          {goal['x']:.6f} m")
        print(f"  Y:                          {goal['y']:.6f} m")
        print(f"  Yaw:                        {goal['yaw']:.6f} rad "
              f"({math.degrees(goal['yaw']):.3f} deg)")
        print("--------------------------------------")
        print("ERRORS")
        print(f"  X coordinate error (abs):   {abs(dx):.6f} m")
        print(f"  Y coordinate error (abs):   {abs(dy):.6f} m")
        print(f"  Euclidean position error:   {position_error:.6f} m")
        print(f"  Orientation error:          {yaw_error:.6f} rad "
              f"({math.degrees(yaw_error):.3f} deg)")
        print("--------------------------------------")
        print("AMCL ESTIMATED UNCERTAINTY (1 sigma)")
        print(f"  X standard deviation:       {sigma_x:.6f} m")
        print(f"  Y standard deviation:       {sigma_y:.6f} m")
        print(f"  Yaw standard deviation:     {sigma_yaw:.6f} rad "
              f"({math.degrees(sigma_yaw):.3f} deg)")
        print("--------------------------------------")
        print("TOLERANCE CHECK (pose measurement only)")
        print(f"  Position tolerance:         {args.position_tolerance:.3f} m "
              f"-> {'PASS' if pos_pass else 'FAIL'}")
        print(f"  Yaw tolerance:               {args.yaw_tolerance:.3f} rad "
              f"({math.degrees(args.yaw_tolerance):.3f} deg) "
              f"-> {'PASS' if yaw_pass else 'FAIL'}")
        print(f"  Both pose tolerances:        {'PASS' if pos_pass and yaw_pass else 'FAIL'}")
        print("======================================\n")
        print("Note: This is a pose-based tolerance check, not the Nav2 action result.")
        print("For authoritative navigation success, also record/check the")
        print("/navigate_to_pose action result. The final AMCL sample may be")
        print("later than the instant Nav2 declared the goal reached.")

    except Exception as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
