#!/usr/bin/env python3
"""
Analyze ROS 2 Nav2 / MPPI rosbag2 trials.

Designed for the user's differential-drive robot topics:
  /diff_cont/odom
  /diff_cont/cmd_vel_unstamped
  /cmd_vel_nav
  /plan
  /scan
  /tf, /tf_static
  /goal_pose
  /navigate_to_pose/_action/status
  /behavior_tree_log

Run from a ROS 2 environment where rosbag2_py and the message packages
used in the recorded bags are installed:
  python3 analyze_my_bags.py rosbag_data/exp1_trial1 rosbag_data/exp1_trial2

The script deliberately labels raw minimum LaserScan range as a LiDAR
measurement, NOT as robot-to-obstacle footprint clearance.
"""
from __future__ import annotations

import argparse
import math
import os
import sys
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np
import pandas as pd

try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
except ImportError:
    plt = None

try:
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
except ImportError as exc:
    raise SystemExit(
        "ROS 2 Python modules are unavailable. Source your ROS 2 Humble "
        "environment before running this script, for example:\n"
        "  source /opt/ros/humble/setup.bash\n"
        f"Import error: {exc}"
    )

# ----------------------------- Configuration -----------------------------

ODOM_TOPIC = "/diff_cont/odom"
CMD_VEL_TOPIC = "/diff_cont/cmd_vel_unstamped"
CMD_VEL_NAV_TOPIC = "/cmd_vel_nav"
PLAN_TOPIC = "/plan"
SCAN_TOPIC = "/scan"
TF_TOPIC = "/tf"
TF_STATIC_TOPIC = "/tf_static"
GOAL_TOPIC = "/goal_pose"
ACTION_STATUS_TOPIC = "/navigate_to_pose/_action/status"
BT_LOG_TOPIC = "/behavior_tree_log"

# Position tolerance is configurable from the command line.
DEFAULT_GOAL_TOLERANCE_M = 0.25
# Orientation tolerance is a reporting threshold only; Nav2 may use another value.
DEFAULT_YAW_TOLERANCE_RAD = math.radians(10.0)

# action_msgs/msg/GoalStatus constants
ACTIVE_STATUS = {1, 2, 3}       # ACCEPTED, EXECUTING, CANCELING
TERMINAL_STATUS = {4, 5, 6}     # SUCCEEDED, CANCELED, ABORTED
STATUS_NAMES = {0: "UNKNOWN", 1: "ACCEPTED", 2: "EXECUTING",
                3: "CANCELING", 4: "SUCCEEDED", 5: "CANCELED",
                6: "ABORTED"}

RECOVERY_NODES = {
    "Spin", "BackUp", "DriveOnHeading", "Wait", "ClearEntireCostmap",
    "BackUpRecovery", "SpinRecovery", "WaitRecovery",
}


def wrap_angle_rad(angle: float) -> float:
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


def quat_to_yaw(q: Any) -> float:
    """Convert a geometry_msgs Quaternion to yaw."""
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def stamp_to_seconds(stamp: Any) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def bag_reader_for(path: Path):
    """Open a rosbag2 directory or a direct .db3/.mcap file."""
    storage_id = ""
    uri = str(path)
    if path.is_file():
        uri = str(path.parent)
        if path.suffix == ".db3":
            storage_id = "sqlite3"
        elif path.suffix == ".mcap":
            storage_id = "mcap"
    storage_options = rosbag2_py.StorageOptions(uri=uri, storage_id=storage_id)
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format="cdr",
        output_serialization_format="cdr",
    )
    reader = rosbag2_py.SequentialReader()
    reader.open(storage_options, converter_options)
    return reader


def read_bag_topics(bag_path: str):
    """Deserialize selected bag topics using the type metadata in the bag."""
    path = Path(bag_path).expanduser().resolve()
    if not path.exists():
        raise FileNotFoundError(f"Bag path does not exist: {path}")

    reader = bag_reader_for(path)
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    wanted = {
        ODOM_TOPIC, CMD_VEL_TOPIC, CMD_VEL_NAV_TOPIC, PLAN_TOPIC, SCAN_TOPIC,
        TF_TOPIC, TF_STATIC_TOPIC, GOAL_TOPIC, ACTION_STATUS_TOPIC, BT_LOG_TOPIC,
    }
    data: Dict[str, list] = {topic: [] for topic in wanted}
    message_classes = {}

    for topic, type_name in topic_types.items():
        if topic in wanted:
            try:
                message_classes[topic] = get_message(type_name)
            except Exception as exc:
                print(f"WARNING: cannot load message type {type_name} for {topic}: {exc}")

    while reader.has_next():
        topic, raw, timestamp_ns = reader.read_next()
        if topic not in message_classes:
            continue
        try:
            msg = deserialize_message(raw, message_classes[topic])
            data[topic].append((float(timestamp_ns) * 1e-9, msg))
        except Exception as exc:
            print(f"WARNING: failed to deserialize {topic}: {exc}")

    for topic in data:
        data[topic].sort(key=lambda item: item[0])
    return data, topic_types


def transform_tuple(transform_stamped: Any, bag_time: float):
    tr = transform_stamped.transform.translation
    q = transform_stamped.transform.rotation
    # Bag receive time is used consistently with rosbag message timestamps.
    return (bag_time, float(tr.x), float(tr.y), quat_to_yaw(q))


def extract_map_to_odom_series(tf_msgs, tf_static_msgs):
    """Extract map->odom transforms as (time, x, y, yaw), sorted by time."""
    series = []
    for bag_t, msg in list(tf_msgs) + list(tf_static_msgs):
        for item in msg.transforms:
            parent = item.header.frame_id.lstrip("/")
            child = item.child_frame_id.lstrip("/")
            if parent == "map" and child == "odom":
                series.append(transform_tuple(item, bag_t))
    series.sort(key=lambda item: item[0])

    # Remove duplicate timestamps; keep the last transform at a duplicate time.
    unique = {}
    for item in series:
        unique[item[0]] = item
    return [unique[t] for t in sorted(unique)]


def lookup_map_to_odom(series, t_query):
    """Interpolate map->odom at a bag timestamp, with endpoint hold."""
    if not series:
        return None
    times = [item[0] for item in series]
    i = int(np.searchsorted(times, t_query))
    if i == 0:
        return series[0][1], series[0][2], series[0][3]
    if i >= len(series):
        return series[-1][1], series[-1][2], series[-1][3]
    before, after = series[i - 1], series[i]
    span = after[0] - before[0]
    if span <= 1e-9:
        return before[1], before[2], before[3]
    f = float(np.clip((t_query - before[0]) / span, 0.0, 1.0))
    dyaw = wrap_angle_rad(after[3] - before[3])
    return (
        before[1] + f * (after[1] - before[1]),
        before[2] + f * (after[2] - before[2]),
        wrap_angle_rad(before[3] + f * dyaw),
    )


def goal_id_key(status_entry):
    try:
        return bytes(status_entry.goal_info.goal_id.uuid)
    except Exception:
        return None


def get_action_window(status_msgs):
    """
    Return start, end, terminal status for the most recently started goal.

    Status messages are snapshots. The same goal can appear in many snapshots;
    entries are grouped by goal UUID to reconstruct its lifecycle.
    """
    timelines = {}
    for bag_t, msg in status_msgs:
        for entry in getattr(msg, "status_list", []):
            key = goal_id_key(entry)
            if key is None:
                continue
            timelines.setdefault(key, []).append((bag_t, int(entry.status)))

    candidates = []
    for key, events in timelines.items():
        events.sort(key=lambda item: item[0])
        active_times = [t for t, code in events if code in ACTIVE_STATUS]
        if not active_times:
            continue
        start = active_times[0]
        terminals = [(t, code) for t, code in events
                     if code in TERMINAL_STATUS and t >= start]
        end, code = terminals[0] if terminals else (None, None)
        candidates.append((start, end, code, key))

    if not candidates:
        return None, None, None
    start, end, code, _ = max(candidates, key=lambda item: item[0])
    return start, end, code


def get_goal_pose(goal_msgs, selected_plan):
    """Return goal xy and yaw, preferring the recorded /goal_pose."""
    if goal_msgs:
        # The last goal message is usually the goal selected for this trial.
        msg = goal_msgs[-1][1]
        frame = getattr(msg.header, "frame_id", "").lstrip("/")
        if frame not in ("", "map"):
            print(f"WARNING: /goal_pose frame is {frame!r}; goal error omitted (expected map).")
            return None, None
        p = msg.pose.position
        return np.array([float(p.x), float(p.y)]), quat_to_yaw(msg.pose.orientation)

    if selected_plan is not None and len(selected_plan.poses) > 0:
        pose = selected_plan.poses[-1].pose
        return np.array([float(pose.position.x), float(pose.position.y)]), quat_to_yaw(pose.orientation)
    return None, None


def choose_plan(plan_msgs, t_start):
    """Choose the plan message closest in time to the navigation start."""
    valid = [(t, msg) for t, msg in plan_msgs if len(getattr(msg, "poses", [])) > 1]
    if not valid:
        return None
    if t_start is None:
        return valid[0][1]
    return min(valid, key=lambda item: abs(item[0] - t_start))[1]


def path_points_from_msg(path_msg):
    if path_msg is None or not path_msg.poses:
        return np.empty((0, 2)), np.array([])
    frame = getattr(path_msg.header, "frame_id", "").lstrip("/")
    if frame not in ("", "map"):
        print(f"WARNING: selected /plan frame is {frame!r}; expected map. CTE omitted.")
        return np.empty((0, 2)), np.array([])
    pts, yaws = [], []
    for ps in path_msg.poses:
        p = ps.pose.position
        pts.append([float(p.x), float(p.y)])
        yaws.append(quat_to_yaw(ps.pose.orientation))
    return np.asarray(pts, dtype=float), np.asarray(yaws, dtype=float)


def point_to_polyline_distances(points: np.ndarray, polyline: np.ndarray) -> np.ndarray:
    """Shortest Euclidean distance from each point to any line segment."""
    if len(points) == 0 or len(polyline) == 0:
        return np.array([], dtype=float)
    if len(polyline) == 1:
        return np.linalg.norm(points - polyline[0], axis=1)

    a = polyline[:-1]
    v = polyline[1:] - a
    vv = np.sum(v * v, axis=1)
    result = np.empty(len(points), dtype=float)
    for i, point in enumerate(points):
        w = point - a
        denom = np.where(vv > 1e-12, vv, 1.0)
        u = np.clip(np.sum(w * v, axis=1) / denom, 0.0, 1.0)
        projections = a + u[:, None] * v
        result[i] = float(np.min(np.linalg.norm(projections - point, axis=1)))
    return result


def calculate_jerk(times, values):
    """
    Estimate mean absolute and 95th-percentile command jerk.

    Input is linearly resampled to a uniform time grid before two numerical
    differentiations. It is sensitive to command quantization and timing noise;
    it is NOT measured physical robot jerk.
    """
    times = np.asarray(times, dtype=float)
    values = np.asarray(values, dtype=float)
    if len(times) < 5 or len(times) != len(values):
        return float("nan"), float("nan")

    order = np.argsort(times)
    times, values = times[order], values[order]
    keep = np.concatenate(([True], np.diff(times) > 1e-6))
    times, values = times[keep], values[keep]
    if len(times) < 5:
        return float("nan"), float("nan")

    dt = float(np.median(np.diff(times)))
    if not np.isfinite(dt) or dt <= 0:
        return float("nan"), float("nan")
    # Include the final timestamp when it lies close to the regular grid.
    t_uniform = np.arange(times[0], times[-1] + 0.25 * dt, dt)
    if len(t_uniform) < 5:
        return float("nan"), float("nan")
    t_uniform = t_uniform[t_uniform <= times[-1] + 1e-9]
    v_uniform = np.interp(t_uniform, times, values)
    acceleration = np.gradient(v_uniform, dt, edge_order=2)
    jerk = np.gradient(acceleration, dt, edge_order=2)
    if len(jerk) > 4:
        jerk = jerk[2:-2]
    jerk = np.abs(jerk)
    if len(jerk) == 0:
        return float("nan"), float("nan")
    return float(np.mean(jerk)), float(np.percentile(jerk, 95))


def compute_recovery_count(bt_msgs):
    """
    Count rising edges of recovery-node RUNNING states where behavior-tree
    event_log messages are available. NaN means the required data was absent.
    """
    if not bt_msgs:
        return float("nan")
    count = 0
    last_running = {}
    found_events = False
    for _, msg in bt_msgs:
        for event in getattr(msg, "event_log", []):
            found_events = True
            node = str(getattr(event, "node_name", ""))
            status = str(getattr(event, "current_status", ""))
            running = status.upper() == "RUNNING" or status == "2"
            if node in RECOVERY_NODES and running and not last_running.get(node, False):
                count += 1
            if node in RECOVERY_NODES:
                last_running[node] = running
    return count if found_events else float("nan")


def select_time_window(data, statuses, odom, cmd_msgs):
    """Prefer action status timing; otherwise return an explicitly approximate window."""
    start, end, code = get_action_window(statuses)
    source = "action status"
    if start is None:
        moving = [(t, m) for t, m in cmd_msgs
                  if abs(float(m.linear.x)) > 1e-3 or abs(float(m.angular.z)) > 1e-3]
        if len(moving) >= 2:
            start, end = moving[0][0], moving[-1][0]
            source = "first-to-last nonzero velocity command (approx.)"
        elif len(odom) >= 2:
            start, end = odom[0][0], odom[-1][0]
            source = "full odometry recording (approx.)"
        else:
            return None, None, None, "unavailable"
    elif end is None:
        all_times = [t for topic_data in data.values() for t, _ in topic_data]
        end = max(all_times) if all_times else start
        source = "action status; goal still active at bag end"
    return start, end, code, source


def minimum_lidar_range(scans, start, end):
    values = []
    for bag_t, msg in scans:
        if start is not None and end is not None and not (start <= bag_t <= end):
            continue
        rmin = float(getattr(msg, "range_min", 0.0))
        rmax = float(getattr(msg, "range_max", float("inf")))
        for r in msg.ranges:
            r = float(r)
            if math.isfinite(r) and r >= rmin and r <= rmax and r > 0.0:
                values.append(r)
    return float(min(values)) if values else float("nan")


def compute_trial_metrics(bag_path, goal_tolerance, yaw_tolerance):
    data, topic_types = read_bag_topics(bag_path)
    odom = data.get(ODOM_TOPIC, [])
    scans = data.get(SCAN_TOPIC, [])
    plans = data.get(PLAN_TOPIC, [])
    goals = data.get(GOAL_TOPIC, [])
    statuses = data.get(ACTION_STATUS_TOPIC, [])
    bt_msgs = data.get(BT_LOG_TOPIC, [])

    # Prefer the command closest to the hardware controller.
    cmd_topic = CMD_VEL_TOPIC if data.get(CMD_VEL_TOPIC) else CMD_VEL_NAV_TOPIC
    cmd_msgs = data.get(cmd_topic, [])
    cmd_source = cmd_topic if cmd_msgs else "unavailable"

    t_start, t_end, action_code, window_source = select_time_window(
        data, statuses, odom, cmd_msgs
    )
    nav_time = (float(t_end - t_start)
                if t_start is not None and t_end is not None else float("nan"))

    # Reconstruct map-frame trajectory from odom and timestamp-associated map->odom TF.
    tf_series = extract_map_to_odom_series(
        data.get(TF_TOPIC, []), data.get(TF_STATIC_TOPIC, [])
    )
    map_points, map_yaws, odom_times = [], [], []
    for bag_t, msg in odom:
        if t_start is not None and t_end is not None and not (t_start <= bag_t <= t_end):
            continue
        tf = lookup_map_to_odom(tf_series, bag_t)
        if tf is None:
            continue
        tx, ty, yaw_tf = tf
        p = msg.pose.pose.position
        yaw_odom = quat_to_yaw(msg.pose.pose.orientation)
        c, s = math.cos(yaw_tf), math.sin(yaw_tf)
        map_points.append([tx + p.x * c - p.y * s, ty + p.x * s + p.y * c])
        map_yaws.append(wrap_angle_rad(yaw_tf + yaw_odom))
        odom_times.append(bag_t)

    map_points = np.asarray(map_points, dtype=float).reshape((-1, 2))
    map_yaws = np.asarray(map_yaws, dtype=float)
    odom_times = np.asarray(odom_times, dtype=float)
    actual_length = (
        float(np.sum(np.linalg.norm(np.diff(map_points, axis=0), axis=1)))
        if len(map_points) > 1 else float("nan")
    )

    selected_plan = choose_plan(plans, t_start)
    plan_points, plan_yaws = path_points_from_msg(selected_plan)
    planned_length = (
        float(np.sum(np.linalg.norm(np.diff(plan_points, axis=0), axis=1)))
        if len(plan_points) > 1 else float("nan")
    )
    path_ratio = (
        actual_length / planned_length
        if np.isfinite(actual_length) and np.isfinite(planned_length) and planned_length > 1e-9
        else float("nan")
    )

    cte = point_to_polyline_distances(map_points, plan_points)
    mean_cte = float(np.mean(cte)) if len(cte) else float("nan")
    max_cte = float(np.max(cte)) if len(cte) else float("nan")
    rms_cte = float(np.sqrt(np.mean(cte ** 2))) if len(cte) else float("nan")

    goal_xy, goal_yaw = get_goal_pose(goals, selected_plan)
    if len(map_points) and goal_xy is not None:
        final_position_error = float(np.linalg.norm(map_points[-1] - goal_xy))
        final_orientation_error = abs(wrap_angle_rad(map_yaws[-1] - goal_yaw))
        final_orientation_error_deg = math.degrees(final_orientation_error)
    else:
        final_position_error = float("nan")
        final_orientation_error = float("nan")
        final_orientation_error_deg = float("nan")

    # Determine success from the actual action result when available.
    # Otherwise use both position and orientation thresholds and label it estimated.
    if action_code is not None:
        nav_success = int(action_code == 4)
        success_source = "NavigateToPose action status"
    elif np.isfinite(final_position_error) and np.isfinite(final_orientation_error):
        nav_success = int(final_position_error <= goal_tolerance
                          and final_orientation_error <= yaw_tolerance)
        success_source = "estimated from final pose tolerances (not action result)"
    else:
        nav_success = float("nan")
        success_source = "unavailable"

    # Command jerk, calculated over the navigation window.
    cmd_times, linear_cmd, angular_cmd = [], [], []
    for bag_t, msg in cmd_msgs:
        if t_start is not None and t_end is not None and not (t_start <= bag_t <= t_end):
            continue
        cmd_times.append(bag_t)
        linear_cmd.append(float(msg.linear.x))
        angular_cmd.append(float(msg.angular.z))
    lin_jerk_mean, lin_jerk_p95 = calculate_jerk(cmd_times, linear_cmd)
    ang_jerk_mean, ang_jerk_p95 = calculate_jerk(cmd_times, angular_cmd)

    min_scan = minimum_lidar_range(scans, t_start, t_end)
    recovery_count = compute_recovery_count(bt_msgs)

    result = {
        "Trial": Path(bag_path).name,
        "Navigation time (s)": nav_time,
        "Actual path length (m)": actual_length,
        "Planned path length (m)": planned_length,
        "Path length ratio": path_ratio,
        "Mean cross-track error (m)": mean_cte,
        "RMS cross-track error (m)": rms_cte,
        "Maximum cross-track error (m)": max_cte,
        "Final position error (m)": final_position_error,
        "Final orientation error (deg)": final_orientation_error_deg,
        "Commanded linear jerk mean abs (m/s^3)": lin_jerk_mean,
        "Commanded linear jerk P95 (m/s^3)": lin_jerk_p95,
        "Commanded angular jerk mean abs (rad/s^3)": ang_jerk_mean,
        "Commanded angular jerk P95 (rad/s^3)": ang_jerk_p95,
        "Minimum valid LiDAR range (m)": min_scan,
        "Recovery count": recovery_count,
        "Navigation success": nav_success,
        "Action terminal status": STATUS_NAMES.get(action_code, "UNAVAILABLE"),
        "Success determination": success_source,
        "Navigation window source": window_source,
        "Command topic used": cmd_source,
        "Odom samples": len(map_points),
        "Plan samples": len(plan_points),
        "LiDAR scans": len(scans),
        "Map->odom TF samples": len(tf_series),
    }

    diagnostics = {
        "trajectory": map_points,
        "plan": plan_points,
        "odom_times": odom_times,
        "cmd_times": np.asarray(cmd_times),
        "linear_cmd": np.asarray(linear_cmd),
        "angular_cmd": np.asarray(angular_cmd),
        "result": result,
    }
    return result, diagnostics


def save_trial_plot(diagnostics, output_dir, trial_name):
    if plt is None:
        return
    traj = diagnostics["trajectory"]
    plan = diagnostics["plan"]
    fig, ax = plt.subplots(figsize=(8, 7))
    if len(plan):
        ax.plot(plan[:, 0], plan[:, 1], "--", label="Global plan")
    if len(traj):
        ax.plot(traj[:, 0], traj[:, 1], label="Robot trajectory")
        ax.scatter(traj[0, 0], traj[0, 1], marker="o", label="Start")
        ax.scatter(traj[-1, 0], traj[-1, 1], marker="x", label="End")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title(f"Trajectory: {trial_name}")
    ax.axis("equal")
    ax.grid(True)
    ax.legend()
    fig.tight_layout()
    fig.savefig(output_dir / f"{trial_name}_trajectory.png", dpi=160)
    plt.close(fig)

    t = diagnostics["cmd_times"]
    if len(t):
        t = t - t[0]
        fig, axes = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
        axes[0].plot(t, diagnostics["linear_cmd"])
        axes[0].set_ylabel("Linear command (m/s)")
        axes[0].grid(True)
        axes[1].plot(t, diagnostics["angular_cmd"])
        axes[1].set_ylabel("Angular command (rad/s)")
        axes[1].set_xlabel("Time from first command (s)")
        axes[1].grid(True)
        fig.suptitle(f"Velocity commands: {trial_name}")
        fig.tight_layout()
        fig.savefig(output_dir / f"{trial_name}_commands.png", dpi=160)
        plt.close(fig)


def discover_bags(paths: Sequence[str]) -> List[str]:
    found = []
    for item in paths:
        p = Path(item).expanduser()
        if not p.exists():
            print(f"WARNING: path not found, skipping: {p}")
            continue
        if p.is_file() and p.suffix in (".db3", ".mcap"):
            found.append(str(p))
        elif p.is_dir() and (p / "metadata.yaml").exists():
            found.append(str(p))
        elif p.is_dir():
            # Discover rosbag directories one level below the supplied directory.
            found.extend(str(child) for child in sorted(p.iterdir())
                         if child.is_dir() and (child / "metadata.yaml").exists())
    return found


def main():
    parser = argparse.ArgumentParser(
        description="Calculate navigation performance metrics from ROS 2 rosbag2 trials."
    )
    parser.add_argument(
        "bags", nargs="*",
        help="Rosbag2 directories/files. A directory without metadata.yaml is searched one level deep."
    )
    parser.add_argument("--output", default="analysis_results",
                        help="Directory for CSV summaries and plots (default: analysis_results).")
    parser.add_argument("--goal-tolerance", type=float, default=DEFAULT_GOAL_TOLERANCE_M,
                        help="Position tolerance in metres for estimated success.")
    parser.add_argument("--yaw-tolerance-deg", type=float,
                        default=math.degrees(DEFAULT_YAW_TOLERANCE_RAD),
                        help="Orientation tolerance in degrees for estimated success.")
    args = parser.parse_args()

    if not args.bags:
        parser.error("Provide at least one rosbag directory or file.")

    bag_paths = discover_bags(args.bags)
    if not bag_paths:
        parser.error("No rosbag2 bags found in the supplied paths.")

    output_dir = Path(args.output).expanduser().resolve()
    output_dir.mkdir(parents=True, exist_ok=True)
    rows = []

    for bag_path in bag_paths:
        print(f"\nAnalyzing: {bag_path}")
        try:
            result, diagnostics = compute_trial_metrics(
                bag_path,
                args.goal_tolerance,
                math.radians(args.yaw_tolerance_deg),
            )
            rows.append(result)
            save_trial_plot(diagnostics, output_dir, result["Trial"])
            for key, value in result.items():
                print(f"  {key}: {value}")
        except Exception as exc:
            print(f"ERROR analyzing {bag_path}: {exc}")
            import traceback
            traceback.print_exc()

    if not rows:
        raise SystemExit("No bags could be analyzed successfully.")

    df = pd.DataFrame(rows)
    csv_path = output_dir / "trial_metrics.csv"
    df.to_csv(csv_path, index=False)

    numeric_cols = df.select_dtypes(include=[np.number]).columns.tolist()
    summary = pd.DataFrame({
        "Mean": df[numeric_cols].mean(),
        "Sample SD": df[numeric_cols].std(ddof=1),
        "N": df[numeric_cols].count(),
    })
    summary_path = output_dir / "summary_mean_sd.csv"
    summary.to_csv(summary_path)

    print("\n================ TRIAL RESULTS ================")
    print(df.to_string(index=False))
    print("\n================ MEAN ± SAMPLE SD =============")
    print(summary.to_string())
    successes = df["Navigation success"].dropna()
    if len(successes):
        success_count = int((successes == 1).sum())
        print(f"\nSuccess rate: {success_count}/{len(successes)} "
              f"({100.0 * success_count / len(successes):.1f}%)")
    else:
        print("\nSuccess rate: unavailable (no action result or final goal pose).")

    print(f"\nSaved trial metrics: {csv_path}")
    print(f"Saved mean/SD summary: {summary_path}")
    print(f"Saved plots in: {output_dir}")


if __name__ == "__main__":
    main()
