import glob
import os
import math
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import rosbag2_py
import sys  

# Exact topic names from your metadata.yaml
ODOM_TOPIC = '/diff_cont/odom'
CMD_VEL_TOPIC = '/diff_cont/cmd_vel_unstamped'
PLAN_TOPIC = '/plan'
SCAN_TOPIC = '/scan'
TF_TOPIC = '/tf'

def read_bag_topics(bag_path):
    storage_id = 'mcap' if glob.glob(os.path.join(bag_path, '*.mcap')) else 'sqlite3'
    reader = rosbag2_py.SequentialReader()
    storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id=storage_id)
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format='cdr',
        output_serialization_format='cdr'
    )
    reader.open(storage_options, converter_options)

    topic_types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    target_topics = [ODOM_TOPIC, CMD_VEL_TOPIC, PLAN_TOPIC, SCAN_TOPIC, TF_TOPIC]
    data = {t: [] for t in target_topics}

    while reader.has_next():
        topic, raw_data, timestamp = reader.read_next()
        if topic in data:
            msg_type = get_message(topic_types[topic])
            msg = deserialize_message(raw_data, msg_type)
            data[topic].append((timestamp * 1e-9, msg))
    return data

def get_map_to_odom(tf_msgs):
    # Extract static/latest map -> odom transform from /tf so odom aligns with /plan
    tx, ty, yaw = 0.0, 0.0, 0.0
    for _, tf_msg in tf_msgs:
        for t in tf_msg.transforms:
            if t.header.frame_id == 'map' and t.child_frame_id == 'odom':
                tx = t.transform.translation.x
                ty = t.transform.translation.y
                q = t.transform.rotation
                yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                return tx, ty, yaw
    return tx, ty, yaw

def compute_trial_metrics(bag_path):
    data = read_bag_topics(bag_path)

    # 1. Active Navigation Time (from first non-zero cmd_vel to last cmd_vel)
    cmd_times = [t for t, m in data[CMD_VEL_TOPIC] if abs(m.linear.x) > 1e-3 or abs(m.angular.z) > 1e-3]
    if len(cmd_times) > 1:
        nav_time = cmd_times[-1] - cmd_times[0]
    elif len(data[ODOM_TOPIC]) > 1:
        nav_time = data[ODOM_TOPIC][-1][0] - data[ODOM_TOPIC][0][0]
    else:
        nav_time = 0.0

    # 2. Path Length & Map-Frame Trajectory from /diff_cont/odom + map->odom TF
    tx, ty, yaw = get_map_to_odom(data[TF_TOPIC])
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)

    map_pts = []
    for _, m in data[ODOM_TOPIC]:
        ox = m.pose.pose.position.x
        oy = m.pose.pose.position.y
        mx = tx + (ox * cos_y - oy * sin_y)
        my = ty + (ox * sin_y + oy * cos_y)
        map_pts.append([mx, my])
    map_pts = np.array(map_pts)

    path_length = np.sum(np.linalg.norm(np.diff(map_pts, axis=0), axis=1)) if len(map_pts) > 1 else 0.0

    # 3. Cross-Track Error (Mean distance to Dijkstra /plan)
    cte_list = []
    plan_pts = np.empty((0, 2))
    if data[PLAN_TOPIC] and len(map_pts) > 0:
        # Use the longest /initial Dijkstra plan recorded
        best_plan = max([m for _, m in data[PLAN_TOPIC]], key=lambda p: len(p.poses))
        plan_pts = np.array([[p.pose.position.x, p.pose.position.y] for p in best_plan.poses])
        if len(plan_pts) > 0:
            for pt in map_pts:
                cte_list.append(np.min(np.linalg.norm(plan_pts - pt, axis=1)))
    mean_cte = np.mean(cte_list) if cte_list else 0.0

    # 4. Linear & Angular Jerk (Smoothness) from /diff_cont/cmd_vel_unstamped
    cmd_times_all = np.array([t for t, _ in data[CMD_VEL_TOPIC]])
    lin_vels = np.array([m.linear.x for _, m in data[CMD_VEL_TOPIC]])
    ang_vels = np.array([m.angular.z for _, m in data[CMD_VEL_TOPIC]])

    lin_jerk, ang_jerk = 0.0, 0.0
    if len(cmd_times_all) > 3:
        dt = np.diff(cmd_times_all)
        valid = dt > 1e-3
        lin_acc = np.diff(lin_vels)[valid] / dt[valid]
        ang_acc = np.diff(ang_vels)[valid] / dt[valid]
        dt_acc = dt[valid][1:]
        if len(lin_acc) > 1:
            lin_jerk = np.mean(np.abs(np.diff(lin_acc) / dt_acc))
            ang_jerk = np.mean(np.abs(np.diff(ang_acc) / dt_acc))

    # 5. Minimum Obstacle Clearance from /scan
    min_clearances = []
    for _, scan in data[SCAN_TOPIC]:
        ranges = np.array(scan.ranges)
        valid_ranges = ranges[np.isfinite(ranges) & (ranges > scan.range_min) & (ranges < scan.range_max)]
        if len(valid_ranges) > 0:
            min_clearances.append(np.min(valid_ranges))
    min_obstacle_dist = np.min(min_clearances) if min_clearances else float('nan')

    metrics = {
        "Nav Time (s)": nav_time,
        "Path Length (m)": path_length,
        "Tracking Error CTE (m)": mean_cte,
        "Linear Jerk (m/s^3)": lin_jerk,
        "Angular Jerk (rad/s^3)": ang_jerk,
        "Min Obstacle Dist (m)": min_obstacle_dist
    }
    trajectories = {
        "map_pts": map_pts,
        "plan_pts": plan_pts,
        "cmd_t": cmd_times_all - cmd_times_all[0] if len(cmd_times_all) > 0 else np.array([]),
        "lin_v": lin_vels,
        "ang_v": ang_vels
    }
    return metrics, trajectories

def main():
    # If paths are passed as CLI args, analyze those; otherwise auto-detect folders
    if len(sys.argv) > 1:
        bag_dirs = [p.rstrip("/") for p in sys.argv[1:] if os.path.isdir(p)]
        groups = {"DWA (DWB)": [], "MPPI": []}
        for b in bag_dirs:
            name = os.path.basename(b).lower()
            label = "DWA (DWB)" if "dwb" in name or "dwa" in name else "MPPI"
            groups[label].append(b)
    else:
        groups = {
            "DWA (DWB)": sorted(glob.glob("*dwb*")),
            "MPPI": sorted(glob.glob("*mppi*") + glob.glob("exp*"))
        }


    records = []
    sample_trajs = {}

    for label, bag_dirs in groups.items():
        for bag_dir in bag_dirs:
            if not os.path.isdir(bag_dir):
                continue
            print(f"Processing {bag_dir}...")
            metrics, trajs = compute_trial_metrics(bag_dir)
            records.append({"Controller": label, "Trial": bag_dir, **metrics})
            sample_trajs[label] = trajs  # Store latest trial for plotting

    if not records:
        print("No bag directories matching 'dwb_trial_*' or 'mppi_trial_*' found in current directory.")
        return

    df = pd.DataFrame(records)
    summary = df.groupby("Controller").mean(numeric_only=True).round(3)

    print("\n=== PER-TRIAL METRICS ===")
    print(df.drop(columns=[]).round(3).to_markdown(index=False))

    print("\n=== DIJKSTRA + DWA vs. MPPI SUMMARY ===")
    print(summary.to_markdown())
    summary.to_csv("dijkstra_dwa_vs_mppi_results.csv")

    # Plot Trajectory & Velocity Comparison
    fig, axes = plt.subplots(1, 3, figsize=(16, 5))

    # Subplot 1: 2D Path Comparison
    for idx, (label, tr) in enumerate(sample_trajs.items()):
        if idx == 0 and len(tr["plan_pts"]) > 0:
            axes[0].plot(tr["plan_pts"][:, 0], tr["plan_pts"][:, 1], 'k--', label='Dijkstra Global Plan')
        if len(tr["map_pts"]) > 0:
            axes[0].plot(tr["map_pts"][:, 0], tr["map_pts"][:, 1], label=f'{label} Trajectory')
    axes[0].set_title("2D Trajectory vs. Dijkstra Plan")
    axes[0].set_xlabel("X (m)")
    axes[0].set_ylabel("Y (m)")
    axes[0].axis('equal')
    axes[0].grid(True)
    axes[0].legend()

    # Subplot 2: Linear Velocity Profile
    for label, tr in sample_trajs.items():
        axes[1].plot(tr["cmd_t"], tr["lin_v"], label=label)
    axes[1].set_title("Linear Velocity (vx)")
    axes[1].set_xlabel("Time (s)")
    axes[1].set_ylabel("m/s")
    axes[1].grid(True)
    axes[1].legend()

    # Subplot 3: Angular Velocity Profile
    for label, tr in sample_trajs.items():
        axes[2].plot(tr["cmd_t"], tr["ang_v"], label=label)
    axes[2].set_title("Angular Velocity (wz)")
    axes[2].set_xlabel("Time (s)")
    axes[2].set_ylabel("rad/s")
    axes[2].grid(True)
    axes[2].legend()

    plt.tight_layout()
    plt.savefig("dwa_vs_mppi_comparison.png", dpi=200)
    print("\nSaved trajectory & velocity plot to 'dwa_vs_mppi_comparison.png'")

if __name__ == '__main__':
    main()

