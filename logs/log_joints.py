import pandas as pd
import matplotlib.pyplot as plt
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore
from pathlib import Path

# --- Configuration ---
typestore = get_typestore(Stores.ROS2_HUMBLE)

log_dir = Path.cwd() / 'force_controller/logs'
bag_path = max(
    (p for p in log_dir.glob('rosbag2_*') if p.is_dir()),
    key=lambda p: p.stat().st_mtime,
)
print(f"Using bag: {bag_path}")

traj_topic = '/joint_trajectory_controller/joint_trajectory'  # trajectory_msgs/msg/JointTrajectory
states_topic = '/joint_states'                   # sensor_msgs/msg/JointState

# Joints to plot (by name). None = every joint found in the trajectory topic.
JOINTS_TO_PLOT = ['joint_2']  # e.g. ['joint_1', 'joint_2', 'joint_3']

traj_rows, state_rows = [], []

# --- Data Extraction ---
with Reader(bag_path) as reader:
    for connection, timestamp, rawdata in reader.messages():
        time_sec = timestamp / 1e9

        if connection.topic == traj_topic:
            msg = typestore.deserialize_cdr(rawdata, connection.msgtype)
            if not msg.points:
                continue

            # `points` is a LIST of JointTrajectoryPoint; use the first (next target) point.
            # Fields are plural: `positions`, `velocities`.
            pt = msg.points[0]
            names = list(msg.joint_names)
            pos = list(pt.positions)
            vel = list(pt.velocities)

            for i, name in enumerate(names):
                traj_rows.append({
                    'time': time_sec,
                    'joint': name,
                    'pos': pos[i] if i < len(pos) else float('nan'),
                    'vel': vel[i] if i < len(vel) else float('nan'),
                })

        elif connection.topic == states_topic:
            msg = typestore.deserialize_cdr(rawdata, connection.msgtype)

            # JointState has `name`, `position`, `velocity` (no `points`).
            names = list(msg.name)
            pos = list(msg.position)
            vel = list(msg.velocity)

            for i, name in enumerate(names):
                state_rows.append({
                    'time': time_sec,
                    'joint': name,
                    'pos': pos[i] if i < len(pos) else float('nan'),
                    'vel': vel[i] if i < len(vel) else float('nan'),
                })

# --- Convert to DataFrames ---
traj_df = pd.DataFrame(traj_rows)
state_df = pd.DataFrame(state_rows)

if traj_df.empty or state_df.empty:
    raise SystemExit(f"No data found. trajectory rows={len(traj_df)}, joint_states rows={len(state_df)}")

# --- Shared time zero so both streams stay aligned ---
t0 = min(traj_df['time'].min(), state_df['time'].min())
traj_df['time'] -= t0
state_df['time'] -= t0

# --- Choose joints (match by NAME, since order can differ between topics) ---
joints = JOINTS_TO_PLOT or list(traj_df['joint'].unique())
colors = plt.rcParams['axes.prop_cycle'].by_key()['color']

# --- Plotting ---
fig, (ax_pos, ax_vel) = plt.subplots(2, 1, figsize=(11, 7), sharex=True)

for i, joint in enumerate(joints):
    c = colors[i % len(colors)]
    cmd = traj_df[traj_df['joint'] == joint]
    meas = state_df[state_df['joint'] == joint]

    # Positions
    ax_pos.plot(cmd['time'], cmd['pos'], '--', color=c, label=f'{joint} (trajectory)')
    ax_pos.plot(meas['time'], meas['pos'], '-', color=c, label=f'{joint} (joint_states)')

    # Velocities
    ax_vel.plot(cmd['time'], cmd['vel'], '--', color=c, label=f'{joint} (trajectory)')
    ax_vel.plot(meas['time'], meas['vel'], '-', color=c, label=f'{joint} (joint_states)')

ax_pos.set_ylabel('Position (rad)')
ax_pos.set_title('Joint Positions: commanded (dashed) vs measured (solid)')
ax_pos.grid(True)
ax_pos.legend(ncol=2, fontsize=8)

ax_vel.set_xlabel('Time (seconds)')
ax_vel.set_ylabel('Velocity (rad/s)')
ax_vel.set_title('Joint Velocities')
ax_vel.grid(True)
ax_vel.legend(ncol=2, fontsize=8)

plt.tight_layout()
plt.show()