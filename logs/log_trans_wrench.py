import pandas as pd
import matplotlib.pyplot as plt
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore
from pathlib import Path


# --- Configuration ---
typestore = get_typestore(Stores.ROS2_HUMBLE)

cwd = Path.cwd()


# --- Pick the most recent bag automatically ---
log_dir = Path.cwd() / 'force_controller/logs'
bag_path = max(
    (p for p in log_dir.glob('rosbag2_*') if p.is_dir()),
    key=lambda p: p.stat().st_mtime,
)
print(f"Using bag: {bag_path}")
# bag_path = '/home/clara-admin/force_control_ws/src/force_controller/logs/rosbag2_2026_11_12-23_54_27'

raw_wrench_topic = '/robotiq_force_torque_sensor_broadcaster/wrench'
wrench_tare_topic = '/wrench_tare_pub'
wrench_filt_topic = '/wrench_log_pub' # The Twist message topic you want to extract

wrench_tare_data, wrench_filt_data, raw_wrench_data = [], [], []

# --- Data Extraction ---
with Reader(bag_path) as reader:

    for connection, timestamp, rawdata in reader.messages():
        # Convert timestamp from nanoseconds to seconds
        time_sec = timestamp / 1e9

        if connection.topic == raw_wrench_topic:
            # Deserialize the raw message payload
            raw_wrench = typestore.deserialize_cdr(rawdata, connection.msgtype)

            raw_wrench_frame = raw_wrench.header.frame_id

            # Append timestamp, linear (x, y, z) and angular (x, y, z) components
            raw_wrench_data.append({
                'time': time_sec,
                'raw_force_x': raw_wrench.wrench.force.x,
                'raw_force_y': raw_wrench.wrench.force.y,
                'raw_force_z': raw_wrench.wrench.force.z,
                'raw_torque_x': raw_wrench.wrench.torque.x,
                'raw_torque_y': raw_wrench.wrench.torque.y,
                'raw_torque_z': raw_wrench.wrench.torque.z
            })

        elif connection.topic == wrench_tare_topic:
            # Deserialize the raw message payload
            wrench = typestore.deserialize_cdr(rawdata, connection.msgtype)

            filt_wrench_frame = wrench.header.frame_id

            # Append timestamp, linear (x, y, z) and angular (x, y, z) components
            wrench_tare_data.append({
                'time': time_sec,
                'tared_force_x': wrench.wrench.force.x,
                'tared_force_y': wrench.wrench.force.y,
                'tared_force_z': wrench.wrench.force.z,
                'torque_x': wrench.wrench.torque.x,
                'torque_y': wrench.wrench.torque.y,
                'torque_z': wrench.wrench.torque.z
            })

        elif connection.topic == wrench_filt_topic:
            # Deserialize the raw message payload
            wrench = typestore.deserialize_cdr(rawdata, connection.msgtype)

            filt_wrench_frame = wrench.header.frame_id

            # Append timestamp, linear (x, y, z) and angular (x, y, z) components
            wrench_filt_data.append({
                'time': time_sec,
                'force_x': wrench.wrench.force.x,
                'force_y': wrench.wrench.force.y,
                'force_z': wrench.wrench.force.z,
                'torque_x': wrench.wrench.torque.x,
                'torque_y': wrench.wrench.torque.y,
                'torque_z': wrench.wrench.torque.z
            })

# --- Convert to Dataframe ---
raw_wrench_df = pd.DataFrame(raw_wrench_data)
wrench_tare_df = pd.DataFrame(wrench_tare_data)
wrench_filt_df = pd.DataFrame(wrench_filt_data)

print(f'Tared wrench frame: {raw_wrench_frame}') 
print(f'Filtered wrench frame: {filt_wrench_frame}') 


# --- Merge onto one timeline for joint analysis ---
# Each wrench sample gets the most recent twist sample (within 50 ms)
df = pd.merge_asof(
    wrench_tare_df.sort_values('time'),
    wrench_filt_df.sort_values('time'),
    on='time',
    direction='backward',
    tolerance=0.05,
).dropna()

df.to_csv('merged_twist_wrench.csv', index=False)

print("Data extracted and successfully saved to 'merged_twist_wrench.csv'!")

# --- Data Plotting ---
fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 6))
ax1.plot(raw_wrench_df['time'], raw_wrench_df['raw_force_x'], label='Raw Force X', color='r')
ax1.plot(raw_wrench_df['time'], raw_wrench_df['raw_force_y'], label='Raw Force Y', color='g')
ax1.plot(raw_wrench_df['time'], raw_wrench_df['raw_force_z'], label='Raw Force Z', color='b')


# Plot Force Components
ax2.plot(df['time'], df['tared_force_x'], label='Tared Force X', color='r')
ax2.plot(df['time'], df['tared_force_y'], label='Tared Force Y', color='g')
ax2.plot(df['time'], df['tared_force_z'], label='Tared Force Z', color='b')

ax2.plot(df['time'], df['force_x'], label='Transformed Force X', color='m')
ax2.plot(df['time'], df['force_y'], label='Transformed Force Y', color='y')
ax2.plot(df['time'], df['force_z'], label='Transformed Force Z', color='c')

ax2.set_xlabel('Time (seconds)')
ax2.set_ylabel('Force (N)')
ax2.legend()
ax2.grid(True)

plt.tight_layout()
plt.show()
