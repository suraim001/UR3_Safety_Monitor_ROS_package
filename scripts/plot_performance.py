#!/usr/bin/env python3
import pandas as pd
import matplotlib.pyplot as plt
import os
import time

# 1. Load the data
filename = os.path.expanduser('~/ur3_ws/src/ur3_safety_monitor/log/safety_performance_log.csv')
try:
    df = pd.read_csv(filename)
except FileNotFoundError:
    print(f"Error: {filename} not found. Did you run the logger script?")
    exit()

# 2. Set up a professional-looking figure with 2 stacked subplots
fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
fig.suptitle('UR3 Robot Safety Reaction Time', fontsize=16, fontweight='bold')

# --- TOP PLOT: Human Distance with Color-Coded Zones ---
ax1.plot(df['Time_Seconds'], df['Human_Distance_m'], color='black', linewidth=2.5, label='Human Distance')
ax1.set_ylabel('Distance (meters)', fontsize=12, fontweight='bold')
ax1.set_title('Human-Robot Distance', fontsize=14)

# Draw the colored safety zones in the background
max_dist = max(df['Human_Distance_m'].max() + 0.5, 3.5)
ax1.axhspan(0, 1.5, facecolor='red', alpha=0.3, label='DANGER: STOP (< 1.5m)')
ax1.axhspan(1.5, 2.5, facecolor='yellow', alpha=0.3, label='WARN: SLOW (1.5m - 2.5m)')
ax1.axhspan(2.5, max_dist, facecolor='green', alpha=0.3, label='SAFE: NORMAL (> 2.5m)')

ax1.set_ylim(0, max_dist)
ax1.legend(loc='upper right')
ax1.grid(True, linestyle='--', alpha=0.6)

# --- BOTTOM PLOT: Robot Velocity ---
ax2.plot(df['Time_Seconds'], df['Max_Joint_Velocity_rad_s'], color='purple', linewidth=2.5)
ax2.fill_between(df['Time_Seconds'], df['Max_Joint_Velocity_rad_s'], color='purple', alpha=0.2)
ax2.set_ylabel('Robot Speed (rad/s)', fontsize=12, fontweight='bold')
ax2.set_xlabel('Time (Seconds)', fontsize=12, fontweight='bold')
ax2.set_title('UR3 Maximum Joint Velocity', fontsize=14)

ax2.set_ylim(bottom=0)
ax2.grid(True, linestyle='--', alpha=0.6)

# 3. Polish and Save
plt.tight_layout()

# Set up the graph folder
graph_dir = os.path.expanduser('~/ur3_ws/src/ur3_safety_monitor/graph')
os.makedirs(graph_dir, exist_ok=True)  # Creates the folder if it doesn't exist

# Create a unique filename using the current time
timestamp = int(time.time())
save_path = os.path.join(graph_dir, f'safety_graph_{timestamp}.png')

# Save and print the location
plt.savefig(save_path, dpi=300) # Saves a high-res image!
print(f"Success! Saved high-resolution graph to:\n{save_path}")

# Show the interactive plot window
plt.show()