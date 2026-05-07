import pandas as pd
import numpy as np
import matplotlib.pyplot as plt

# Read the CSV file
df = pd.read_csv('./imu_data.csv')

print("Data loaded successfully!")
print(f"Number of samples: {len(df)}")
print(f"Time range: {df['time_ms'].min()}ms to {df['time_ms'].max()}ms")
print("\nFirst few rows:")
print(df.head())

# Convert time from milliseconds to seconds
time_s = df['time_ms'].values / 1000.0

# Calculate time step (dt) - assuming constant sampling rate
dt = np.diff(time_s)
dt = np.append(dt, dt[-1])  # Add last dt value to match array length

# Extract accelerometer data
accel_x = df['accel_x'].values
accel_y = df['accel_y'].values

print(f"\nTime step (dt): {dt[0]} seconds")

# ===== TASK 1: Euler Integration with Raw Data =====
print("\n" + "="*50)
print("TASK 1: Raw Data Integration")
print("="*50)

# Initialize velocity and position arrays
vel_x_raw = np.zeros(len(time_s))
vel_y_raw = np.zeros(len(time_s))
pos_x_raw = np.zeros(len(time_s))
pos_y_raw = np.zeros(len(time_s))

# Euler integration
for i in range(1, len(time_s)):
    # Velocity: v(t+dt) = v(t) + a(t) * dt
    vel_x_raw[i] = vel_x_raw[i-1] + accel_x[i-1] * dt[i-1]
    vel_y_raw[i] = vel_y_raw[i-1] + accel_y[i-1] * dt[i-1]
    
    # Position: x(t+dt) = x(t) + v(t) * dt
    pos_x_raw[i] = pos_x_raw[i-1] + vel_x_raw[i-1] * dt[i-1]
    pos_y_raw[i] = pos_y_raw[i-1] + vel_y_raw[i-1] * dt[i-1]

print(f"Final position (raw): x={pos_x_raw[-1]:.4f}, y={pos_y_raw[-1]:.4f}")

# Plot Task 1: X-Y Position Trajectory
plt.figure(figsize=(10, 8))
plt.plot(pos_x_raw, pos_y_raw, 'b-', linewidth=2, label='Raw Trajectory')
plt.scatter(pos_x_raw[0], pos_y_raw[0], color='green', s=100, marker='o', 
            label='Start', zorder=5)
plt.scatter(pos_x_raw[-1], pos_y_raw[-1], color='red', s=100, marker='s', 
            label='End', zorder=5)
plt.xlabel('X Position (m)', fontsize=12)
plt.ylabel('Y Position (m)', fontsize=12)
plt.title('Robot Position Trajectory (Raw Data - Euler Integration)', fontsize=14, fontweight='bold')
plt.grid(True, alpha=0.3)
plt.legend(fontsize=10)
plt.axis('equal')
plt.tight_layout()
plt.savefig('task_1.png', dpi=300, bbox_inches='tight')
print("\n✓ Task 1 plot saved as 'task_1.png'")
plt.close()

# ===== TASK 2: Bias Correction =====
print("\n" + "="*50)
print("TASK 2: Bias Correction and Comparison")
print("="*50)

# Find indices for first 1.0 second (calibration phase)
calibration_mask = time_s <= 1.0
calibration_indices = np.where(calibration_mask)[0]

print(f"\nCalibration phase:")
print(f"  Time range: 0.0s to {time_s[calibration_indices[-1]]:.3f}s")
print(f"  Number of samples: {len(calibration_indices)}")

# Calculate bias (average during calibration phase)
bias_x = np.mean(accel_x[calibration_mask])
bias_y = np.mean(accel_y[calibration_mask])

print(f"\nCalculated bias:")
print(f"  Bias X: {bias_x:.6f} m/s²")
print(f"  Bias Y: {bias_y:.6f} m/s²")

# Apply bias correction
accel_x_corrected = accel_x - bias_x
accel_y_corrected = accel_y - bias_y

print(f"\nBias-corrected acceleration statistics:")
print(f"  Mean accel_x (corrected): {np.mean(accel_x_corrected):.6f}")
print(f"  Mean accel_y (corrected): {np.mean(accel_y_corrected):.6f}")

# Re-run Euler integration with bias-corrected data
vel_x_corrected = np.zeros(len(time_s))
vel_y_corrected = np.zeros(len(time_s))
pos_x_corrected = np.zeros(len(time_s))
pos_y_corrected = np.zeros(len(time_s))

for i in range(1, len(time_s)):
    # Velocity: v(t+dt) = v(t) + a(t) * dt
    vel_x_corrected[i] = vel_x_corrected[i-1] + accel_x_corrected[i-1] * dt[i-1]
    vel_y_corrected[i] = vel_y_corrected[i-1] + accel_y_corrected[i-1] * dt[i-1]
    
    # Position: x(t+dt) = x(t) + v(t) * dt
    pos_x_corrected[i] = pos_x_corrected[i-1] + vel_x_corrected[i-1] * dt[i-1]
    pos_y_corrected[i] = pos_y_corrected[i-1] + vel_y_corrected[i-1] * dt[i-1]

print(f"\nFinal position (bias-corrected): x={pos_x_corrected[-1]:.4f}, y={pos_y_corrected[-1]:.4f}")

# Plot Task 2: Comparison of Raw vs Bias-Corrected Trajectories
plt.figure(figsize=(12, 8))

# Plot both trajectories
plt.plot(pos_x_raw, pos_y_raw, 'r-', linewidth=2.5, alpha=0.7, label='Raw Trajectory')
plt.plot(pos_x_corrected, pos_y_corrected, 'b-', linewidth=2.5, alpha=0.7, 
         label='Bias-Corrected Trajectory')

# Mark start and end points
plt.scatter(pos_x_raw[0], pos_y_raw[0], color='green', s=150, marker='o', 
            label='Start (Raw)', zorder=5, edgecolors='black', linewidths=1)
plt.scatter(pos_x_corrected[0], pos_y_corrected[0], color='lightgreen', s=150, 
            marker='o', label='Start (Corrected)', zorder=5, edgecolors='black', linewidths=1)
plt.scatter(pos_x_raw[-1], pos_y_raw[-1], color='darkred', s=150, marker='s', 
            label='End (Raw)', zorder=5, edgecolors='black', linewidths=1)
plt.scatter(pos_x_corrected[-1], pos_y_corrected[-1], color='darkblue', s=150, 
            marker='s', label='End (Corrected)', zorder=5, edgecolors='black', linewidths=1)

plt.xlabel('X Position (m)', fontsize=12)
plt.ylabel('Y Position (m)', fontsize=12)
plt.title('Trajectory Comparison: Raw vs. Bias-Corrected (Euler Integration)', 
          fontsize=14, fontweight='bold')
plt.grid(True, alpha=0.3)
plt.legend(fontsize=10, loc='best')
plt.axis('equal')
plt.tight_layout()
plt.savefig('task_1_2.png', dpi=300, bbox_inches='tight')
print("\n✓ Task 2 plot saved as 'task_1_2.png'")
plt.close()

# Print summary statistics
print("\n" + "="*50)
print("SUMMARY")
print("="*50)
print(f"\nRaw trajectory drift:")
print(f"  Final X: {pos_x_raw[-1]:.4f} m")
print(f"  Final Y: {pos_y_raw[-1]:.4f} m")
print(f"  Total drift: {np.sqrt(pos_x_raw[-1]**2 + pos_y_raw[-1]**2):.4f} m")

print(f"\nBias-corrected trajectory drift:")
print(f"  Final X: {pos_x_corrected[-1]:.4f} m")
print(f"  Final Y: {pos_y_corrected[-1]:.4f} m")
print(f"  Total drift: {np.sqrt(pos_x_corrected[-1]**2 + pos_y_corrected[-1]**2):.4f} m")

print(f"\nImprovement:")
raw_drift = np.sqrt(pos_x_raw[-1]**2 + pos_y_raw[-1]**2)
corrected_drift = np.sqrt(pos_x_corrected[-1]**2 + pos_y_corrected[-1]**2)
improvement = (raw_drift - corrected_drift) / raw_drift * 100
print(f"  Drift reduction: {improvement:.1f}%")

print("\n✓ Analysis complete! Both plots have been saved.")
