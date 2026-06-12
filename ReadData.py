import pandas as pd
import matplotlib.pyplot as plt
import numpy as np

# =====================================================
# GRID MAP
# =====================================================

grid_map = [
    [0,0,0,0,0,0],
    [0,1,0,1,0,1],
    [0,0,0,0,0,0],
    [0,1,0,1,0,1],
    [0,0,0,0,0,0],
    [0,1,0,1,0,1],
    [0,1,0,1,0,1],
    [0,0,0,0,0,0],
    [0,1,0,1,0,1],
    [0,0,0,0,0,0],
]

GRID_SIZE = 0.5

HEIGHT = len(grid_map)
WIDTH = len(grid_map[0])

# =====================================================
# LOAD CSV
# =====================================================

df = pd.read_csv( "/home/nayaah/agv_ws/trajectory_Skema1_20260612_174502.csv")

# =====================================================
# DATA ODOM
# =====================================================

time = df["time"].values

x_odom = df["x_odom"].values
y_odom = df["y_odom"].values

yaw_odom = df["yaw_odom_rad"].values
yaw_imu = df["yaw_imu_rad"].values
yaw_fusion = df["yaw_fusion_rad"].values

# =====================================================
# HITUNG TRAJECTORY BERDASARKAN IMU
# =====================================================

x_imu = [x_odom[0]]
y_imu = [y_odom[0]]

for i in range(1, len(df)):

    dt = time[i] - time[i - 1]

    dx = x_odom[i] - x_odom[i - 1]
    dy = y_odom[i] - y_odom[i - 1]

    distance = np.sqrt(dx**2 + dy**2)

    x_new = x_imu[-1] + distance * np.cos(yaw_imu[i])
    y_new = y_imu[-1] + distance * np.sin(yaw_imu[i])

    x_imu.append(x_new)
    y_imu.append(y_new)

# =====================================================
# HITUNG TRAJECTORY BERDASARKAN SENSOR FUSION
# =====================================================

x_fusion = [x_odom[0]]
y_fusion = [y_odom[0]]

for i in range(1, len(df)):

    dt = time[i] - time[i - 1]

    dx = x_odom[i] - x_odom[i - 1]
    dy = y_odom[i] - y_odom[i - 1]

    distance = np.sqrt(dx**2 + dy**2)

    x_new = x_fusion[-1] + distance * np.cos(yaw_fusion[i])
    y_new = y_fusion[-1] + distance * np.sin(yaw_fusion[i])

    x_fusion.append(x_new)
    y_fusion.append(y_new)

# =====================================================
# VISUALISASI
# =====================================================

fig, ax = plt.subplots(figsize=(10, 6))
ax.set_aspect('equal')

# =====================================================
# DRAW GRID MAP
# =====================================================

for y in range(HEIGHT):
    for x in range(WIDTH):

        world_x = x * GRID_SIZE
        world_y = y * GRID_SIZE

        if grid_map[y][x] == 1:

            rect = plt.Rectangle(
                (world_x, world_y),
                GRID_SIZE,
                GRID_SIZE,
                color='black'
            )

        else:

            rect = plt.Rectangle(
                (world_x, world_y),
                GRID_SIZE,
                GRID_SIZE,
                edgecolor='gray',
                facecolor='none',
                linewidth=0.5
            )

        ax.add_patch(rect)

# =====================================================
# TRAJECTORY
# =====================================================

plt.plot(
    x_odom,
    y_odom,
    linewidth=3,
    label="Odometry"
)

plt.plot(
    x_imu,
    y_imu,
    "--",
    linewidth=2,
    label="IMU"
)

plt.plot(
    x_fusion,
    y_fusion,
    "-.",
    linewidth=2,
    label="Fusion"
)

# =====================================================
# START & GOAL
# =====================================================

plt.scatter(
    x_odom[0],
    y_odom[0],
    s=120,
    label="Start"
)

plt.scatter(
    x_odom[-1],
    y_odom[-1],
    s=120,
    label="Goal"
)

# =====================================================
# INFORMASI PERFORMA
# =====================================================

path_length = 0.0

for i in range(1, len(x_odom)):
    path_length += np.sqrt(
        (x_odom[i] - x_odom[i-1])**2 +
        (y_odom[i] - y_odom[i-1])**2
    )

total_time = time[-1] - time[0]

print("\n========== HASIL EVALUASI ==========")
print(f"Panjang Jalur : {path_length:.3f} m")
print(f"Waktu Tempuh  : {total_time:.3f} s")
print(f"Kecepatan Avg : {path_length/total_time:.3f} m/s")
print("====================================\n")

# =====================================================
# FORMAT
# =====================================================

plt.title("Trajectory Comparison (Odometry vs IMU vs Fusion)")
plt.xlabel("X (m)")
plt.ylabel("Y (m)")

plt.xlim(0, WIDTH * GRID_SIZE)
plt.ylim(0, HEIGHT * GRID_SIZE)

plt.legend()
plt.grid(False)

plt.show()