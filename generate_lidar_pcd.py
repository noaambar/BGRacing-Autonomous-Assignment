import numpy as np
import os

np.random.seed(42)

OUTPUT_PATH = os.path.join("data", "lidar_scan.pcd")
os.makedirs("data", exist_ok=True)

N_GROUND = 14000
x_ground = np.random.uniform(0.0, 40.0, size=N_GROUND)
y_ground = np.random.uniform(-12.0, 12.0, size=N_GROUND)
z_ground = np.random.normal(loc=0.0, scale=0.01, size=N_GROUND)

ground = np.stack([x_ground, y_ground, z_ground], axis=1)


def make_pillar(cx, cy, base_z=0.0, height=4.5, radius=0.5, n_points=2500):
    r = radius * np.sqrt(np.random.rand(n_points))
    theta = 2 * np.pi * np.random.rand(n_points)

    x = cx + r * np.cos(theta)
    y = cy + r * np.sin(theta)
    z = base_z + np.random.uniform(0.2, height, size=n_points)

    return np.stack([x, y, z], axis=1)


def make_wall(x_min, x_max, y_center, thickness=0.5, base_z=0.0, height=2.8, n_points=4500):
    x = np.random.uniform(x_min, x_max, size=n_points)
    y = np.random.uniform(y_center - thickness/2, y_center + thickness/2, size=n_points)
    z = base_z + np.random.uniform(0.2, height, size=n_points)

    return np.stack([x, y, z], axis=1)


def make_box(cx, cy, cz, sx, sy, sz, n_points=2500):
    x = np.random.uniform(cx - sx/2, cx + sx/2, size=n_points)
    y = np.random.uniform(cy - sy/2, cy + sy/2, size=n_points)
    z = np.random.uniform(cz - sz/2, cz + sz/2, size=n_points)
    return np.stack([x, y, z], axis=1)


obstacles = []

obstacles.append(make_pillar(9.0,  -2.0))
obstacles.append(make_pillar(22.0,  3.0))
obstacles.append(make_pillar(33.0, -5.0))

obstacles.append(make_wall(x_min=14.0, x_max=36.0, y_center=8.5))

obstacles.append(make_box(cx=24.0, cy=0.0, cz=1.2, sx=10.0, sy=2.0, sz=2.0))

obstacles = np.vstack(obstacles)


N_NOISE = 120
x_noise = np.random.uniform(5.0, 35.0, size=N_NOISE)
y_noise = np.random.uniform(-10.0, 10.0, size=N_NOISE)
z_noise = np.random.uniform(0.6, 2.2, size=N_NOISE)
noise = np.stack([x_noise, y_noise, z_noise], axis=1)

points = np.vstack([ground, obstacles, noise])
np.random.shuffle(points)

num_points = points.shape[0]
print(f"Generated synthetic LiDAR cloud with {num_points} points")

with open(OUTPUT_PATH, "w") as f:
    f.write("# .PCD v0.7 - Point Cloud Data file\n")
    f.write("VERSION 0.7\n")
    f.write("FIELDS x y z\n")
    f.write("SIZE 4 4 4\n")
    f.write("TYPE F F F\n")
    f.write("COUNT 1 1 1\n")
    f.write(f"WIDTH {num_points}\n")
    f.write("HEIGHT 1\n")
    f.write("VIEWPOINT 0 0 0 1 0 0 0\n")
    f.write(f"POINTS {num_points}\n")
    f.write("DATA ascii\n")
    for p in points:
        f.write(f"{p[0]:.4f} {p[1]:.4f} {p[2]:.4f}\n")

print(f"Saved PCD to {OUTPUT_PATH}")
