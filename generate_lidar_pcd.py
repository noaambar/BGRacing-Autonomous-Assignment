import numpy as np
import os

OUTPUT_PATH = os.path.join("data", "lidar_scan.pcd")
N_GROUND = 9000
x_ground = np.random.uniform(0.0, 40.0, size=N_GROUND)
y_ground = np.random.uniform(-10.0, 10.0, size=N_GROUND)
z_ground = np.random.normal(loc=0.0, scale=0.03, size=N_GROUND)  

ground = np.stack([x_ground, y_ground, z_ground], axis=1)


def make_pillar(center_x, center_y,
                base_z=0.0, height=4.0,
                radius=0.7, n_points=1200):
    """
    Cylindrical obstacle (like a pole / cone cluster).
    """
    r = radius * np.sqrt(np.random.rand(n_points))
    theta = 2 * np.pi * np.random.rand(n_points)

    x = center_x + r * np.cos(theta)
    y = center_y + r * np.sin(theta)
    z = base_z + 0.5 + np.random.uniform(0.0, height, size=n_points)

    return np.stack([x, y, z], axis=1)


def make_wall(x_min, x_max,
              y_center,
              thickness=0.7,
              base_z=0.0,
              height=3.0,
              n_points=2500):
    """
    Rectangular "wall" or barrier along X.
    """
    x = np.random.uniform(x_min, x_max, size=n_points)
    y = np.random.uniform(y_center - thickness / 2.0,
                          y_center + thickness / 2.0,
                          size=n_points)
    z = base_z + 0.3 + np.random.uniform(0.0, height, size=n_points)
    return np.stack([x, y, z], axis=1)


obstacles_list = []
obstacles_list.append(make_pillar(10.0,  0.0))   
obstacles_list.append(make_pillar(22.0, -3.0))   
obstacles_list.append(make_pillar(32.0,  4.0))   

obstacles_list.append(make_wall(x_min=15.0, x_max=35.0, y_center=8.0))

N_NOISE = 800
x_noise = np.random.uniform(5.0, 35.0, size=N_NOISE)
y_noise = np.random.uniform(-8.0, 8.0, size=N_NOISE)
z_noise = np.random.uniform(1.5, 4.0, size=N_NOISE)
noise = np.stack([x_noise, y_noise, z_noise], axis=1)
obstacles_list.append(noise)

obstacles = np.vstack(obstacles_list)

points = np.vstack([ground, obstacles])

np.random.shuffle(points)

num_points = points.shape[0]

print(f"Generated synthetic LiDAR cloud with {num_points} points")
os.makedirs("data", exist_ok=True)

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
