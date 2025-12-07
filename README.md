# LiDAR Ground & Obstacle Segmentation Pipeline
BGRacing Autonomous Department – Home Assignment  


## 1. Project Overview
This project implements a simple **data processing pipeline** using **two Docker containers** and **two ROS2 Jazzy nodes**.

The system:
1. Loads a LiDAR point cloud file (`.pcd`)
2. Publishes it through a ROS2 topic
3. Performs ground vs. obstacle segmentation using RANSAC
4. Saves the resulting segmented visualization as a PNG file

The project is fully reproducible using Docker Compose.

---

## 2. Dataset
A synthetic LiDAR point cloud was generated (`data/lidar_scan.pcd`).  
It contains:
- A ground plane  
- Several elevated obstacle structures  
- Small noise perturbations  

Format: **PCD (ASCII)**  
Generated using: `generate_lidar_pcd.py`

---

## 3. System Architecture

Publisher → `/raw_pointcloud` → Detector

Topics:
- `/raw_pointcloud`  
- `/ground_pointcloud`  
- `/obstacle_pointcloud`

Final visualization is saved to:

results/segmentation_result.png

---

## 4. How to Run

### Step 1 - Generate the dataset

python3 generate_lidar_pcd.py


### Step 2 - Build and run the pipeline

docker compose up --build


### Step 3 - View results

results/segmentation_result.png

---

## 5. Reproducibility
The entire project is containerized.  
To reproduce:

git clone <repo>
cd BGRacing-Autonomous-Assignment
python3 generate_lidar_pcd.py
docker compose up --build


No additional dependencies are required outside Docker.


