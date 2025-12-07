
source /opt/ros/jazzy/setup.bash

source /app/install/setup.bash

echo "ROS Environment and Workspace sourced. Starting Nodes..."

ros2 run obstacle_detector_pkg obstacle_detector_node &
ros2 run pointcloud_publisher_pkg pointcloud_publisher_node

wait