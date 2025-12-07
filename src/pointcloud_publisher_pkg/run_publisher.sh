#!/bin/bash
# ודא שהסביבה של ROS 2 נטענת
source /opt/ros/jazzy/setup.bash

# ודא שהחבילות שלנו נטענות
source /app/install/setup.bash

# הרץ את הצומת
exec ros2 run pointcloud_publisher_pkg pointcloud_publisher_node