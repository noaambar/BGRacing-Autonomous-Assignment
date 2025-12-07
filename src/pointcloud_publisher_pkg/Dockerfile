FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive

RUN apt update && \
    apt install -y \
        libtbb-dev \
        libglew-dev \
        python3-pip \
        python3-colcon-common-extensions && \
    pip install --break-system-packages \
        numpy \
        open3d \
        matplotlib && \
    rm -rf /var/lib/apt/lists/*

WORKDIR /app
COPY . /app

RUN chmod +x src/pointcloud_publisher_pkg/pointcloud_publisher_pkg/publisher_node.py

RUN bash -c "source /opt/ros/jazzy/setup.bash && colcon build"

CMD ["/bin/bash"]
