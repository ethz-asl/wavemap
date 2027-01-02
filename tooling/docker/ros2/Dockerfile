ARG ROS_DISTRO=jazzy

# hadolint ignore=DL3006
FROM ros:${ROS_DISTRO}-ros-base

WORKDIR /root/colcon_ws
COPY . src/wavemap

# Install the dependencies, and RViz to view maps
# hadolint ignore=DL3008
RUN apt-get update && \
    apt-get install -q -y --no-install-recommends "ros-${ROS_DISTRO}-rviz2" && \
    rosdep update && \
    rosdep install --from-paths src --ignore-src -q -y && \
    rm -rf /var/lib/apt/lists/*

# Build the packages
RUN . "/opt/ros/${ROS_DISTRO}/setup.sh" && \
    colcon build --packages-up-to wavemap_all \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF && \
    rm -rf build log

# Load the workspace when a container is started
RUN sed --in-place \
      "s|^source .*|source \"$PWD/install/setup.bash\" --|" /ros_entrypoint.sh
