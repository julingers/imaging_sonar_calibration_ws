# Ubuntu 20.04 / ROS Noetic, fixed official linux/amd64 base image.
FROM ros:noetic-ros-base-focal@sha256:4f01fa743be43da0e14ddf2ac29b5118d9c0eb4057c9761c13303b8a52fa9c4f

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    build-essential cmake \
    python3-cycler python3-matplotlib python3-numpy python3-opencv \
    python3-pyqt5 python3-scipy python3-yaml \
    ros-noetic-cv-bridge ros-noetic-genmypy ros-noetic-image-geometry \
    ros-noetic-rosbag-migration-rule ros-noetic-tf \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace
COPY src/ src/
COPY README.md LICENSE.txt ./
RUN source /opt/ros/noetic/setup.bash && \
    catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python3 -j4

ENTRYPOINT ["/bin/bash", "-c", "source /opt/ros/noetic/setup.bash --extend && source /workspace/devel/setup.bash --extend && exec \"$@\"", "--"]
CMD ["bash"]
