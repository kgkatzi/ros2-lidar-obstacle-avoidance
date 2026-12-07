# Development image: ROS 2 Humble (Ubuntu 22.04) + Gazebo Fortress (via ros_gz) + RViz2 + test tooling.
# The source code is NOT copied in: the repository is bind-mounted at /ws (see docker-compose.yml),
# so the image only contains dependencies and rebuilds rarely.
#
# Base: official Docker Official Image "ros:humble-ros-base-jammy" (ships colcon, build-essential,
# git, rosdep and the ROS apt repository). ros-humble-ros-gz-* are the Gazebo FORTRESS bindings.
FROM ros:humble-ros-base-jammy

ENV DEBIAN_FRONTEND=noninteractive

# One layer, no recommended packages, apt lists removed in the same layer to keep the image small.
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-humble-ros-gz-sim \
      ros-humble-ros-gz-bridge \
      ros-humble-rviz2 \
      ros-humble-robot-state-publisher \
      ros-humble-tf2-ros \
      ros-humble-rosidl-default-generators \
      ros-humble-rosidl-default-runtime \
      ros-humble-ament-cmake-gtest \
      ros-humble-ament-cmake-pytest \
      ros-humble-gtest-vendor \
      ros-humble-launch-testing \
      ros-humble-launch-testing-ament-cmake \
      ros-humble-launch-testing-ros \
      python3-pytest \
      python3-yaml \
      libgl1-mesa-dri \
      mesa-utils \
      libxcb-xinerama0 \
      libxkbcommon-x11-0 \
      fonts-dejavu-core \
      procps \
    && rm -rf /var/lib/apt/lists/*

# Non-root user whose UID/GID match the host user, so files created in the bind-mounted
# workspace (build/, install/, log/) are owned by you, not by root.
ARG USER_UID=1000
ARG USER_GID=1000
RUN groupadd --gid ${USER_GID} dev \
    && useradd --uid ${USER_UID} --gid ${USER_GID} --create-home --shell /bin/bash dev \
    && echo 'source /opt/ros/humble/setup.bash' >> /home/dev/.bashrc \
    && echo '[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash' >> /home/dev/.bashrc

COPY docker/entrypoint.sh /ar_entrypoint.sh
RUN chmod 0755 /ar_entrypoint.sh

ENV QT_X11_NO_MITSHM=1
WORKDIR /ws
USER dev
ENTRYPOINT ["/ar_entrypoint.sh"]
CMD ["bash"]
