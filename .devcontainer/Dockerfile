# ===============================
# Base: Full ROS 2 Desktop
# ===============================
ARG ROS_DISTRO=humble
FROM ros:${ROS_DISTRO}

# ===============================
# Arguments
# ===============================
ARG USERNAME=siddharthbhurat
ARG USER_UID=1000
ARG USER_GID=1000

# ===============================
# System setup
# ===============================
ENV DEBIAN_FRONTEND=noninteractive
ENV SHELL=/bin/bash

# ===============================
# Update package lists
# ===============================
RUN apt-get update && apt-get upgrade -y

# ===============================
# Core dev tools
# ===============================
RUN apt-get install -y \
    sudo \
    git \
    curl \
    wget \
    vim \
    tmux \
    build-essential \
    cmake \
    python3-pip \
    python3-colcon-common-extensions \
    python3-vcstool \
    python3-rosdep \
    python3-argcomplete

# ===============================
# ROS 2 simulation & navigation
# ===============================
RUN apt-get install -y \
    gazebo \
    ros-${ROS_DISTRO}-gazebo-ros-pkgs \
    ros-${ROS_DISTRO}-gazebo-ros2-control \
    ros-${ROS_DISTRO}-ros2-control \
    ros-${ROS_DISTRO}-ros2-controllers \
    ros-${ROS_DISTRO}-diff-drive-controller \
    ros-${ROS_DISTRO}-joint-state-publisher-gui \
    ros-${ROS_DISTRO}-robot-state-publisher \
    ros-${ROS_DISTRO}-xacro \
    ros-${ROS_DISTRO}-nav2-bringup \
    ros-${ROS_DISTRO}-slam-toolbox \
    ros-${ROS_DISTRO}-rviz2 \
    ros-${ROS_DISTRO}-rqt \
    ros-${ROS_DISTRO}-rqt-common-plugins

# ===============================
# Create non-root user
# ===============================
RUN groupadd --gid ${USER_GID} ${USERNAME} \
    && useradd --uid ${USER_UID} --gid ${USER_GID} -m ${USERNAME} \
    && echo "${USERNAME} ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME} \
    && chmod 0440 /etc/sudoers.d/${USERNAME}

# ===============================
# ROS dependencies (as non-root user)
# ===============================
USER ${USERNAME}
RUN rosdep update

# ===============================
# Setup workspace
# ===============================
USER root

RUN mkdir -p /home/ws/src \
    && chown -R ${USERNAME}:${USERNAME} /home/ws

# Switch back to non-root user
USER ${USERNAME}

WORKDIR /home/ws

# ===============================
# Source ROS automatically
# ===============================
RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> ~/.bashrc
RUN echo "if [ -f /home/ws/install/setup.bash ]; then source /home/ws/install/setup.bash; fi" >> ~/.bashrc

CMD ["/bin/bash"]