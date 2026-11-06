# AIROST 26/27 ROS track: ROS 2 Humble + MoveIt 2 + Gazebo Classic + OpenCV
# Matches the brief's Ubuntu 22.04 target, runs on any host Ubuntu (incl. 26.10)
FROM osrf/ros:humble-desktop-full

ARG USERNAME=david
ARG USER_UID=1000
ARG USER_GID=1000
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
      # motion planning
      ros-humble-moveit \
      ros-humble-moveit-resources-panda-moveit-config \
      # simulation (Gazebo Classic 11, what sw2urdf-style tutorials use)
      ros-humble-gazebo-ros-pkgs \
      ros-humble-gazebo-ros2-control \
      ros-humble-ros2-control \
      ros-humble-ros2-controllers \
      # URDF tooling + teleop GUIs
      ros-humble-xacro \
      ros-humble-joint-state-publisher-gui \
      ros-humble-rqt-joint-trajectory-controller \
      # vision (colour detection, optional ArUco/QR)
      ros-humble-cv-bridge \
      ros-humble-vision-opencv \
      python3-opencv \
      # build + misc
      python3-colcon-common-extensions \
      python3-pip \
      git nano sudo mesa-utils \
    && rm -rf /var/lib/apt/lists/*

# The NVIDIA runtime adds the host's GPU device group (GID 989 on the dev laptop)
# to the container. Give it a name so bash doesn't warn "cannot find name for group ID".
ARG HOST_GPU_GID=989
RUN (getent group ${HOST_GPU_GID} || groupadd --gid ${HOST_GPU_GID} hostgpu) \
 && groupadd --gid ${USER_GID} ${USERNAME} \
 && useradd -m -s /bin/bash --uid ${USER_UID} --gid ${USER_GID} ${USERNAME} \
 && echo "${USERNAME} ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME}

USER ${USERNAME}
WORKDIR /home/${USERNAME}/ws

RUN echo 'source /opt/ros/humble/setup.bash' >> ~/.bashrc \
 && echo 'source /usr/share/gazebo/setup.sh' >> ~/.bashrc \
 && echo '[ -f ~/ws/install/setup.bash ] && source ~/ws/install/setup.bash' >> ~/.bashrc \
 && rosdep update

CMD ["bash"]
