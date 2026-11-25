# AIROST 26/27 ROS track: ROS 2 Lyrical + MoveIt 2 + Gazebo Jetty + OpenCV
# Lyrical is the current LTS (to May 2031) and runs on Ubuntu 26.04, the same as the host
FROM osrf/ros:lyrical-desktop-full

ARG USERNAME=david
ARG USER_UID=1000
ARG USER_GID=1000
ENV DEBIAN_FRONTEND=noninteractive

# upgrade first: the base image lags the ROS apt sync, and mixing its packages with newer ones
# breaks typesupport (undefined symbol has_buffer_fields_service_msgs__msg__ServiceEventInfo)
RUN apt-get update && apt-get upgrade -y && apt-get install -y --no-install-recommends \
      # motion planning
      ros-lyrical-moveit \
      ros-lyrical-moveit-resources-panda-moveit-config \
      # simulation (Gazebo Jetty through ros_gz)
      ros-lyrical-ros-gz \
      ros-lyrical-gz-ros2-control \
      ros-lyrical-ros2-control \
      ros-lyrical-ros2-controllers \
      # URDF tooling + teleop GUIs
      ros-lyrical-xacro \
      ros-lyrical-joint-state-publisher-gui \
      ros-lyrical-rqt-joint-trajectory-controller \
      # vision (colour detection, optional ArUco/QR)
      ros-lyrical-cv-bridge \
      ros-lyrical-vision-opencv \
      python3-opencv \
      # build + misc
      python3-colcon-common-extensions \
      python3-pip \
      git nano sudo mesa-utils \
    && rm -rf /var/lib/apt/lists/*

# Ubuntu 24.04+ images ship an "ubuntu" user with UID 1000, which would clash with ours.
RUN (userdel -r ubuntu 2>/dev/null || true) \
 && groupadd --gid ${USER_GID} ${USERNAME} \
 && useradd -m -s /bin/bash --uid ${USER_UID} --gid ${USER_GID} ${USERNAME} \
 && echo "${USERNAME} ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME}

USER ${USERNAME}
WORKDIR /home/${USERNAME}/ws

RUN echo 'source /opt/ros/lyrical/setup.bash' >> ~/.bashrc \
 && echo '[ -f ~/ws/install/setup.bash ] && source ~/ws/install/setup.bash' >> ~/.bashrc \
 && rosdep update

CMD ["bash"]
