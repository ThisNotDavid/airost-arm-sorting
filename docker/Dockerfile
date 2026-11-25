FROM osrf/ros:lyrical-desktop-full

ARG USERNAME=david
ARG USER_UID=1000
ARG USER_GID=1000
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get upgrade -y && apt-get install -y --no-install-recommends \
      ros-lyrical-moveit \
      ros-lyrical-moveit-resources-panda-moveit-config \
      ros-lyrical-ros-gz \
      ros-lyrical-gz-ros2-control \
      ros-lyrical-ros2-control \
      ros-lyrical-ros2-controllers \
      ros-lyrical-xacro \
      ros-lyrical-joint-state-publisher-gui \
      ros-lyrical-rqt-joint-trajectory-controller \
      ros-lyrical-cv-bridge \
      ros-lyrical-vision-opencv \
      python3-opencv \
      python3-colcon-common-extensions \
      python3-pip \
      git nano sudo mesa-utils \
    && rm -rf /var/lib/apt/lists/*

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
