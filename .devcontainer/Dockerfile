FROM humble_classic_ws-ros:latest

RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-$ROS_DISTRO-ros2-control \
    ros-$ROS_DISTRO-ros2-controllers \
    ros-$ROS_DISTRO-gazebo-ros2-control \
    ros-$ROS_DISTRO-rqt-tf-tree \
    ros-$ROS_DISTRO-joint-state-publisher-gui \
    ros-${ROS_DISTRO}-gazebo-ros-pkgs \
    ros-${ROS_DISTRO}-gazebo-plugins \
    python3-colcon-clean \
  && rm -rf /var/lib/apt/lists

  # RUN apt-get update && apt-get install -y --no-install-recommends \
  #   ros-humble-navigation2 \
  #   ros-humble-nav2-bringup \
  #   ros-humble-slam-toolbox \
  # && rm -rf /var/lib/apt/lists