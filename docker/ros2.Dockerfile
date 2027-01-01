ARG ROS_DISTRO=jazzy
FROM ros:${ROS_DISTRO}-ros-base
ARG PRISM_APT_MIRROR=tsinghua

ARG ROS_DISTRO
ENV ROS_DISTRO=${ROS_DISTRO}
SHELL ["/bin/bash", "-c"]

COPY docker/use_tsinghua_mirrors.sh /usr/local/bin/prism-use-tsinghua-mirrors
RUN bash /usr/local/bin/prism-use-tsinghua-mirrors

# Rolling's testing repository can be newer than the ros-base image. Keep its
# generated Python interfaces and rosidl_generator_py on the same snapshot.
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
      build-essential \
      libssl-dev \
      libusb-1.0-0-dev \
      libjpeg-dev libzstd-dev \
      pkg-config \
    && ros_options=(--no-install-recommends) \
    && if [[ "$ROS_DISTRO" == rolling ]]; then ros_options+=(--no-upgrade); fi \
    && DEBIAN_FRONTEND=noninteractive apt-get install -y "${ros_options[@]}" \
      ros-${ROS_DISTRO}-diagnostic-msgs \
      ros-${ROS_DISTRO}-builtin-interfaces \
      ros-${ROS_DISTRO}-launch-ros \
      ros-${ROS_DISTRO}-rosidl-default-generators \
      ros-${ROS_DISTRO}-rosidl-default-runtime \
      ros-${ROS_DISTRO}-sensor-msgs \
      ros-${ROS_DISTRO}-std-msgs \
    && rm -rf /var/lib/apt/lists/*

COPY --from=prism_sdk . /opt/prism-sdk

COPY . /opt/src/prism-ros-adapter
RUN source /opt/ros/${ROS_DISTRO}/setup.bash \
    && cd /opt/src/prism-ros-adapter/ros2_ws \
    && colcon build --merge-install \
         --install-base /opt/prism-ros2 \
         --cmake-args \
           -DCMAKE_BUILD_TYPE=Release \
           -DPrismUsbSdk_DIR=/opt/prism-sdk/lib/cmake/PrismUsbSdk

COPY docker/entrypoint_ros2.sh /prism_entrypoint.sh
ENTRYPOINT ["/prism_entrypoint.sh"]
CMD ["ros2", "launch", "prism_ros_driver", "prism.launch.py"]
