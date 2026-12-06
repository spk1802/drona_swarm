ARG ROS_DISTRO=humble

FROM ros:${ROS_DISTRO}-ros-base-jammy AS base
ARG ROS_DISTRO
ARG DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=${ROS_DISTRO} \
    LANG=C.UTF-8 LC_ALL=C.UTF-8 \
    PYTHONUNBUFFERED=1 \
    PIP_NO_CACHE_DIR=1 \
    PIP_DISABLE_PIP_VERSION_CHECK=1 \
    PIP_DEFAULT_TIMEOUT=120 \
    PIP_RETRIES=10

RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-pip python3-colcon-common-extensions python3-rosdep \
        git iputils-ping net-tools iproute2 netcat-openbsd tcpdump \
        v4l-utils \
        ros-${ROS_DISTRO}-rmw-cyclonedds-cpp \
        ros-${ROS_DISTRO}-rosidl-default-generators \
        ros-${ROS_DISTRO}-tf2-ros ros-${ROS_DISTRO}-tf-transformations \
        ros-${ROS_DISTRO}-rosbag2-storage-mcap \
    && rm -rf /var/lib/apt/lists/*

COPY docker/requirements-base.txt docker/constraints.txt /tmp/req/
RUN python3 -m pip install -c /tmp/req/constraints.txt -r /tmp/req/requirements-base.txt

ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    ROS_DOMAIN_ID=42

LABEL org.opencontainers.image.source=https://github.com/pluto-swarm-26/drona_swarm

ARG USERNAME=dev
ARG USER_UID=1000
ARG USER_GID=1000
RUN (getent passwd ${USER_UID} | cut -d: -f1 | xargs -r userdel -r 2>/dev/null || true) \
 && (getent group ${USER_GID} >/dev/null || groupadd --gid ${USER_GID} ${USERNAME}) \
 && useradd --uid ${USER_UID} --gid ${USER_GID} -m -s /bin/bash ${USERNAME} \
 && usermod -aG video,dialout ${USERNAME}

COPY docker/ros_entrypoint.sh /ros_entrypoint.sh
RUN chmod +x /ros_entrypoint.sh
ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["bash"]

FROM base AS dev
ARG DEBIAN_FRONTEND=noninteractive
ARG USERNAME=dev

RUN apt-get update && apt-get install -y --no-install-recommends sudo \
 && echo "${USERNAME} ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME} \
 && chmod 0440 /etc/sudoers.d/${USERNAME} \
 && rm -rf /var/lib/apt/lists/*

ARG INSTALL_GAZEBO=yes

RUN ARCH=$(dpkg --print-architecture); \
    echo "dev image: arch=$ARCH INSTALL_GAZEBO=$INSTALL_GAZEBO"; \
    echo "$INSTALL_GAZEBO" > /etc/install_gazebo; \
    if [ "$INSTALL_GAZEBO" = "yes" ]; then \
        apt-get update && apt-get install -y --no-install-recommends curl gnupg lsb-release \
        && curl -fsSL https://packages.osrfoundation.org/gazebo.gpg -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
        && echo "deb [arch=$ARCH signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable jammy main" \
               > /etc/apt/sources.list.d/gazebo-stable.list \
        && rm -rf /var/lib/apt/lists/*; \
    fi

RUN apt-get update \
 && PKGS="ros-${ROS_DISTRO}-desktop \
        ros-${ROS_DISTRO}-vision-opencv \
        ros-${ROS_DISTRO}-teleop-twist-keyboard \
        ros-${ROS_DISTRO}-cv-bridge ros-${ROS_DISTRO}-image-transport \
        ros-${ROS_DISTRO}-usb-cam ros-${ROS_DISTRO}-camera-calibration \
        ros-${ROS_DISTRO}-plotjuggler-ros \
        mesa-utils x11-apps x11-utils libgl1 libegl1 \
        python3-evdev \
        gdb vim nano less tmux bash-completion" \
 && if [ "$(cat /etc/install_gazebo)" = "yes" ]; then \
        PKGS="$PKGS gz-harmonic ros-${ROS_DISTRO}-ros-gzharmonic ros-${ROS_DISTRO}-actuator-msgs"; \
    fi \
 && apt-get install -y --no-install-recommends $PKGS \
 && rm -rf /var/lib/apt/lists/*

COPY docker/requirements-dev.txt /tmp/req/
RUN python3 -m pip install -c /tmp/req/constraints.txt -r /tmp/req/requirements-dev.txt

ENV ROS_LOCALHOST_ONLY=1

RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-${ROS_DISTRO}-realsense2-camera \
        ros-${ROS_DISTRO}-realsense2-description \
        ros-${ROS_DISTRO}-realsense2-camera-msgs \
        usbutils \
    && rm -rf /var/lib/apt/lists/*

USER ${USERNAME}
WORKDIR /ws
ENV GZ_SIM_RESOURCE_PATH=/ws/src/drona_swarm/sim/models:/ws/src/drona_swarm/world_setup/drona_models
RUN mkdir -p ~/.gz \
 && echo 'source /opt/ros/humble/setup.bash; [ -f /ws/install/setup.bash ] && source /ws/install/setup.bash' >> ~/.bashrc \
 && echo 'PS1="\[\e[1;32m\](docker-humble)\[\e[0m\] \u:\w\$ "' >> ~/.bashrc \
 && echo 'alias cb="cd /ws && colcon build --symlink-install && source install/setup.bash"' >> ~/.bashrc

FROM base AS deploy
ARG DEBIAN_FRONTEND=noninteractive
ARG USERNAME=dev
ARG PLUTO_REPO=https://github.com/DronaAviation/pluto_ros2_package.git
ARG PLUTO_REF=main
ARG ROSDEP_SKIP_KEYS="ros_gz_sim ros_gz_bridge ros_gz_image gz-sim8 gz-harmonic"

COPY docker/requirements-deploy.txt /tmp/req/
RUN python3 -m pip install -c /tmp/req/constraints.txt -r /tmp/req/requirements-deploy.txt

WORKDIR /ws
COPY --chown=${USERNAME}:${USERNAME} . /ws/src/drona_swarm

RUN mkdir -p /ws/src/pluto_ros2_package \
 && git -C /ws/src/pluto_ros2_package init -q \
 && git -C /ws/src/pluto_ros2_package remote add origin ${PLUTO_REPO} \
 && git -C /ws/src/pluto_ros2_package fetch --depth 1 origin ${PLUTO_REF} \
 && git -C /ws/src/pluto_ros2_package checkout -q FETCH_HEAD \
 && rm -rf /ws/src/pluto_ros2_package/.git

RUN (rosdep init 2>/dev/null || true) \
 && rosdep update --rosdistro ${ROS_DISTRO} \
 && apt-get update \
 && rosdep install --from-paths /ws/src --ignore-src -y --rosdistro ${ROS_DISTRO} \
        --skip-keys "${ROSDEP_SKIP_KEYS}" \
 && rm -rf /var/lib/apt/lists/* /root/.ros/rosdep

RUN chown -R ${USERNAME}:${USERNAME} /ws
USER ${USERNAME}
RUN . /opt/ros/${ROS_DISTRO}/setup.sh \
 && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release \
 && rm -rf build log

CMD ["bash", "-c", ". /opt/ros/${ROS_DISTRO}/setup.bash && . /ws/install/setup.bash && exec ros2 launch swarm_bringup hardware.launch.py"]