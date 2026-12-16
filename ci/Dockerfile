FROM ros:jazzy-ros-base
SHELL ["/bin/bash", "-eo", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive
WORKDIR /deps
COPY . .
RUN test "$(dpkg --print-architecture)" = arm64 && test "$ROS_DISTRO" = jazzy && \
    apt-get -o Acquire::Retries=3 update && \
    apt-get -o Acquire::Retries=3 install -y --no-install-recommends \
        build-essential libopencv-dev libopencv-contrib-dev libgeographiclib-dev \
        geographiclib-tools nodejs python3-colcon-common-extensions python3-rosdep \
        python3-pytest shellcheck ros-jazzy-mavros ros-jazzy-mavros-extras && \
    source /opt/ros/jazzy/setup.bash && \
    { test -f /etc/ros/rosdep/sources.list.d/20-default.list || rosdep init; } && \
    rosdep update --rosdistro jazzy && \
    rosdep install --from-paths ws/src --ignore-src --rosdistro jazzy -y && \
    bash install-deb.sh rmw && \
    ros2 run mavros install_geographiclib_datasets.sh && \
    test -s /usr/share/GeographicLib/geoids/egm96-5.pgm
WORKDIR /
