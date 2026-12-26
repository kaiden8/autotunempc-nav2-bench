# ROS 2 Humble + Ignition Fortress + Nav2 + acados for Suite 1 (TurtleBot 4).
# SIMULATION ONLY. This image is not a hardware target.
FROM osrf/ros:humble-desktop

SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=humble
ENV ACADOS_SOURCE_DIR=/opt/acados
ENV LD_LIBRARY_PATH=/opt/acados/lib
ENV IGN_GAZEBO_HEADLESS=1
ENV LIBGL_ALWAYS_SOFTWARE=1
ENV QT_QPA_PLATFORM=offscreen
ENV PYTHONUNBUFFERED=1

RUN apt-get update && apt-get install -y --no-install-recommends \
      python-is-python3 \
      python3-pip \
      python3-packaging \
      python3-numpy \
      python3-yaml \
      python3-psutil \
      git \
      cmake \
      build-essential \
      pkg-config \
      liblapack-dev \
      libblas-dev \
      libeigen3-dev \
      wget \
      curl \
      ca-certificates \
      gnupg \
      lsb-release \
      xvfb \
      mesa-utils \
      ros-humble-navigation2 \
      ros-humble-nav2-bringup \
      ros-humble-nav2-mppi-controller \
      ros-humble-nav2-regulated-pure-pursuit-controller \
      ros-humble-turtlebot4-simulator \
      ros-humble-turtlebot4-navigation \
      ros-humble-irobot-create-nodes \
      ros-humble-ros-gz \
    && rm -rf /var/lib/apt/lists/*

# Humble's distro packaging is too old for current acados_template / CMake helpers.
RUN python3 -m pip install --no-cache-dir --ignore-installed "packaging>=24.0" \
    && python3 -m pip install --no-cache-dir "numpy<2" casadi scipy pyyaml psutil

# Pin acados v0.5.5: later acados_template releases require Python >= 3.11,
# which ROS 2 Humble (Python 3.10) does not provide.
RUN git clone --recursive --branch v0.5.5 --depth 1 https://github.com/acados/acados.git /opt/acados \
    && cmake -S /opt/acados -B /opt/acados/build \
         -DACADOS_WITH_QPOASES=ON \
         -DCMAKE_BUILD_TYPE=Release \
         -DACADOS_INSTALL_DIR=/opt/acados \
    && cmake --build /opt/acados/build --target install -j"$(nproc)" \
    && python3 -m pip install --no-cache-dir /opt/acados/interfaces/acados_template \
    && mkdir -p /opt/acados/bin \
    && python3 -c "from acados_template.utils import get_tera; get_tera(force_download=True)" \
    && test -x /opt/acados/bin/t_renderer

RUN printf '%s\n' \
      'source /opt/ros/humble/setup.bash' \
      'export ACADOS_SOURCE_DIR=/opt/acados' \
      'export LD_LIBRARY_PATH=/opt/acados/lib:${LD_LIBRARY_PATH}' \
      'export IGN_GAZEBO_HEADLESS=1' \
      'export LIBGL_ALWAYS_SOFTWARE=1' \
      'export QT_QPA_PLATFORM=offscreen' \
      >> /etc/bash.bashrc

WORKDIR /bench
CMD ["bash"]
