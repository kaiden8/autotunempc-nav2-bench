# ROS 2 Jazzy + Gazebo Harmonic + Nav2 + acados + BARN Challenge (jackal_helper).
# SIMULATION ONLY. This image is not a hardware target.
FROM osrf/ros:jazzy-desktop

SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=jazzy
ENV ACADOS_SOURCE_DIR=/opt/acados
ENV LD_LIBRARY_PATH=/opt/acados/lib
ENV GZ_SIM_HEADLESS_RENDERING=1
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
      python3-catkin-pkg \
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
      ros-jazzy-navigation2 \
      ros-jazzy-nav2-bringup \
      ros-jazzy-nav2-mppi-controller \
      ros-jazzy-nav2-regulated-pure-pursuit-controller \
      ros-jazzy-ros-gz \
      ros-jazzy-ros-gz-sim \
      ros-jazzy-ros-gz-bridge \
    && rm -rf /var/lib/apt/lists/*

# Debian-owned packaging cannot be uninstalled; install a newer copy alongside it.
RUN python3 -m pip install --no-cache-dir --break-system-packages --ignore-installed "packaging>=24.0" \
    && python3 -m pip install --no-cache-dir --break-system-packages "numpy<2" casadi pyyaml psutil

# Clearpath Jackal simulator packages used by The-Barn-Challenge-Ros2.
RUN wget -q https://packages.clearpathrobotics.com/public.key -O /usr/share/keyrings/clearpath-archive-keyring.asc \
    && echo "deb [signed-by=/usr/share/keyrings/clearpath-archive-keyring.asc] https://packages.clearpathrobotics.com/stable/ubuntu noble main" \
         > /etc/apt/sources.list.d/clearpath-latest.list \
    && mkdir -p /etc/ros/rosdep/sources.list.d \
    && wget -q https://raw.githubusercontent.com/clearpathrobotics/public-rosdistro/master/rosdep/50-clearpath.list \
         -O /etc/ros/rosdep/sources.list.d/50-clearpath.list \
    && apt-get update \
    && apt-get install -y --no-install-recommends \
         ros-jazzy-clearpath-simulator \
         ros-jazzy-clearpath-nav2-demos \
         ros-jazzy-clearpath-msgs \
         ros-jazzy-clearpath-platform-msgs \
    && rm -rf /var/lib/apt/lists/*

# Pin v0.5.5 so acados_template stays compatible with NumPy 1.x on this image.
RUN git clone --recursive --branch v0.5.5 --depth 1 https://github.com/acados/acados.git /opt/acados \
    && cmake -S /opt/acados -B /opt/acados/build \
         -DACADOS_WITH_QPOASES=ON \
         -DCMAKE_BUILD_TYPE=Release \
         -DACADOS_INSTALL_DIR=/opt/acados \
    && cmake --build /opt/acados/build --target install -j"$(nproc)" \
    && python3 -m pip install --no-cache-dir --break-system-packages /opt/acados/interfaces/acados_template \
    && mkdir -p /opt/acados/bin \
    && python3 -c "from acados_template.utils import get_tera; get_tera(force_download=True)" \
    && test -x /opt/acados/bin/t_renderer

# Clone BARN, record the exact commit, install deps, and build jackal_helper.
# Scoring, worlds, and physics stay in the upstream tree.
RUN mkdir -p /opt/barn_ws/src \
    && git clone https://github.com/Saadmaghani/The-Barn-Challenge-Ros2.git /opt/barn_ws/src/The-Barn-Challenge-Ros2 \
    && git -C /opt/barn_ws/src/The-Barn-Challenge-Ros2 rev-parse HEAD | tee /opt/barn_ws/BARN_COMMIT \
    && python3 /opt/barn_ws/src/The-Barn-Challenge-Ros2/gz_harmonic_world_patcher.py || true \
    && source /opt/ros/jazzy/setup.bash \
    && (rosdep init || true) \
    && mkdir -p /etc/ros/rosdep/sources.list.d \
    && wget -q https://raw.githubusercontent.com/clearpathrobotics/public-rosdistro/master/rosdep/50-clearpath.list \
         -O /etc/ros/rosdep/sources.list.d/50-clearpath.list \
    && rosdep update --rosdistro jazzy \
    && cd /opt/barn_ws \
    && rosdep install -y --from-paths src --ignore-src --rosdistro jazzy \
    && colcon build --symlink-install

RUN printf '%s\n' \
      'source /opt/ros/jazzy/setup.bash' \
      'if [ -f /opt/barn_ws/install/setup.bash ]; then source /opt/barn_ws/install/setup.bash; fi' \
      'export ACADOS_SOURCE_DIR=/opt/acados' \
      'export LD_LIBRARY_PATH=/opt/acados/lib:${LD_LIBRARY_PATH}' \
      'export GZ_SIM_HEADLESS_RENDERING=1' \
      'export LIBGL_ALWAYS_SOFTWARE=1' \
      'export QT_QPA_PLATFORM=offscreen' \
      >> /etc/bash.bashrc

WORKDIR /bench
CMD ["bash"]
