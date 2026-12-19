FROM osrf/ros:humble-desktop-jammy

SHELL ["/bin/bash", "-c"]

ENV DEBIAN_FRONTEND=noninteractive
ENV GZ_VERSION=harmonic

# Basic development tools
RUN apt-get update && apt-get install -y \
    git \
    curl \
    wget \
    ca-certificates \
    gnupg \
    lsb-release \
    build-essential \
    cmake \
    pkg-config \
    nano \
    python3-pip \
    python3-dev \
    python3-venv \
    python3-rosdep \
    python3-vcstool \
    python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*

# Graphics and debugging
RUN apt-get update && apt-get install -y \
    mesa-utils \
    libgl1-mesa-dri \
    libgl1 \
    x11-apps \
    && rm -rf /var/lib/apt/lists/*

# Gazebo repository
RUN curl -fsSL https://packages.osrfoundation.org/gazebo.gpg \
    -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable jammy main" \
    > /etc/apt/sources.list.d/gazebo-stable.list

# Gazebo Harmonic and ROS integration
RUN apt-get update && apt-get install -y \
    gz-harmonic \
    ros-humble-ros-gzharmonic \
    ros-humble-xacro \
    ros-humble-robot-state-publisher \
    ros-humble-joint-state-publisher \
    ros-humble-joint-state-publisher-gui \
    ros-humble-rviz2 \
    ros-humble-tf2-tools \
    && rm -rf /var/lib/apt/lists/*

# ArduPilot Gazebo plugin dependencies
RUN apt-get update && apt-get install -y \
    libgz-sim8-dev \
    rapidjson-dev \
    libopencv-dev \
    libgstreamer1.0-dev \
    libgstreamer-plugins-base1.0-dev \
    gstreamer1.0-plugins-bad \
    gstreamer1.0-libav \
    gstreamer1.0-gl \
    && rm -rf /var/lib/apt/lists/*

# Non-root development user
ARG USER_ID=1000
ARG GROUP_ID=1000

RUN groupadd -o -g ${GROUP_ID} developer \
    && useradd -o -m -u ${USER_ID} -g developer \
    -s /bin/bash developer

# ArduPilot SITL dependencies
RUN apt-get update && apt-get install -y \
    ccache \
    gawk \
    screen \
    xterm \
    gdb \
    libtool \
    libtool-bin \
    libxml2-dev \
    libxslt1-dev \
    libcsfml-dev \
    python-is-python3 \
    python3-pexpect \
    python3-setuptools \
    python3-numpy \
    python3-pyparsing \
    python3-psutil \
    python3-matplotlib \
    python3-serial \
    python3-scipy \
    python3-opencv \
    python3-wxgtk4.0 \
    python3-lxml \
    python3-pygame \
    python3-yaml \
    python3-future \
    python3-empy \
    python3-dev \
    && rm -rf /var/lib/apt/lists/*

# MAVProxy and ArduPilot Python dependencies
RUN python3 -m pip install --no-cache-dir \
    "numpy<2" \
    "empy==3.3.4" \
    pymavlink \
    MAVProxy \
    geocoder \
    ptyprocess \
    dronecan \
    intelhex \
    junitparser

USER developer

WORKDIR /workspace/ros2_ws

ENV PATH="/workspace/ros2_ws/3rdparty/ardupilot/Tools/autotest:/home/developer/.local/bin:${PATH}"

RUN echo 'source /opt/ros/humble/setup.bash' >> ~/.bashrc \
    && echo 'if [ -f /workspace/ros2_ws/install/setup.bash ]; then source /workspace/ros2_ws/install/setup.bash; fi' >> ~/.bashrc

CMD ["bash"]