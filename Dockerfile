# AvoidBench (ICRA 2023) - headless Docker replication
#
# Workspace: this repository (ROS Noetic) + the authors' Agile-Autonomy integration
# (github.com/NPU-yuhang/agile_autonomy, with its released checkpoint ckpt-62) + the authors'
# prebuilt Unity player (release v0.0.3 of this repository; no Unity editor or account needed).
#
# Build:  docker build --build-arg JOBS=3 -t osrr/tudelft__avoidbench:demo .
# Run (needs an NVIDIA GPU: Unity rendering, CUDA stereo matching, network inference):
#   docker run --rm --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all --shm-size=1g \
#     -v "$PWD/out:/out" osrr/tudelft__avoidbench:demo              # environment metrics, Fig. 5(c)
#   docker run ... osrr/tudelft__avoidbench:demo agile               # Agile-Autonomy flights, Fig. 5(a)/6
# /out must be writable by uid 1000.
FROM nvidia/cuda:11.6.2-cudnn8-devel-ubuntu20.04

ARG JOBS=3
ENV DEBIAN_FRONTEND=noninteractive LANG=C.UTF-8

RUN apt-get update && apt-get install -y --no-install-recommends curl ca-certificates gnupg \
    && curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
       -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
       > /etc/apt/sources.list.d/ros1.list \
    && apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git unzip xz-utils wget autoconf automake libtool \
        python3-pip python3-dev python3-catkin-tools python3-ruamel.yaml python3-yaml \
        ros-noetic-ros-base ros-noetic-gazebo-ros ros-noetic-gazebo-plugins ros-noetic-gazebo-msgs \
        ros-noetic-xacro ros-noetic-octomap-msgs ros-noetic-octomap-ros ros-noetic-cv-bridge \
        ros-noetic-image-transport ros-noetic-tf ros-noetic-tf-conversions ros-noetic-eigen-conversions \
        ros-noetic-pcl-ros ros-noetic-pcl-conversions ros-noetic-joy ros-noetic-robot-state-publisher \
        ros-noetic-joint-state-publisher ros-noetic-cmake-modules ros-noetic-visualization-msgs \
        libzmqpp-dev libzmq3-dev libopencv-dev libgoogle-glog-dev libgflags-dev protobuf-compiler \
        libprotobuf-dev libyaml-cpp-dev libpcl-dev liblapacke-dev libblas-dev liblapack-dev libeigen3-dev \
        libgl1 libegl1 libglu1-mesa libgomp1 libc++1 libc++abi1 libvulkan1 vulkan-tools \
        xvfb x11-utils mesa-utils libgtk-3-0 libasound2 procps \
    && rm -rf /var/lib/apt/lists/*

# Open3D: the README builds v0.9.0 from source; the prebuilt C++ package offers the same KDTreeFlann API
# (its headers moved, see the forwarding headers below).
RUN curl -fsSL https://github.com/isl-org/Open3D/releases/download/v0.16.0/open3d-devel-linux-x86_64-cxx11-abi-0.16.0.tar.xz \
       | tar -xJ -C /usr/local --strip-components=1 \
    && ln -s open3d /usr/local/include/Open3D && ldconfig

# VirtualGL: sends OpenGL of programs running under Xvfb to the NVIDIA GPU through EGL.
RUN curl -fsSL -o /tmp/vgl.deb https://github.com/VirtualGL/virtualgl/releases/download/3.1.1/virtualgl_3.1.1_amd64.deb \
    && apt-get update && apt-get install -y --no-install-recommends /tmp/vgl.deb \
    && rm -rf /tmp/vgl.deb /var/lib/apt/lists/*

# Network inference. TensorFlow 2.5 is the last release that still has
# tensorflow.python.keras.applications, which the authors' nets.py imports. cryptography is
# pinned because newer ones break Ubuntu's pyOpenSSL, and with it pip.
RUN pip3 install --no-cache-dir "tensorflow==2.5.3" "protobuf==3.20.3" "numpy==1.19.5" \
        "pandas==1.2.5" "scipy==1.5.4" "matplotlib==3.3.4" "pyquaternion==0.9.9" "tqdm==4.64.1" \
        "opencv-python-headless==4.5.5.64" "rospkg==1.5.0" "catkin_pkg==1.0.0" \
        "tensorboard==2.5.0" "cryptography==3.3.2" "open3d==0.13.0" "empy==3.3.4"

RUN useradd -m -u 1000 bench && mkdir -p /ws /out && chown bench:bench /ws /out
USER bench
WORKDIR /ws

COPY --chown=bench:bench src /ws/src

# yaml-cpp and pybind11 are cloned from a moving "master" branch at every configure step of three
# packages. Clone them once, at fixed versions, and let CMake use the local copies.
RUN git clone -q --depth 1 -b yaml-cpp-0.7.0 https://github.com/jbeder/yaml-cpp.git /ws/deps/yaml-cpp \
    && git clone -q --depth 1 -b v2.10.4 https://github.com/pybind/pybind11.git /ws/deps/pybind11 \
    && sed -i -e 's#https://github.com/pybind/pybind11.git#/ws/deps/pybind11#' -e 's/GIT_TAG  *master */GIT_TAG v2.10.4/' \
        /ws/src/avoidbench/*/cmake/pybind11_download.cmake \
    && sed -i -e 's#https://github.com/jbeder/yaml-cpp.git#/ws/deps/yaml-cpp#' -e 's/GIT_TAG  *master */GIT_TAG yaml-cpp-0.7.0/' \
        /ws/src/avoidbench/*/cmake/yaml_download.cmake \
    && mkdir -p /ws/src/avoidbench/avoidmetrics/data /ws/src/avoidbench/avoidmetrics/point_clouds_data

# Unity player released by the authors.
RUN curl -fsSL -o /tmp/unity.zip https://github.com/tudelft/AvoidBench/releases/download/v0.0.3/AvoidBench.zip \
    && echo "8383a0e59af5e09f31c96b0e3cb6090503d2a3648983f4b1f5db2f3c57fbae3c  /tmp/unity.zip" | sha256sum -c - \
    && unzip -q -o /tmp/unity.zip -d /ws/src/avoidbench/unity_scene && rm /tmp/unity.zip \
    && chmod +x /ws/src/avoidbench/unity_scene/AvoidBench/AvoidBench.x86_64

# The authors' Agile-Autonomy version for AvoidBench, with their checkpoint.
RUN git clone -q https://github.com/NPU-yuhang/agile_autonomy.git /ws/src/agile_autonomy \
    && git -C /ws/src/agile_autonomy checkout -q 81a19c3cebf09e83006ea141b3d9ea00802c4321

ENV AVOIDBENCH_PATH=/ws/src/avoidbench
RUN . /opt/ros/noetic/setup.sh && catkin init \
    && catkin config --extend /opt/ros/noetic --cmake-args -DCMAKE_BUILD_TYPE=Release -DPYTHON_EXECUTABLE=/usr/bin/python3 \
    && catkin build --no-status -j"${JOBS}" -p1 avoid_msgs \
    && MAKEFLAGS="-j${JOBS}" catkin build --no-status -j"${JOBS}" -p2 \
        rpg_rotors_interface autopilot rotors_gazebo rotors_gazebo_plugins

# Open3D 0.9 header paths used by the code -> current ones.
USER root
RUN mkdir -p /usr/local/compat/Open3D/Geometry /usr/local/compat/Open3D/IO/ClassIO \
    && echo '#include <open3d/geometry/KDTreeFlann.h>' > /usr/local/compat/Open3D/Geometry/KDTreeFlann.h \
    && echo '#include <open3d/geometry/PointCloud.h>' > /usr/local/compat/Open3D/Geometry/PointCloud.h \
    && echo '#include <open3d/io/PointCloudIO.h>' > /usr/local/compat/Open3D/IO/ClassIO/PointCloudIO.h
USER bench
ENV CPLUS_INCLUDE_PATH=/usr/local/compat

RUN MAKEFLAGS="-j${JOBS}" catkin build --no-status -j"${JOBS}" -p1 avoidmetrics unity_scene
RUN MAKEFLAGS="-j${JOBS}" catkin build --no-status -j"${JOBS}" -p1 avoid_manage agile_autonomy planner_learning
# rotors_description is needed by the launch file; the planner writes its predictions to traj/.
RUN catkin build --no-status -j"${JOBS}" -p1 rotors_description \
    && mkdir -p /ws/src/agile_autonomy/planner_learning/traj

# ImageNet weights that the network constructor asks for (then overwritten by ckpt-62).
RUN python3 -c "from tensorflow.python.keras.applications import mobilenet as m; m.MobileNet(include_top=False, weights='imagenet', input_shape=(224, 224, 3), pooling=None)"

COPY --chown=bench:bench docker/demo /ws/demo
ENV OUT_DIR=/out
ENTRYPOINT ["/bin/bash", "/ws/demo/run_demo.sh"]
CMD ["env"]
