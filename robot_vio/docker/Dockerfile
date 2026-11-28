# ROS1 Noetic image with Kalibr (calibration), OpenVINS (VIO) and
# allan_variance_ros (IMU noise). ROS is only needed inside this container;
# the robot itself can stay ROS-free and record raw files.
FROM ros:noetic-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        git wget autoconf automake nano \
        python3-dev python3-pip python3-scipy python3-matplotlib \
        ipython3 python3-wxgtk4.0 python3-tk python3-igraph python3-pyx python3-yaml \
        python3-catkin-tools python3-osrf-pycommon \
        libeigen3-dev libboost-all-dev libsuitesparse-dev doxygen \
        libopencv-dev libpoco-dev libtbb-dev libblas-dev liblapack-dev libv4l-dev \
        libceres-dev libyaml-cpp-dev \
        ros-noetic-cv-bridge ros-noetic-image-transport ros-noetic-rosbag \
        ros-noetic-tf ros-noetic-image-geometry ros-noetic-nav-msgs \
    && rm -rf /var/lib/apt/lists/*

ENV WORKSPACE=/catkin_ws
WORKDIR $WORKSPACE/src
# Pin to known commits/tags for reproducibility; bump deliberately.
RUN git clone https://github.com/ethz-asl/kalibr.git \
 && git clone --branch v2.7 --depth 1 https://github.com/rpng/open_vins.git \
 && git clone https://github.com/ori-drs/allan_variance_ros.git

WORKDIR $WORKSPACE
# Resolve every package.xml dependency (e.g. tf2_geometry_msgs for allan_variance_ros).
RUN apt-get update \
 && (rosdep init || true) && rosdep update --rosdistro noetic \
 && rosdep install --from-paths src --ignore-src -r -y --rosdistro noetic \
 && apt-get install -y --no-install-recommends ros-noetic-tf2-geometry-msgs \
 && rm -rf /var/lib/apt/lists/*
RUN catkin init \
 && catkin config --extend /opt/ros/noetic -DCMAKE_BUILD_TYPE=Release \
 && catkin build -j$(nproc) --no-status \
 && rm -rf build logs

# TeX is needed by kalibr_create_target_pdf (PyX renders through LaTeX).
RUN apt-get update && apt-get install -y --no-install-recommends \
        texlive-latex-base texlive-fonts-recommended \
    && rm -rf /var/lib/apt/lists/*

RUN echo "source $WORKSPACE/devel/setup.bash" >> /root/.bashrc
COPY entrypoint.sh /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
