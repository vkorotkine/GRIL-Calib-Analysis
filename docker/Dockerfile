# Author: Tae Young Kim
# email: tyoung96@yonsei.ac.kr
FROM ros:noetic


ENV DEBIAN_FRONTEND=noninteractive

# Install PCL & Eigen & essential libraries
RUN apt-get update && apt-get install -y cmake libeigen3-dev libpcl-dev \
    ros-noetic-rviz ros-noetic-pcl-ros ros-noetic-eigen-conversions \
    libatlas-base-dev libgoogle-glog-dev libsuitesparse-dev libglew-dev wget ros-noetic-image-transport-plugins


# Install jsk-visualization
RUN apt-get update && apt-get install -y ros-noetic-jsk-recognition ros-noetic-jsk-common-msgs ros-noetic-jsk-rviz-plugins
RUN apt-get update && apt-get install -y gdb
# Install matplotlib
RUN apt-get update && apt-get install -y python3-pip python3-tk && pip install matplotlib
RUN apt-get install -y gfortran libopenblas-dev liblapack-dev


# Install ceres-solver
WORKDIR /home/thirdParty
RUN wget https://github.com/ceres-solver/ceres-solver/archive/refs/tags/2.0.0.tar.gz
RUN tar zxf 2.0.0.tar.gz
RUN cd ceres-solver-2.0.0
RUN mkdir build && cd build
RUN ls
RUN cmake -DCMAKE_BUILD_TYPE=Release ./ceres-solver-2.0.0 && make -j2 && make install

# For sophus
RUN apt-get install libfmt-dev

RUN git clone --branch 1.22.10 --single-branch https://github.com/strasdat/Sophus.git && \
    cd Sophus && \
    mkdir build && cd build && \
    cmake .. -DSOPHUS_USE_BASIC_LOGGING=ON && \
    make -j$(nproc) && \
    make install && \
    cd ../.. && \
    rm -rf Sophus

# Gazebo sim stuff
RUN apt-get update && apt-get install -y \
    build-essential \
    libyaml-cpp-dev \
    ros-noetic-gazebo-ros-pkgs \
    ros-noetic-gazebo-ros-control \
    ros-noetic-cv-bridge \
    ros-noetic-velodyne \
    ros-noetic-velodyne-simulator \
    ros-noetic-hector-gazebo-plugins \
    ros-noetic-teleop-twist-keyboard 
    
WORKDIR /home/thirdParty
RUN apt-get update && apt-get install -y git


RUN git clone https://github.com/Livox-SDK/Livox-SDK.git && \
    cd Livox-SDK/build && \
    cmake .. && make -j2 && make install

RUN apt update && apt install python3-catkin-tools -y

# _ctypes support Python
RUN apt-get install -y libffi-dev 
RUN apt install libreadline-dev

# Install livox driver
WORKDIR /home/livox_ws/src
RUN wget https://github.com/Livox-SDK/livox_ros_driver/archive/refs/tags/v2.6.0.tar.gz
RUN tar zxf v2.6.0.tar.gz && rm -rf v2.6.0.tar.gz
RUN /bin/bash -c '. /opt/ros/noetic/setup.bash; catkin_init_workspace'
WORKDIR /home/livox_ws
# RUN /bin/bash -c 'source /opt/ros/noetic/setup.bash && catkin_make'
RUN /bin/bash -c 'source /opt/ros/noetic/setup.bash && catkin build'
RUN /bin/bash -c 'source /home/livox_ws/devel/setup.bash'

WORKDIR /home/catkin_ws/

# # Install pyenv
ENV PYENV_ROOT="/root/.pyenv"
ENV PATH="$PYENV_ROOT/bin:$PATH"
RUN curl https://pyenv.run | bash

# # Make pyenv available in all RUNs
ENV PATH="$PYENV_ROOT/shims:$PYENV_ROOT/bin:$PATH"

# # Install Python 3.12 (pick a patch release you want)
RUN pyenv install 3.12.3

# WORKDIR /home

RUN apt-get update && apt-get install -y \
    clang-format \
    clang-tidy

# Load ROS environment at each run
CMD ["bash"]
