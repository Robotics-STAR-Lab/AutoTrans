# AutoTrans (RA-L 2023) -- payload-aware MINCO planner + disturbance-aware NMPC
# + quadrotor-with-suspended-payload simulator, ROS 1 Noetic, CPU only.
#
# Build:   docker build -t autotrans .
#
# Headless demo (default CMD): random forest map, planner + NMPC + simulator,
# a goal is sent through the forest, the monitor reports arrival, tracking
# RMSE (from the controller) and obstacle clearance, then everything exits:
#          docker run --rm autotrans
#          docker run --rm -e DEMO_GOAL_X=10 -e DEMO_GOAL_Y=2 -e DEMO_TIMEOUT=90 autotrans
#          docker run --rm -v "$PWD/out:/out" -e DEMO_OUT_DIR=/out autotrans   # keeps result.json
#
# Interactive simulation with RViz (Linux host with X11), as in the README:
#          xhost +local:docker
#          docker run --rm -it -e DISPLAY="$DISPLAY" -v /tmp/.X11-unix:/tmp/.X11-unix \
#              autotrans roslaunch payload_planner simple_run.launch
#
# Notes: payload_mpc_controller compiles with -march=native (upstream CMake),
# so build the image on the machine that will run it.

FROM osrf/ros:noetic-desktop-focal

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake \
        ros-noetic-pcl-ros ros-noetic-pcl-conversions ros-noetic-mavros-msgs \
        ros-noetic-cv-bridge ros-noetic-image-transport ros-noetic-nodelet \
        libarmadillo-dev libeigen3-dev libpcl-dev \
        python3-numpy python3-scipy \
    && rm -rf /var/lib/apt/lists/*

RUN useradd -m -s /bin/bash autotrans
USER autotrans
WORKDIR /home/autotrans/ws

COPY --chown=autotrans:autotrans . src/AutoTrans

ARG MAKE_JOBS=3
RUN /bin/bash -c "source /opt/ros/noetic/setup.bash \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j${MAKE_JOBS}"

RUN chmod +x src/AutoTrans/docker/run_demo.sh src/AutoTrans/docker/autotrans_demo.py

ENV DEMO_GOAL_X=13.0 \
    DEMO_GOAL_Y=-1.0 \
    DEMO_TIMEOUT=120

CMD ["/home/autotrans/ws/src/AutoTrans/docker/run_demo.sh"]
