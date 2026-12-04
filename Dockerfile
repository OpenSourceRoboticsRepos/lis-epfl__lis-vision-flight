# LIS Vision Flight (IROS 2022, "Accurate Vision-based Flight with Fixed-Wing Drones").
# ROS 1 Melodic (as in software/README.md): WhyCon tag detector (submodule lrse/whycon @ 5026a60)
# + the authors' vision/GNSS L1 guidance node (software/lis-vision-flight-ros), built with catkin.
# The real system needs the Bixler drone, PX4 + mavros, a FLIR camera and RTK GNSS; for a headless
# replication docker/lisvf_demo/scripts/fixedwing_sim.py replaces all hardware: a point-mass fixed-wing that
# tracks the controller's mavros/setpoint_raw/attitude, publishes the mavros topics the
# controller consumes (raw GPS fix/vel with a GNSS bias, IMU attitude, body velocity) and
# ray-casts camera images of a WhyCon tag (calibration from config/19308195.yaml) that the real
# whycon node detects. CPU only, no GPU.
#
# Build (from the repository root):
#   docker build --progress=plain -t osrr/lis-epfl__lis-vision-flight:demo .
#
# Demo (two closed-loop approaches to the target defined in config/controller_params.yaml:
# GNSS-only (tag hidden) and vision+GNSS (tag visible); reports the miss distance of each and
# prints "[demo] RESULT: PASS|FAIL"; ~1 min):
#   docker run --rm --name osrr_lisvf osrr/lis-epfl__lis-vision-flight:demo
#
# Knobs (env, see docker/run_demo.sh): GPS_BIAS="e n u" metres (default "2.0 -1.5 1.0"),
#   START_DIST (m, default 120), START_LATERAL (m, default 15), START_HEIGHT (m, default 12),
#   AIRSPEED (m/s, default 13), SEED.
# Interactive shell:
#   docker run --rm -it --name osrr_lisvf_sh osrr/lis-epfl__lis-vision-flight:demo bash
#   # roslaunch -p 11361 lis-vision-flight vision_gnss_controller.launch  (needs the real topics)

FROM ros:melodic-ros-base-bionic

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

# melodic is EOL: the base image already points to snapshots.ros.org/melodic/final
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential git ca-certificates python-pip python-numpy python-yaml \
        libopencv-dev libyaml-cpp-dev libboost-all-dev \
        ros-melodic-cv-bridge ros-melodic-image-transport ros-melodic-image-geometry \
        ros-melodic-camera-info-manager ros-melodic-angles ros-melodic-tf \
        ros-melodic-visualization-msgs ros-melodic-nodelet ros-melodic-std-srvs \
        ros-melodic-message-filters ros-melodic-mavros-msgs ros-melodic-mavros-extras \
    && rm -rf /var/lib/apt/lists/*

# requirements.txt: numpy>=1.16.6 utm>=0.7.0 PyYAML>=5.4.1 rospkg>=1.4.0 (python2).
# Latest utm is python3-only, so pin the last py2-compatible releases.
RUN python2 -m pip install --no-cache-dir "utm==0.7.0" "rospkg>=1.4.0,<1.5"

# WhyCon submodule at the commit pinned by the repository
ARG WHYCON_COMMIT=5026a600472c2df181126b411417db3f4a04ee09
RUN mkdir -p /catkin_ws/src && git clone https://github.com/lrse/whycon /catkin_ws/src/whycon \
    && git -C /catkin_ws/src/whycon checkout ${WHYCON_COMMIT}

COPY software/lis-vision-flight-ros /catkin_ws/src/lis-vision-flight-ros
COPY docker /opt/lisvf
COPY docker/lisvf_demo /catkin_ws/src/lisvf_demo

RUN source /opt/ros/melodic/setup.bash && cd /catkin_ws \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j"$(nproc)" 2>&1 | tail -n 40 \
    && test -x devel/lib/whycon/whycon \
    && chmod +x /opt/lisvf/*.sh /catkin_ws/src/lisvf_demo/scripts/*.py

RUN echo "source /catkin_ws/devel/setup.bash" >> /root/.bashrc
ENV ROS_MASTER_URI=http://localhost:11361
WORKDIR /catkin_ws
CMD ["/opt/lisvf/run_demo.sh"]
