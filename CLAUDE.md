# CLAUDE.md

## What this is

LIS Vision Flight (EPFL LIS, IROS 2022, "Accurate Vision-based Flight with Fixed-Wing Drones").
Mostly an open-hardware project: build instructions, 3D prints and an Altium carrier board for a
Jetson Nano on an HKing Bixler 3 with PX4, FLIR global-shutter camera, PX4Flow, point lidar,
RTK GNSS. The software part is a small ROS 1 (Melodic, Python 2) package that flies the drone
into a target point marked by a WhyCon tag:

- `software/lis-vision-flight-ros/scripts/vision_gnss_controller.py` — the whole method. Subscribes
  to mavros raw GNSS fix/vel, IMU attitude, body velocity and `/whycon/poses`; computes an L1
  lateral guidance roll setpoint and a geometric pitch setpoint (+ `pitch_offset`), publishes
  `mavros/setpoint_raw/attitude` (attitude + fixed thrust) and `/use_vision`. Uses vision (tag
  position in camera frame -> body -> gravity-aligned frame, time-synchronised with IMU/velocity
  queues) whenever a tag was seen in the last `time_without_detection` s, otherwise GNSS (UTM).
- `config/controller_params.yaml` (target lat/lon/alt, tag-to-target offset, camera extrinsics),
  `config/19308195.yaml` (FLIR calibration), `config/forward.yaml` (spinnaker driver),
  `config/px4_parameters.params` (PX4 v1.10.1 params).
- `launch/run.launch` = mavros (serial `/dev/ttyTHS1`) + `flir_camera.launch` (spinnaker driver +
  image_proc) + `vision_gnss_controller.launch` (whycon node + controller).
- `software/whycon` is a git submodule (lrse/whycon @ 5026a60), not checked out here.
- `software/carrier_board_nano/` Jetson device-tree files; `hardware/` CAD/PCB/images.

## Build (native, as upstream)

ROS Melodic; put the repo in `catkin_ws/src`, `git submodule update --init`, `rosdep install`
for whycon and the package, `catkin_make`, `python2 -m pip install -r requirements.txt`.

## Docker (replication)

Untracked replication files: `Dockerfile`, `.dockerignore`, `docker/run_demo.sh`,
`docker/lisvf_demo/` (catkin package with `scripts/fixedwing_sim.py` and `launch/demo.launch`).

    docker build --progress=plain -t osrr/lis-epfl__lis-vision-flight:demo .
    docker run --rm --name osrr_lisvf osrr/lis-epfl__lis-vision-flight:demo

`ros:melodic-ros-base-bionic`, whycon cloned at the pinned commit, `utm==0.7.0` (last py2).
No hardware: `fixedwing_sim.py` is a point-mass fixed-wing that follows the attitude setpoints
and publishes the mavros topics (GNSS with a constant bias) and ray-cast 1440x1080 images of a
vertical WhyCon tag 0.75 m below the target, consumed by the unmodified whycon node and controller
(`vision_gnss_controller.launch` is included as-is). `run_demo.sh` runs a GNSS-only approach
(tag hidden) and a vision+GNSS approach, prints miss distances at the target plane and
`[demo] RESULT: PASS|FAIL`. ROS master port 11361. CPU only (~30 s).
Env knobs: `GPS_BIAS="e n u"`, `START_DIST`, `START_LATERAL`, `START_HEIGHT`, `AIRSPEED`, `SEED`,
`VISION_TOL`.
