---
venue: IROS
year: 2022
repo: lis-epfl__lis-vision-flight
url: https://github.com/lis-epfl/lis-vision-flight
commit: 8710a7c
paper: Accurate Vision-based Flight with Fixed-Wing Drones
languages: Python (ROS node); plus CAD/PCB hardware files; C++ in whycon submodule
ros: ROS 1 Melodic
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, .dockerignore, docker/run_demo.sh, docker/lisvf_demo/ (package.xml, CMakeLists.txt, scripts/fixedwing_sim.py, launch/demo.launch)
base_image: ros:melodic-ros-base-bionic
gpu_required: "no"
data: synthetic (simulated mavros topics + ray-cast WhyCon tag images)
demo: closed-loop simulated approach to the configured target with the unmodified whycon node + vision_gnss_controller.py; GNSS-only vs vision+GNSS miss distance under a GNSS bias
run_command: docker build --progress=plain -t osrr/lis-epfl__lis-vision-flight:demo . && docker run --rm --name osrr_lisvf osrr/lis-epfl__lis-vision-flight:demo
result: partial
result_detail: "software pipeline replicated in simulation only (no drone/flight data): GNSS-only miss 1.73 m (bias 2/-1.5/1 m) vs vision miss 0.008 m; 83 whycon detections 52-3 m range, mean pos err 0.26 m; RESULT: PASS"
fixes: whycon submodule cloned at pinned commit 5026a60; utm pinned to 0.7.0 (last py2); hardware replaced by a custom point-mass fixed-wing + camera ray-casting simulator (no sim provided upstream)
image_size: 1.84 GB
build_minutes: 2
work_minutes: 40
date: "2026-12-04"
---

## Summary

The repository is mainly open hardware (Bixler 3 fixed-wing build, 3D prints, Jetson Nano carrier
board) plus one ROS 1 Melodic Python node, `vision_gnss_controller.py`, which implements the
paper's method: L1 lateral guidance + geometric pitch guidance to a target point, using GNSS
(UTM) far away and WhyCon tag detections (camera -> body -> gravity frame, time-synced with IMU
attitude and body velocity) once the tag is visible. No simulator, logs or flight data are
provided; the real setup needs the drone, PX4 + mavros, a FLIR camera with Spinnaker and RTK GNSS.

I containerised the software (Melodic, whycon at the submodule commit, the package) and wrote a
headless hardware stand-in (`docker/lisvf_demo/scripts/fixedwing_sim.py`) that closes the loop:
a point-mass fixed-wing follows the controller's attitude setpoints, publishes the mavros topics
the controller consumes, and ray-casts 1440x1080 camera images (calibration from
`config/19308195.yaml`, extrinsics from `controller_params.yaml`) of a WhyCon tag mounted 0.75 m
below the target. The **unmodified** upstream `vision_gnss_controller.launch` (whycon node +
controller) runs against it. With a GNSS bias, the GNSS-only approach misses by the bias
(~1.7 m), while the vision approach hits the target within centimetres. The result is `partial`
because only the software pipeline is replicated, in an idealised simulation, not the
flight experiments of the paper.

## Repository

- `software/lis-vision-flight-ros/`: catkin package `lis-vision-flight` (CMake only declares deps
  on mavros_msgs, mavros_extras, geometry/sensor/std msgs, rospy); `scripts/vision_gnss_controller.py`;
  `config/` (controller params incl. target at EPFL, camera calibration, spinnaker config, PX4 params);
  `launch/run.launch` (mavros on `/dev/ttyTHS1` + FLIR camera + controller).
- `software/whycon`: git submodule lrse/whycon @ 5026a600 (not initialised in the checkout).
- `software/carrier_board_nano/`: Jetson Nano device-tree / L4T user setup.
- `hardware/`: STL/SLDPRT/STEP prints, Altium PCB project, build photos (171 MB).

## Steps

1. Read README, software/README (ROS Melodic, whycon, python2 requirements, PX4 v1.10.1 setup),
   launch files and the controller. Identified the controller as the only runnable part of the
   method; it needs mavros topics, `/whycon/poses` and a camera.
2. Dockerfile on `ros:melodic-ros-base-bionic` (the image already points to
   snapshots.ros.org/melodic/final, so no expired-key problem): apt deps for whycon (OpenCV,
   cv_bridge, image_geometry, camera_info_manager, ...) and the package (mavros-msgs,
   mavros-extras, tf). `utm` latest is Python-3-only, pinned `utm==0.7.0`. whycon cloned at the
   pinned commit. `.dockerignore` excludes `hardware/` and `.git`. catkin_make built first time
   (whycon + package + demo package), build ~2 min.
3. Wrote the simulator as a separate catkin package `lisvf_demo` (docker/lisvf_demo):
   - dynamics: constant airspeed 13 m/s, roll/pitch first-order lag (0.2/0.3 s) to the commanded
     attitude, coordinated turn, flight-path angle = pitch + 2.8 deg AoA (matches the controller's
     `pitch_offset`); mavros ENU/FLU conventions (checked sign of roll/turn and nose-down pitch
     against the controller's L1 and pitch laws).
   - sensors: raw GNSS fix (lat/lon via UTM inverse) + gps_vel at 10 Hz with a constant bias and
     5 cm noise; IMU orientation 100 Hz; body velocity 50 Hz; camera ~28 Hz, mono8 1440x1080,
     K = rectified projection matrix of the real calibration, zero distortion; tag ray-cast with
     3x supersampling inside the board's bounding box.
   - ends 1 s after crossing the target plane; writes JSON with miss distance at the target plane,
     closest approach, detection count, whycon position error vs ground truth (matched by stamp).
   First version stopped at "15 m past the target", which the GNSS-only run never reached (L1
   law turns back toward the target after passing) and timed out at 60 s; changed to crossing + 1 s.
4. `docker/run_demo.sh`: two roslaunch runs (port 11361), `mode:=gnss` (tag never rendered) and
   `mode:=vision`, same bias/seed; PASS if both reached the target plane, the vision run had >10
   detections and >10 `/use_vision` true messages, and its miss < 0.5 m and < GNSS miss.

## Result

Default run (bias e/n/u = 2.0/-1.5/1.0 m, start 120 m out, 15 m lateral, 12 m high), ~31 s:

```
[gnss] imu initialized for controller
[gnss] ------------- all queues for controller initialized ----------------
[vision] switching back to GPS based navigation
[demo] gnss   miss at target plane 1.730 m (lateral +1.306, vertical -1.135), closest approach 1.730 m, setpoints 518, whycon detections 0, use_vision msgs 0
[demo] vision miss at target plane 0.008 m (lateral +0.001, vertical -0.008), closest approach 0.023 m, setpoints 598, whycon detections 83, use_vision msgs 300
[demo] whycon vs ground truth (camera frame): mean 0.257 m, max 1.572 m; detections from 52.2 m down to 3.1 m range
[demo] RESULT: PASS
```

Second scenario (`GPS_BIAS="-3 2.5 -1.5" SEED=1 START_LATERAL=-20`): GNSS miss 3.476 m, vision miss
0.006 m, 90 detections from 53.1 m to 3.8 m, RESULT: PASS. ("switching back to GPS" occurs when
the tag exceeds whycon's max blob size at ~3 m, as in the real system the last metres are flown
on the last command / GNSS.)

## How to reproduce

```
git clone --recurse-submodules -b osrr-replication https://github.com/OpenSourceRoboticsRepos/lis-epfl__lis-vision-flight.git
cd lis-epfl__lis-vision-flight
docker build --progress=plain -t osrr/lis-epfl__lis-vision-flight:demo .
docker run --rm --name osrr_lisvf osrr/lis-epfl__lis-vision-flight:demo
# variants
docker run --rm --name osrr_lisvf -e GPS_BIAS="-3 2.5 -1.5" -e SEED=1 -e START_LATERAL=-20 osrr/lis-epfl__lis-vision-flight:demo
```
Build log: /data/ecervera/replication_scratch/lis-epfl__lis-vision-flight/build3.log; run log: run.log there.

## Limitations / notes

- The paper's contribution is validated with real flights (RTK ground truth); none of that can be
  reproduced without the drone, PX4, FLIR camera and RTK GNSS. No flight logs/rosbags are released.
- The simulator is mine, not the authors', and idealised: no wind, perfect IMU attitude and body
  velocity, no camera/IMU latency, no motion blur, constant airspeed, simple attitude lag. The
  centimetre vision miss therefore reflects the guidance law + whycon geometry under ideal state
  estimates, not the paper's reported accuracy.
- The tag is assumed vertical, facing the approach direction (orientation is not used by the controller).
- Camera driver (spinnaker), image_proc and mavros/PX4 are not exercised; mavros_extras is
  installed only to satisfy the package's CMake.
- CPU only; no GPU path or need.
