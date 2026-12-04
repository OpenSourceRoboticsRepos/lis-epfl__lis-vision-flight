#!/usr/bin/env python
"""Headless stand-in for the LIS vision-flight hardware (Bixler + PX4/mavros + FLIR camera).

* point-mass fixed-wing at constant airspeed; roll/pitch follow /mavros/setpoint_raw/attitude
  (first-order lag), coordinated turn, flight-path angle = pitch + angle of attack
  (all angles in the mavros ENU/FLU convention used by vision_gnss_controller.py)
* publishes what the controller subscribes to:
    /mavros/global_position/raw/fix      10 Hz  (true position + constant GNSS bias + noise)
    /mavros/global_position/raw/gps_vel  10 Hz  (ENU velocity + noise)
    /mavros/imu/data                    100 Hz  (attitude ENU->FLU)
    /mavros/local_position/velocity_body 50 Hz  (FLU body velocity)
* ray-casts a forward-camera image (intrinsics = rectified projection matrix of
  config/19308195.yaml, extrinsics = controller_params camera_pose) of a WhyCon tag mounted
  vertically 0.75 m below the target point, published as /forward/image_rect + camera_info
  for the unmodified whycon node.
* ends 1 s after the drone has passed the target plane; writes a JSON summary.
"""
import json
import math
import os
import sys

import numpy as np
import rospy
import utm
import yaml
import tf.transformations as tfs
from geometry_msgs.msg import TwistStamped, PoseArray
from mavros_msgs.msg import AttitudeTarget
from sensor_msgs.msg import NavSatFix, Imu, Image, CameraInfo
from std_msgs.msg import Bool

G = 9.80665


def rot(phi, theta, psi):
    return tfs.euler_matrix(phi, theta, psi, 'sxyz')[:3, :3]


class Sim(object):
    def __init__(self):
        rospy.init_node('fixedwing_sim')
        pkg_cfg = rospy.get_param('~config_dir')
        with open(os.path.join(pkg_cfg, 'controller_params.yaml')) as f:
            cp = yaml.safe_load(f)
        with open(os.path.join(pkg_cfg, '19308195.yaml')) as f:
            cal = yaml.safe_load(f)

        self.mode = rospy.get_param('~mode', 'vision')  # 'vision' or 'gnss'
        self.out = rospy.get_param('~out', '/tmp/result.json')
        self.V = float(rospy.get_param('~airspeed', 13.0))
        self.alpha = math.radians(-float(cp['pitch_offset']))  # angle of attack compensated by pitch_offset
        bias = [float(x) for x in str(rospy.get_param('~gps_bias', '2.0 -1.5 1.0')).split()]
        self.gps_bias = np.array(bias)
        self.rng = np.random.RandomState(int(rospy.get_param('~seed', 0)))
        start_dist = float(rospy.get_param('~start_dist', 120.0))
        start_lat = float(rospy.get_param('~start_lateral', 15.0))
        start_h = float(rospy.get_param('~start_height', 12.0))
        self.timeout = float(rospy.get_param('~timeout', 60.0))

        t = cp['target']
        e, n, zn, zl = utm.from_latlon(t['latitude'], t['longitude'])
        self.zone = (zn, zl)
        self.target = np.array([e, n, t['altitude'] + float(cp['distance_tag_target_z'])])
        self.tag = self.target - np.array([0.0, 0.0, float(cp['distance_tag_target_z'])])
        # approach heading: towards +east (the tag faces west, towards the drone)
        self.u = np.array([1.0, 0.0, 0.0])
        self.tag_normal = -self.u
        self.r_in = 0.09825 / 2.0
        self.r_out = 0.23925 / 2.0
        self.board = 0.20  # half side of the white board around the tag

        self.R_bc = np.reshape(np.array(cp['camera_pose']['R_body_cam'], dtype=float), (3, 3))
        self.t_bc = np.array(cp['camera_pose']['t_body_cam_body'], dtype=float)
        P = cal['projection_matrix']['data']
        self.W, self.H = int(cal['image_width']), int(cal['image_height'])
        self.fx, self.cx, self.fy, self.cy = P[0], P[2], P[5], P[6]

        # state
        self.p = self.target + np.array([-start_dist, start_lat, start_h])
        self.phi, self.theta, self.psi = 0.0, -self.alpha, 0.0  # level flight, heading east
        self.phi_cmd, self.theta_cmd = self.phi, self.theta
        self.n_cmd = 0
        self.n_vision_cmd = 0
        self.n_det = 0
        self.det_err = []
        self.first_det_dist = None
        self.last_det_dist = None
        self.vision_flags = 0
        self.truth_by_stamp = {}
        self.traj = []

        self.pub_fix = rospy.Publisher('/mavros/global_position/raw/fix', NavSatFix, queue_size=5)
        self.pub_gvel = rospy.Publisher('/mavros/global_position/raw/gps_vel', TwistStamped, queue_size=5)
        self.pub_imu = rospy.Publisher('/mavros/imu/data', Imu, queue_size=5)
        self.pub_vb = rospy.Publisher('/mavros/local_position/velocity_body', TwistStamped, queue_size=5)
        self.pub_img = rospy.Publisher('/forward/image_rect', Image, queue_size=1)
        self.pub_info = rospy.Publisher('/forward/camera_info', CameraInfo, queue_size=1)
        rospy.Subscriber('/mavros/setpoint_raw/attitude', AttitudeTarget, self.on_cmd, queue_size=10)
        rospy.Subscriber('/whycon/poses', PoseArray, self.on_det, queue_size=10)
        rospy.Subscriber('/use_vision', Bool, self.on_flag, queue_size=10)

    # ------------------------------------------------------------------ callbacks
    def on_cmd(self, msg):
        q = msg.orientation
        r, p, _ = tfs.euler_from_quaternion([q.x, q.y, q.z, q.w])
        self.phi_cmd, self.theta_cmd = r, p
        self.n_cmd += 1

    def on_flag(self, msg):
        if msg.data:
            self.vision_flags += 1

    def on_det(self, msg):
        self.n_det += 1
        key = msg.header.stamp.to_nsec()
        if key in self.truth_by_stamp and msg.poses:
            tc, dist = self.truth_by_stamp[key]
            d = msg.poses[0].position
            self.det_err.append(float(np.linalg.norm(np.array([d.x, d.y, d.z]) - tc)))
            if self.first_det_dist is None:
                self.first_det_dist = dist
            self.last_det_dist = dist

    # ------------------------------------------------------------------ sensors
    def vel_world(self):
        g = self.theta + self.alpha
        return self.V * np.array([math.cos(g) * math.cos(self.psi), math.cos(g) * math.sin(self.psi), -math.sin(g)])

    def publish_gps(self, stamp):
        pm = self.p + self.gps_bias + self.rng.normal(0, 0.05, 3)
        lat, lon = utm.to_latlon(pm[0], pm[1], self.zone[0], self.zone[1])
        fix = NavSatFix()
        fix.header.stamp = stamp
        fix.header.frame_id = 'base_link'
        fix.latitude, fix.longitude, fix.altitude = lat, lon, pm[2]
        self.pub_fix.publish(fix)
        v = self.vel_world() + self.rng.normal(0, 0.05, 3)
        tw = TwistStamped()
        tw.header.stamp = stamp
        tw.twist.linear.x, tw.twist.linear.y, tw.twist.linear.z = v
        self.pub_gvel.publish(tw)

    def publish_imu(self, stamp):
        q = tfs.quaternion_from_euler(self.phi, self.theta, self.psi)
        m = Imu()
        m.header.stamp = stamp
        m.header.frame_id = 'base_link'
        m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w = q
        self.pub_imu.publish(m)

    def publish_vb(self, stamp):
        vb = rot(self.phi, self.theta, self.psi).T.dot(self.vel_world())
        tw = TwistStamped()
        tw.header.stamp = stamp
        tw.header.frame_id = 'base_link'
        tw.twist.linear.x, tw.twist.linear.y, tw.twist.linear.z = vb
        self.pub_vb.publish(tw)

    def publish_camera(self, stamp):
        R = rot(self.phi, self.theta, self.psi)
        Rwc = R.dot(self.R_bc)
        o = self.p + R.dot(self.t_bc)
        tag_c = Rwc.T.dot(self.tag - o)
        img = np.full((self.H, self.W), 110, dtype=np.uint8)
        visible = self.mode == 'vision' and tag_c[2] > 0.5
        if visible:
            # board corners -> bbox
            a = np.cross(self.tag_normal, [0, 0, 1.0])
            a /= np.linalg.norm(a)
            b = np.cross(self.tag_normal, a)
            us, vs = [], []
            for sa in (-1, 1):
                for sb in (-1, 1):
                    c = Rwc.T.dot(self.tag + self.board * (sa * a + sb * b) - o)
                    if c[2] <= 0.1:
                        visible = False
                    else:
                        us.append(self.fx * c[0] / c[2] + self.cx)
                        vs.append(self.fy * c[1] / c[2] + self.cy)
        if visible:
            u0, u1 = int(max(0, math.floor(min(us)))), int(min(self.W, math.ceil(max(us)) + 1))
            v0, v1 = int(max(0, math.floor(min(vs)))), int(min(self.H, math.ceil(max(vs)) + 1))
            if u1 > u0 and v1 > v0:
                ss = 3 if (u1 - u0) * (v1 - v0) < 60000 else 1
                uu = (np.arange(u0 * ss, u1 * ss) + 0.5) / ss - 0.5
                vv = (np.arange(v0 * ss, v1 * ss) + 0.5) / ss - 0.5
                U, Vv = np.meshgrid(uu, vv)
                d = np.stack([(U - self.cx) / self.fx, (Vv - self.cy) / self.fy, np.ones_like(U)], -1)
                dw = d.dot(Rwc.T)
                denom = dw.dot(self.tag_normal)
                tpar = (self.tag - o).dot(self.tag_normal) / np.where(np.abs(denom) < 1e-9, 1e-9, denom)
                X = o + tpar[..., None] * dw - self.tag
                r = np.linalg.norm(X, axis=-1)
                inside = (np.abs(X.dot(a)) < self.board) & (np.abs(X.dot(b)) < self.board) & (tpar > 0)
                val = np.where(inside, 245.0, 110.0)
                val = np.where(inside & (r > self.r_in) & (r < self.r_out), 15.0, val)
                if ss > 1:
                    h, w = val.shape
                    val = val.reshape(h // ss, ss, w // ss, ss).mean(axis=(1, 3))
                img[v0:v1, u0:u1] = val.astype(np.uint8)
        self.truth_by_stamp[stamp.to_nsec()] = (tag_c, float(np.linalg.norm(self.tag - o)))
        msg = Image()
        msg.header.stamp = stamp
        msg.header.frame_id = 'forward'
        msg.height, msg.width = self.H, self.W
        msg.encoding = 'mono8'
        msg.step = self.W
        msg.data = img.tostring()
        info = CameraInfo()
        info.header = msg.header
        info.height, info.width = self.H, self.W
        info.distortion_model = 'plumb_bob'
        info.D = [0.0] * 5
        info.K = [self.fx, 0, self.cx, 0, self.fy, self.cy, 0, 0, 1]
        info.R = [1, 0, 0, 0, 1, 0, 0, 0, 1]
        info.P = [self.fx, 0, self.cx, 0, 0, self.fy, self.cy, 0, 0, 0, 1, 0]
        self.pub_info.publish(info)
        self.pub_img.publish(msg)

    # ------------------------------------------------------------------ main loop
    def run(self):
        rospy.sleep(2.0)  # let whycon / controller connect
        rate = rospy.Rate(200)
        t0 = rospy.get_time()
        last = t0
        k = 0
        best = (1e9, None)
        crossing = None
        t_cross = None
        while not rospy.is_shutdown():
            now = rospy.get_time()
            dt = min(now - last, 0.05)
            last = now
            # dynamics
            self.phi += (self.phi_cmd - self.phi) * min(1.0, dt / 0.2)
            self.theta += (self.theta_cmd - self.theta) * min(1.0, dt / 0.3)
            self.psi += -G * math.tan(self.phi) / self.V * dt
            p_prev = self.p.copy()
            self.p = self.p + self.vel_world() * dt
            # metrics
            dist = float(np.linalg.norm(self.p - self.target))
            if dist < best[0]:
                best = (dist, (self.p - self.target).tolist())
            s_prev = (p_prev - self.target).dot(self.u)
            s_now = (self.p - self.target).dot(self.u)
            if crossing is None and s_prev < 0 <= s_now:
                f = -s_prev / max(s_now - s_prev, 1e-9)
                pc = p_prev + f * (self.p - p_prev) - self.target
                t_cross = now
                crossing = {'lateral_m': float(pc[1]), 'vertical_m': float(pc[2]),
                            'miss_m': float(math.hypot(pc[1], pc[2]))}
            stamp = rospy.Time.now()
            if k % 2 == 0:
                self.publish_imu(stamp)
            if k % 4 == 0:
                self.publish_vb(stamp)
                self.traj.append([round(now - t0, 3)] + [round(x, 3) for x in (self.p - self.target)])
            if k % 20 == 0:
                self.publish_gps(stamp)
            if k % 7 == 0:
                self.publish_camera(stamp)
            k += 1
            # stop 1 s after passing the target plane (afterwards the L1 law would turn back)
            if (t_cross is not None and now - t_cross > 1.0) or now - t0 > self.timeout:
                break
            rate.sleep()
        res = {
            'mode': self.mode,
            'gps_bias_m': self.gps_bias.tolist(),
            'sim_seconds': round(rospy.get_time() - t0, 2),
            'attitude_setpoints': self.n_cmd,
            'use_vision_true_msgs': self.vision_flags,
            'whycon_detections': self.n_det,
            'whycon_pos_err_mean_m': float(np.mean(self.det_err)) if self.det_err else None,
            'whycon_pos_err_max_m': float(np.max(self.det_err)) if self.det_err else None,
            'first_detection_range_m': self.first_det_dist,
            'last_detection_range_m': self.last_det_dist,
            'closest_approach_m': best[0],
            'crossing': crossing,
            'reached': crossing is not None,
        }
        with open(self.out, 'w') as f:
            json.dump(res, f, indent=1)
        with open(os.path.splitext(self.out)[0] + '_traj.csv', 'w') as f:
            f.write('t,de,dn,du\n')
            for row in self.traj:
                f.write(','.join(str(x) for x in row) + '\n')
        rospy.loginfo('[sim] %s', json.dumps(res))
        rospy.signal_shutdown('done')


if __name__ == '__main__':
    Sim().run()
