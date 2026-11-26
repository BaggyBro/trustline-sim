#!/usr/bin/env python3
"""
lidar_inspection_node.py
========================
ROS 2 node: receive LiDAR scans, fit circle + ellipse to the
pipe cross-section, and publish geometry measurements.

Subscriptions
    /scan              sensor_msgs/LaserScan     raw scan
    /odom              nav_msgs/Odometry         rover longitudinal position

Publications
    /scan_filtered     sensor_msgs/LaserScan     outlier-rejected scan
    /pipe_geometry     std_msgs/String           JSON measurements per scan
    /pipe_markers      visualization_msgs/MarkerArray  RViz shapes
    /pipe_center_path  nav_msgs/Path             accumulated pipe centreline

Coordinate convention (LiDAR is pitched 90° around Y)
    Y_world = range * sin(angle)
    Z_world = z_lidar  - range * cos(angle)
    Pipe cross-section circle expected at (Y=0, Z=0.15m), r=0.15m.
"""

from __future__ import annotations
import json
import math
import time
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from geometry_msgs.msg import Point, PoseStamped, Vector3
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import ColorRGBA, Header, String
from visualization_msgs.msg import Marker, MarkerArray

from pipeline_inspection.circle_fitting  import ransac_circle, compute_deviations
from pipeline_inspection.ellipse_fitting import fit_ellipse


# ── Constants ──────────────────────────────────────────────────────────────────
NOMINAL_R    = 0.150   # m
PIPE_CENTRE_Z = 0.150  # world z of pipe centreline
LIDAR_Z_ABOVE_BASE = 0.040  # lidar_mount z above base_link (from URDF)
LIDAR_X_AHEAD_OF_BASE = 0.120  # lidar_mount x above base_link (from URDF)
ROVER_Z_NOMINAL    = 0.049  # base_link z when rover is on pipe floor

# Filter thresholds
RANGE_MIN      = 0.08   # below this → rover body self-hit
RANGE_MAX      = 0.30   # above this → out of pipe
CHASSIS_HALF_Y = 0.10   # half-width of chassis (filter scans directly down into rover)

# Zone boundaries [m]
ZONES = [
    (0.0, 1.0, 'NORMAL'),
    (1.0, 2.0, 'OVAL'),
    (2.0, 3.0, 'INWARD_DENT'),
    (3.0, 4.0, 'LATERAL_BEND'),
    (4.0, 5.0, 'PROTRUSION'),
]

BEST_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
    depth=5,
)


# ── Node ───────────────────────────────────────────────────────────────────────

class PipeInspectionNode(Node):

    def __init__(self):
        super().__init__('pipe_inspection')

        # ── Parameters ───────────────────────────────────────────────────────
        self.declare_parameter('nominal_radius',  NOMINAL_R)
        self.declare_parameter('ransac_iter',     300)
        self.declare_parameter('ransac_thr_mm',   8.0)
        self.declare_parameter('publish_every_n', 1)   # publish every N scans
        self.declare_parameter('lidar_x_offset', LIDAR_X_AHEAD_OF_BASE)

        self.nominal_r   = self.get_parameter('nominal_radius').value
        self.ransac_iter = self.get_parameter('ransac_iter').value
        self.ransac_thr  = self.get_parameter('ransac_thr_mm').value / 1000.0
        self.pub_every   = self.get_parameter('publish_every_n').value
        self.lidar_x_offset = self.get_parameter('lidar_x_offset').value

        # ── State ─────────────────────────────────────────────────────────────
        self.odom_x      = 0.0
        self.odom_z      = ROVER_Z_NOMINAL   # base_link z from odom
        self.scan_count  = 0
        self.path_poses  = []                # accumulated pipe centreline
        self.last_log_t  = 0.0

        # History for running statistics
        self.hist = deque(maxlen=500)  # (x, r, cy, cz, ovality)

        # ── Subscribers ──────────────────────────────────────────────────────
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_cb, BEST_QOS)
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_cb, BEST_QOS)

        # ── Publishers ────────────────────────────────────────────────────────
        self.filtered_pub = self.create_publisher(LaserScan,    '/scan_filtered',    10)
        self.geo_pub      = self.create_publisher(String,        '/pipe_geometry',    10)
        self.marker_pub   = self.create_publisher(MarkerArray,   '/pipe_markers',     10)
        self.path_pub     = self.create_publisher(Path,          '/pipe_center_path', 10)

        self.get_logger().info('Pipe inspection node started. Waiting for /scan …')

    # ── Odom callback ─────────────────────────────────────────────────────────

    def odom_cb(self, msg: Odometry):
        self.odom_x = msg.pose.pose.position.x
        self.odom_z = msg.pose.pose.position.z

    # ── Scan callback ─────────────────────────────────────────────────────────

    def scan_cb(self, msg: LaserScan):
        self.scan_count += 1
        t0 = time.monotonic()

        # ── 1. Convert scan to world (Y, Z) ──────────────────────────────────
        z_lidar = self.odom_z + LIDAR_Z_ABOVE_BASE   # lidar world Z
        x_lidar = self.odom_x + self.lidar_x_offset

        n  = len(msg.ranges)
        if n == 0:
            return
        angles = msg.angle_min + np.arange(n, dtype=np.float64) * msg.angle_increment
        ranges = np.array(msg.ranges, dtype=np.float64)

        # ── 2. Hard range filter ──────────────────────────────────────────────
        valid = (
            np.isfinite(ranges)               &
            (ranges >= msg.range_min)          &
            (ranges <= msg.range_max)          &
            (ranges >= RANGE_MIN)              &
            (ranges <= RANGE_MAX)
        )

        # Exclude angles pointing almost straight down (into chassis)
        # θ ≈ 0 rad → sensor -Z → world +Z direction (upward) — keep
        # θ ≈ ±π  → sensor +Z → world -Z direction (downward into chassis) — exclude
        # Chassis sits below lidar_sensor_frame; block angles where Z_world < 0
        # Z_world = z_lidar - r*cos(θ) < 0  when cos(θ) > z_lidar/r
        # r ≈ z_lidar at that angle. Conservatively exclude |θ| > 150° to be safe.
        # Actually exclude the narrow downward-into-chassis sector:
        # At θ=±π: Z_world = z_lidar - r (smallest Z). If r < z_lidar, the scan
        # hits the pipe floor correctly. Only exclude if range < RANGE_MIN (already done).
        # No additional angle filter needed; RANGE_MIN handles self-hits.

        a_v = angles[valid]
        r_v = ranges[valid]

        if len(r_v) < 20:
            return

        y_w = r_v * np.sin(a_v)
        z_w = z_lidar - r_v * np.cos(a_v)

        points = np.column_stack([y_w, z_w])

        # ── 3. IQR outlier rejection on radial distance from nominal centre ──
        dist_nom = np.sqrt(y_w**2 + (z_w - PIPE_CENTRE_Z)**2)
        q1, q3   = np.percentile(dist_nom, [15, 85])
        iqr       = q3 - q1
        iqr_mask  = (dist_nom >= q1 - 2.0*iqr) & (dist_nom <= q3 + 2.0*iqr)
        points    = points[iqr_mask]
        a_clean   = a_v[iqr_mask]
        r_clean   = r_v[iqr_mask]
        valid_indices = np.where(valid)[0][iqr_mask]

        if len(points) < 20:
            return

        # ── 4. RANSAC circle fit ──────────────────────────────────────────────
        result = ransac_circle(
            points,
            max_iter   = self.ransac_iter,
            inlier_thr = self.ransac_thr,
            min_inliers = 15,
        )
        if result is None:
            return
        cy, cz, r, inlier_mask = result
        inliers = points[inlier_mask]

        if len(inliers) < 15:
            return

        # ── 5. Fit shape on the reference inliers ────────────────────────────
        ellipse = fit_ellipse(inliers)

        # ── 6. Deviations ─────────────────────────────────────────────────────
        # Measure defects against every cleaned point. RANSAC inliers define the
        # nominal reference circle; rejected dent/protrusion points are evidence.
        devs = compute_deviations(points, cy, cz, r)

        # ── 7. Determine zone ─────────────────────────────────────────────────
        zone = 'UNKNOWN'
        for z0, z1, zname in ZONES:
            if z0 <= x_lidar < z1:
                zone = zname
                break

        # ── 8. Build measurement dict ─────────────────────────────────────────
        meas = {
            'x_position': round(float(x_lidar), 4),
            'zone': zone,
            'circle': {
                'cy':       round(float(cy), 5),
                'cz':       round(float(cz), 5),
                'radius':   round(float(r),  5),
                'diameter': round(float(r*2), 5),
            },
            'deviations': {
                'max_mm':  round(devs['max_mm'],  2),
                'mean_mm': round(devs['mean_mm'], 2),
                'rms_mm':  round(devs['rms_mm'],  2),
            },
            'inlier_count':   int(np.sum(inlier_mask)),
            'total_points':   int(len(points)),
            'nominal_radius': self.nominal_r,
        }

        if ellipse is not None:
            meas['ellipse'] = {
                'cy':        round(ellipse['cy'],         5),
                'cz':        round(ellipse['cz'],         5),
                'semi_major': round(ellipse['semi_major'], 5),
                'semi_minor': round(ellipse['semi_minor'], 5),
                'angle_deg':  round(ellipse['angle_deg'],  2),
                'ovality':    round(ellipse['ovality'],    5),
            }
        else:
            meas['ellipse'] = None

        # Record history
        ovality = ellipse['ovality'] if ellipse else 0.0
        self.hist.append((x_lidar, r, cy, cz, ovality))

        # ── 9. Publish (throttled) ────────────────────────────────────────────
        if self.scan_count % self.pub_every == 0:
            self._pub_geometry(meas, msg.header)
            self._pub_filtered_scan(msg, valid_indices, a_clean, r_clean)
            self._pub_markers(meas, msg.header, cy, cz, r, ellipse, inliers)
            self._pub_path(x_lidar, cy, cz, msg.header)

        # ── 10. Periodic console log ──────────────────────────────────────────
        now = time.monotonic()
        if now - self.last_log_t >= 1.0:
            self.last_log_t = now
            el_str = (f"oval={ellipse['ovality']*100:.1f}%"
                      if ellipse else "ellipse=FAIL")
            self.get_logger().info(
                f"x={x_lidar:.2f}m [{zone}]  "
                f"r={r*1000:.1f}mm  "
                f"centre=(Y={cy*1000:.1f} Z={cz*1000:.1f})mm  "
                f"{el_str}  "
                f"dev_max={devs['max_mm']:.1f}mm  "
                f"pts={len(points)}/{n}  "
                f"dt={int((time.monotonic()-t0)*1000)}ms"
            )

    # ── Publishers ─────────────────────────────────────────────────────────────

    def _pub_geometry(self, meas: dict, header):
        msg = String()
        msg.data = json.dumps(meas, indent=None, separators=(',', ':'))
        self.geo_pub.publish(msg)

    def _pub_filtered_scan(self, orig: LaserScan, valid_idx, angles, ranges):
        """Publish a new LaserScan containing only the clean points."""
        out = LaserScan()
        out.header = orig.header
        out.angle_min       = float(np.min(angles)) if len(angles) > 0 else orig.angle_min
        out.angle_max       = float(np.max(angles)) if len(angles) > 0 else orig.angle_max
        out.angle_increment = orig.angle_increment
        out.time_increment  = orig.time_increment
        out.scan_time       = orig.scan_time
        out.range_min       = orig.range_min
        out.range_max       = orig.range_max
        out.ranges          = [float('nan')] * len(orig.ranges)
        for i, r in zip(valid_idx, ranges):
            out.ranges[i] = float(r)
        self.filtered_pub.publish(out)

    def _pub_markers(self, meas, header, cy, cz, r, ellipse, inliers):
        ma = MarkerArray()
        stamp = header.stamp
        frame = header.frame_id

        mid = 0  # marker ID counter

        # ── Fitted circle (green) ──────────────────────────────────────────
        circ = self._circle_marker(mid, frame, stamp, cy, cz, r,
                                   color=(0.2, 0.9, 0.2, 0.9),
                                   label='circle')
        ma.markers.append(circ)
        mid += 1

        # ── Ellipse (yellow, if available) ────────────────────────────────
        if ellipse is not None:
            ell = self._ellipse_marker(mid, frame, stamp,
                                        ellipse['cy'], ellipse['cz'],
                                        ellipse['semi_major'], ellipse['semi_minor'],
                                        ellipse['angle_deg'],
                                        color=(0.95, 0.85, 0.1, 0.85))
            ma.markers.append(ell)
            mid += 1

        # ── Nominal circle (blue, dashed appearance via thin line) ────────
        nom = self._circle_marker(mid, frame, stamp, 0.0, PIPE_CENTRE_Z,
                                   self.nominal_r,
                                   color=(0.2, 0.4, 1.0, 0.4),
                                   label='nominal')
        nom.scale.x = 0.002
        ma.markers.append(nom)
        mid += 1

        # ── Centre point (red sphere) ─────────────────────────────────────
        cpt = Marker()
        cpt.header.frame_id = frame
        cpt.header.stamp    = stamp
        cpt.ns, cpt.id, cpt.type = 'pipe', mid, Marker.SPHERE
        cpt.action = Marker.ADD
        cpt.pose.position.x = meas['x_position']
        cpt.pose.position.y = cy
        cpt.pose.position.z = cz
        cpt.pose.orientation.w = 1.0
        cpt.scale.x = cpt.scale.y = cpt.scale.z = 0.008
        cpt.color = ColorRGBA(r=0.9, g=0.1, b=0.1, a=1.0)
        cpt.lifetime.sec = 1
        ma.markers.append(cpt)
        mid += 1

        # ── Deviation bars (orange line from circle surface outward) ──────
        dev_marker = Marker()
        dev_marker.header.frame_id = frame
        dev_marker.header.stamp    = stamp
        dev_marker.ns, dev_marker.id = 'pipe', mid
        dev_marker.type   = Marker.LINE_LIST
        dev_marker.action = Marker.ADD
        dev_marker.scale.x = 0.002
        dev_marker.color   = ColorRGBA(r=1.0, g=0.5, b=0.0, a=0.8)
        dev_marker.lifetime.sec = 1
        dev_marker.pose.orientation.w = 1.0

        x_pos = meas['x_position']
        for pt in inliers[::3]:   # every 3rd point for speed
            py, pz = float(pt[0]), float(pt[1])
            dy = py - cy
            dz = pz - cz
            dist = math.sqrt(dy*dy + dz*dz)
            if dist < 1e-6:
                continue
            # surface point on fitted circle
            sy = cy + r * dy / dist
            sz = cz + r * dz / dist
            p0 = Point(x=x_pos, y=sy, z=sz)
            p1 = Point(x=x_pos, y=py, z=pz)
            dev_marker.points.extend([p0, p1])
        ma.markers.append(dev_marker)

        self.marker_pub.publish(ma)

    def _pub_path(self, x_pos, cy, cz, header):
        pose = PoseStamped()
        pose.header = header
        pose.pose.position.x = x_pos
        pose.pose.position.y = cy
        pose.pose.position.z = cz
        pose.pose.orientation.w = 1.0
        self.path_poses.append(pose)
        if len(self.path_poses) > 2000:
            self.path_poses.pop(0)
        path = Path()
        path.header = header
        path.poses  = self.path_poses
        self.path_pub.publish(path)

    # ── Marker helpers ─────────────────────────────────────────────────────────

    def _circle_marker(self, mid, frame, stamp, cy, cz, r,
                        color=(0.2, 0.9, 0.2, 0.9), n_pts=72, label=''):
        mk = Marker()
        mk.header.frame_id = frame
        mk.header.stamp    = stamp
        mk.ns, mk.id = 'pipe', mid
        mk.type   = Marker.LINE_STRIP
        mk.action = Marker.ADD
        mk.scale.x = 0.004
        mk.color = ColorRGBA(r=color[0], g=color[1], b=color[2], a=color[3])
        mk.pose.orientation.w = 1.0
        mk.lifetime.sec = 1

        x_pos = self.odom_x + 0.0875
        for i in range(n_pts + 1):
            t = 2.0 * math.pi * i / n_pts
            mk.points.append(Point(
                x=x_pos,
                y=cy + r * math.cos(t),
                z=cz + r * math.sin(t),
            ))
        return mk

    def _ellipse_marker(self, mid, frame, stamp, cy, cz, a, b, angle_deg,
                          color=(0.95, 0.85, 0.1, 0.85), n_pts=72):
        mk = Marker()
        mk.header.frame_id = frame
        mk.header.stamp    = stamp
        mk.ns, mk.id = 'pipe', mid
        mk.type   = Marker.LINE_STRIP
        mk.action = Marker.ADD
        mk.scale.x = 0.004
        mk.color = ColorRGBA(r=color[0], g=color[1], b=color[2], a=color[3])
        mk.pose.orientation.w = 1.0
        mk.lifetime.sec = 1

        angle_rad = math.radians(angle_deg)
        ca, sa = math.cos(angle_rad), math.sin(angle_rad)
        x_pos = self.odom_x + 0.0875

        for i in range(n_pts + 1):
            t = 2.0 * math.pi * i / n_pts
            ye = a * math.cos(t) * ca - b * math.sin(t) * sa + cy
            ze = a * math.cos(t) * sa + b * math.sin(t) * ca + cz
            mk.points.append(Point(x=x_pos, y=ye, z=ze))
        return mk


# ── Entry point ────────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = PipeInspectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
