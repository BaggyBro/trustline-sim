#!/usr/bin/env python3

import json
import math
from collections import deque

import numpy as np

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


class CrossSectionAnalyzer:
    """Robust cross-section analysis for an off-centre pipe scan."""

    NOMINAL_DIAMETER = 0.300
    NOMINAL_RADIUS = 0.150
    MIN_POINTS = 30
    MIN_USABLE_RANGE = 0.025
    RANSAC_ITERATIONS = 600
    RANSAC_THRESHOLD = 0.006
    # Cross-section coordinates are (world Y, world Z relative to the LiDAR).
    # The rover's nominal LiDAR height is 0.089 m (base 0.049 + mount 0.040),
    # while the pipe centre is at 0.150 m, so the vertical centre offset is 0.061 m.
    SENSOR_OFFSET_XY = np.array([0.0, 0.0610], dtype=np.float64)

    @classmethod
    def compensate_sensor_offset(cls, points, offset_xy=None):
        """Remove the known translation induced by the LiDAR mounting offset."""
        if offset_xy is None:
            offset_xy = cls.SENSOR_OFFSET_XY
        offset_xy = np.asarray(offset_xy, dtype=np.float64)
        return np.asarray(points, dtype=np.float64) - offset_xy

    @staticmethod
    def local_range_filter(ranges, window=2, threshold=0.025):
        n = len(ranges)
        if n < (2 * window + 1):
            return np.ones(n, dtype=bool)

        keep = np.ones(n, dtype=bool)
        for i in range(n):
            neighbours = []
            for offset in range(-window, window + 1):
                if offset == 0:
                    continue
                j = (i + offset) % n
                neighbours.append(ranges[j])
            local_median = np.median(neighbours)
            if abs(ranges[i] - local_median) > threshold:
                keep[i] = False
        return keep

    @staticmethod
    def circle_from_three_points(p1, p2, p3):
        x1, y1 = p1
        x2, y2 = p2
        x3, y3 = p3

        denominator = 2.0 * (
            x1 * (y2 - y3) + x2 * (y3 - y1) + x3 * (y1 - y2)
        )
        if abs(denominator) < 1e-10:
            return None

        s1 = x1 ** 2 + y1 ** 2
        s2 = x2 ** 2 + y2 ** 2
        s3 = x3 ** 2 + y3 ** 2

        cx = (s1 * (y2 - y3) + s2 * (y3 - y1) + s3 * (y1 - y2)) / denominator
        cy = (s1 * (x3 - x2) + s2 * (x1 - x3) + s3 * (x2 - x1)) / denominator
        radius = math.sqrt((x1 - cx) ** 2 + (y1 - cy) ** 2)

        if not np.isfinite(radius):
            return None

        return float(cx), float(cy), float(radius)

    @classmethod
    def ransac_circle(cls, points, iterations=RANSAC_ITERATIONS, threshold=RANSAC_THRESHOLD):
        if len(points) < 3:
            return None

        best_circle = None
        best_inliers = None
        best_score = -np.inf
        rng = np.random.default_rng(7)

        for _ in range(iterations):
            idx = rng.choice(len(points), 3, replace=False)
            p1, p2, p3 = points[idx]
            circle = cls.circle_from_three_points(p1, p2, p3)
            if circle is None:
                continue

            cx, cy, radius = circle
            if radius < 0.05 or radius > 0.50:
                continue

            distances = np.sqrt((points[:, 0] - cx) ** 2 + (points[:, 1] - cy) ** 2)
            errors = np.abs(distances - radius)
            inliers = errors < threshold
            count = int(np.sum(inliers))
            if count < 3:
                continue

            mean_error = float(np.mean(errors[inliers]))
            score = count - 20.0 * mean_error
            if score > best_score:
                best_score = score
                best_circle = circle
                best_inliers = inliers

        if best_circle is None:
            return None

        return best_circle[0], best_circle[1], best_circle[2], best_inliers

    @staticmethod
    def refine_circle(points):
        if len(points) < 3:
            return None

        x = points[:, 0]
        y = points[:, 1]
        A = np.column_stack((2.0 * x, 2.0 * y, np.ones(len(points))))
        b = x ** 2 + y ** 2

        try:
            solution, _, _, _ = np.linalg.lstsq(A, b, rcond=None)
        except np.linalg.LinAlgError:
            return None

        cx = float(solution[0])
        cy = float(solution[1])
        radius_squared = solution[2] + cx ** 2 + cy ** 2
        if radius_squared <= 0:
            return None

        radius = math.sqrt(radius_squared)
        if not np.isfinite(radius):
            return None

        return cx, cy, radius

    @staticmethod
    def fit_radial_harmonics(points, center):
        """Estimate ovality from the radial second harmonic around a fitted centre."""
        if len(points) < 5:
            return None

        center = np.asarray(center, dtype=np.float64)
        centered = points - center
        radii = np.hypot(centered[:, 0], centered[:, 1])
        phi = np.arctan2(centered[:, 1], centered[:, 0])

        design = np.column_stack((
            np.ones_like(phi),
            np.cos(2.0 * phi),
            np.sin(2.0 * phi),
        ))
        try:
            coeffs, _, _, _ = np.linalg.lstsq(design, radii, rcond=None)
        except np.linalg.LinAlgError:
            return None

        r0, c2, s2 = coeffs
        amplitude = math.hypot(c2, s2)
        orientation = 0.5 * math.atan2(s2, c2)
        major_radius = float(r0 + amplitude)
        minor_radius = float(r0 - amplitude)
        if major_radius <= 0 or minor_radius <= 0:
            return None

        predicted = r0 + amplitude * np.cos(2.0 * (phi - orientation))
        residuals = np.abs(radii - predicted)

        return {
            'center': center,
            'major_radius': major_radius,
            'minor_radius': minor_radius,
            'orientation': orientation,
            'residuals': residuals,
        }

    @staticmethod
    def calculate_confidence(inlier_ratio, rms_error, diameter, ovality_pct=0.0):
        inlier_score = min(1.0, max(0.0, (inlier_ratio - 0.50) / 0.45))
        error_score = 1.0 - min(1.0, rms_error / 0.010)
        diameter_error = abs(diameter - 0.300)
        diameter_score = 1.0 - min(1.0, diameter_error / 0.050)
        ovality_score = 1.0 - min(1.0, max(0.0, ovality_pct / 20.0))
        confidence = 0.40 * inlier_score + 0.35 * error_score + 0.15 * diameter_score + 0.10 * ovality_score
        return float(np.clip(confidence, 0.0, 1.0))

    @classmethod
    def analyse_points(cls, points, nominal_diameter=0.300):
        points = np.asarray(points, dtype=np.float64)
        if len(points) < cls.MIN_POINTS:
            return None

        compensated = cls.compensate_sensor_offset(points)

        circle = cls.ransac_circle(compensated)
        if circle is None:
            return None

        cx, cy, radius, inlier_mask = circle
        inlier_points = compensated[inlier_mask]
        if len(inlier_points) < cls.MIN_POINTS:
            return None

        refined = cls.refine_circle(inlier_points)
        if refined is not None:
            cx, cy, radius = refined

        # Fit from RANSAC inliers, but measure defects against every filtered point.
        # Otherwise RANSAC removes a dent/protrusion as an outlier and the remaining
        # nominal wall is incorrectly classified as NORMAL.
        all_distances = np.sqrt((compensated[:, 0] - cx) ** 2 + (compensated[:, 1] - cy) ** 2)
        distances = all_distances
        residuals = distances - radius
        abs_residuals = np.abs(residuals)
        circle_rms = float(np.sqrt(np.mean(residuals ** 2)))
        circle_max = float(np.max(abs_residuals))
        circle_p95 = float(np.percentile(abs_residuals, 95))

        shape_fit = cls.refine_circle(compensated)
        shape_center = shape_fit[:2] if shape_fit is not None else (cx, cy)
        ellipse = cls.fit_radial_harmonics(compensated, shape_center)
        if ellipse is not None:
            a = ellipse['major_radius']
            b = ellipse['minor_radius']
            orientation = ellipse['orientation']
            ellipse_residuals = ellipse['residuals']
            ellipse_rms = float(np.sqrt(np.mean(ellipse_residuals ** 2)))
            ellipse_max = float(np.max(ellipse_residuals))
            ellipse_p95 = float(np.percentile(ellipse_residuals, 95))
            major_axis_m = 2.0 * a
            minor_axis_m = 2.0 * b
            ovality_pct = float(((major_axis_m - minor_axis_m) / nominal_diameter) * 100.0)
        else:
            ellipse_rms = circle_rms
            ellipse_max = circle_max
            ellipse_p95 = circle_p95
            major_axis_m = 2.0 * radius
            minor_axis_m = 2.0 * radius
            ovality_pct = 0.0
            center = np.array([cx, cy])
            orientation = 0.0

        diameter = 2.0 * radius
        dmin = 2.0 * float(np.min(distances))
        dmax = 2.0 * float(np.max(distances))
        centre_offset = math.sqrt(cx ** 2 + cy ** 2)
        inlier_ratio = len(inlier_points) / len(points)

        axis_ratio = float(max(major_axis_m, minor_axis_m) / min(major_axis_m, minor_axis_m, 1e-9))
        local_deviation_fraction = float(np.mean(abs_residuals > 0.025))
        # A genuine oval is defined by a consistent major/minor axis ratio after offset correction.
        # The residual comparison is too brittle for the covariance-based ellipse fit, so use the
        # fitted ellipse ratio as the primary discriminator. A pure circle remains at ~1.0 ratio.
        if circle_max > 0.025 and local_deviation_fraction > 0.02 and ellipse_rms > 0.003:
            classification = 'LOCAL_DEFORMED'
        elif abs(ovality_pct) > 4.0 and axis_ratio > 1.05 and ellipse_rms < 0.003:
            classification = 'OVAL'
        elif diameter > nominal_diameter * 1.04:
            classification = 'ENLARGED'
        elif diameter < nominal_diameter * 0.96:
            classification = 'NARROWED'
        elif ellipse_rms > 0.010:
            classification = 'IRREGULAR'
        else:
            classification = 'NORMAL'

        return {
            'cx_m': float(cx),
            'cy_m': float(cy),
            'centre_offset_m': float(centre_offset),
            'radius_m': float(radius),
            'diameter_m': float(diameter),
            'dmin_m': float(dmin),
            'dmax_m': float(dmax),
            'major_axis_m': float(major_axis_m),
            'minor_axis_m': float(minor_axis_m),
            'ellipse_orientation_rad': float(orientation),
            'ovality_pct': float(ovality_pct),
            'radial_residuals_m': abs_residuals,
            'rms_error_m': float(circle_rms),
            'p95_error_m': float(circle_p95),
            'max_error_m': float(circle_max),
            'ellipse_rms_error_m': float(ellipse_rms),
            'ellipse_p95_error_m': float(ellipse_p95),
            'ellipse_max_error_m': float(ellipse_max),
            'inlier_ratio': float(inlier_ratio),
            'confidence': float(cls.calculate_confidence(inlier_ratio, circle_rms, diameter, ovality_pct)),
            'classification': classification,
            'circle_rms_error_m': float(circle_rms),
            'circle_max_error_m': float(circle_max),
            'circle_p95_error_m': float(circle_p95),
            'inlier_points': inlier_points,
            'filtered_points': compensated,
            'centre_xy': np.array([cx, cy], dtype=np.float64),
        }


class LidarGeometryNode(Node):
    NOMINAL_DIAMETER = 0.300
    NOMINAL_RADIUS = 0.150
    MIN_USABLE_RANGE = 0.025
    RANSAC_ITERATIONS = 600
    RANSAC_THRESHOLD = 0.006
    MIN_POINTS = 30
    MIN_INLIER_RATIO = 0.50

    def __init__(self):
        super().__init__('lidar_geometry_node')
        self.subscription = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.geometry_publisher = self.create_publisher(String, '/lidar_geometry', 10)
        self.history = deque(maxlen=5)
        self.last_filtered = None
        self.get_logger().info('LiDAR geometry processor started.')

    def temporal_filter(self, analysis):
        if analysis is None:
            return None

        metric = {
            'cx': analysis['cx_m'],
            'cy': analysis['cy_m'],
            'diameter': analysis['diameter_m'],
            'radius': analysis['radius_m'],
            'ovality_pct': analysis['ovality_pct'],
            'rms_error': analysis['rms_error_m'],
            'confidence': analysis['confidence'],
            'classification': analysis['classification'],
        }
        self.history.append(metric)

        if len(self.history) == 1:
            self.last_filtered = metric
            return analysis

        medians = {k: float(np.median([m[k] for m in self.history])) for k in ['cx', 'cy', 'diameter', 'radius', 'ovality_pct', 'rms_error', 'confidence']}
        if self.last_filtered is not None:
            filtered = {
                'cx': 0.65 * medians['cx'] + 0.35 * self.last_filtered['cx'],
                'cy': 0.65 * medians['cy'] + 0.35 * self.last_filtered['cy'],
                'diameter': 0.65 * medians['diameter'] + 0.35 * self.last_filtered['diameter'],
                'radius': 0.65 * medians['radius'] + 0.35 * self.last_filtered['radius'],
                'ovality_pct': 0.65 * medians['ovality_pct'] + 0.35 * self.last_filtered['ovality_pct'],
                'rms_error': 0.65 * medians['rms_error'] + 0.35 * self.last_filtered['rms_error'],
                'confidence': 0.65 * medians['confidence'] + 0.35 * self.last_filtered['confidence'],
            }
        else:
            filtered = medians

        analysis['cx_m'] = filtered['cx']
        analysis['cy_m'] = filtered['cy']
        analysis['diameter_m'] = filtered['diameter']
        analysis['radius_m'] = filtered['radius']
        analysis['ovality_pct'] = filtered['ovality_pct']
        analysis['rms_error_m'] = filtered['rms_error']
        analysis['confidence'] = filtered['confidence']
        analysis['centre_offset_m'] = math.sqrt(filtered['cx'] ** 2 + filtered['cy'] ** 2)
        self.last_filtered = filtered
        return analysis

    def scan_callback(self, msg: LaserScan):
        ranges = np.asarray(msg.ranges, dtype=np.float64)
        angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment

        valid = (
            np.isfinite(ranges)
            & (ranges >= msg.range_min)
            & (ranges <= msg.range_max)
            & (ranges >= self.MIN_USABLE_RANGE)
        )
        ranges = ranges[valid]
        angles = angles[valid]

        if len(ranges) < self.MIN_POINTS:
            self.get_logger().warn(f'Too few usable LiDAR points: {len(ranges)}')
            return

        x = ranges * np.cos(angles)
        # The mounted LiDAR is pitched 90° so the pipe cross-section is observed in the Y-Z plane,
        # not the X-Y plane. Project the scan into the true pipe cross-section before fitting.
        y = ranges * np.sin(angles)
        z = -ranges * np.cos(angles)
        points = np.column_stack((y, z))

        keep = CrossSectionAnalyzer.local_range_filter(ranges, window=2, threshold=0.025)
        points = points[keep]
        if len(points) < self.MIN_POINTS:
            self.get_logger().warn('Too few points after local filtering.')
            return

        analysis = CrossSectionAnalyzer.analyse_points(points, nominal_diameter=self.NOMINAL_DIAMETER)
        if analysis is None:
            self.get_logger().warn('Cross-section analysis failed.')
            return

        analysis = self.temporal_filter(analysis)

        cx = analysis['cx_m']
        cy = analysis['cy_m']
        radius = analysis['radius_m']
        diameter = analysis['diameter_m']
        centre_offset = analysis['centre_offset_m']
        rms_error = analysis['rms_error_m']
        p95_error = analysis['p95_error_m']
        max_error = analysis['max_error_m']
        ovality = analysis['ovality_pct']
        confidence = analysis['confidence']
        diameter_error = diameter - self.NOMINAL_DIAMETER
        diameter_error_percent = (diameter_error / self.NOMINAL_DIAMETER) * 100.0
        inlier_ratio = analysis['inlier_ratio']
        d_min = analysis['dmin_m']
        d_max = analysis['dmax_m']

        self.get_logger().info(
            '\n'
            '============================================================\n'
            'PIPE CROSS-SECTION\n'
            '============================================================\n'
            f'Centre              : ({cx:+.4f}, {cy:+.4f}) m\n'
            f'Centre offset       : {centre_offset:.4f} m\n'
            f'Radius              : {radius:.4f} m\n'
            f'Diameter            : {diameter:.4f} m ({diameter * 1000.0:.1f} mm)\n'
            f'Nominal diameter    : {self.NOMINAL_DIAMETER * 1000.0:.1f} mm\n'
            f'Diameter deviation  : {diameter_error * 1000.0:+.1f} mm ({diameter_error_percent:+.2f} %)\n'
            f'Dmin                : {d_min * 1000.0:.1f} mm\n'
            f'Dmax                : {d_max * 1000.0:.1f} mm\n'
            f'Ovality             : {ovality:.2f} %\n'
            f'Major/minor axes    : {analysis["major_axis_m"] * 1000.0:.1f} / {analysis["minor_axis_m"] * 1000.0:.1f} mm\n'
            f'Ellipse orientation : {analysis["ellipse_orientation_rad"]:.3f} rad\n'
            f'RMS radial error    : {rms_error * 1000.0:.2f} mm\n'
            f'95% radial error    : {p95_error * 1000.0:.2f} mm\n'
            f'Max radial error    : {max_error * 1000.0:.2f} mm\n'
            f'Input points        : {len(points)}\n'
            f'RANSAC inliers      : {len(analysis["inlier_points"])}\n'
            f'Inlier ratio        : {inlier_ratio * 100.0:.1f} %\n'
            f'Classification      : {analysis["classification"]}\n'
            f'Confidence          : {confidence * 100.0:.1f} %\n'
            '============================================================'
        )

        geometry_msg = String()
        geometry_msg.data = json.dumps({
            'stamp_sec': int(msg.header.stamp.sec),
            'stamp_nanosec': int(msg.header.stamp.nanosec),
            'cx_m': cx,
            'cy_m': cy,
            'centre_offset_m': centre_offset,
            'radius_m': radius,
            'diameter_deviation_mm': (diameter - self.NOMINAL_DIAMETER) * 1000.0,
            'ovality_pct': ovality,
            'center_offset_mm': centre_offset * 1000.0,
            'circle_max_error_m': analysis['circle_max_error_m'],
            'rms_error_m': analysis['rms_error_m'],
            'inlier_ratio': analysis['inlier_ratio'],
            'classification': analysis['classification'],
            'confidence': confidence,
        })
        self.geometry_publisher.publish(geometry_msg)

    @staticmethod
    def calculate_confidence(inlier_ratio, rms_error, diameter):
        return CrossSectionAnalyzer.calculate_confidence(inlier_ratio, rms_error, diameter)

    @staticmethod
    def local_range_filter(ranges, window=2, threshold=0.025):
        return CrossSectionAnalyzer.local_range_filter(ranges, window=window, threshold=threshold)

    @staticmethod
    def ransac_circle(points):
        return CrossSectionAnalyzer.ransac_circle(points)

    @staticmethod
    def circle_from_three_points(p1, p2, p3):
        return CrossSectionAnalyzer.circle_from_three_points(p1, p2, p3)

    @staticmethod
    def refine_circle(points):
        return CrossSectionAnalyzer.refine_circle(points)


def main(args=None):
    rclpy.init(args=args)
    node = LidarGeometryNode()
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
