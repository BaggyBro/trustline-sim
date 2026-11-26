#!/usr/bin/env python3

import json

import rclpy
from nav_msgs.msg import Odometry
from pipeline_msgs.msg import PerceptionEvidence
from rclpy.node import Node
from std_msgs.msg import String


def clamp01(value):
    return max(0.0, min(1.0, float(value)))


def normalize_geometric_severity(ovality_pct, circle_max_error_m):
    ovality_component = abs(float(ovality_pct)) / 20.0
    residual_component = float(circle_max_error_m) / 0.05
    return clamp01(max(ovality_component, residual_component))


def evidence_from_geometry(geometry, odom_x, stamp):
    evidence = PerceptionEvidence()
    evidence.source = 'lidar'
    evidence.defect_hypothesis = str(geometry['classification'])
    evidence.confidence = clamp01(geometry.get('confidence', 0.0))
    evidence.x_position = float(odom_x)
    evidence.x_uncertainty = 0.05
    evidence.geometric_severity = normalize_geometric_severity(
        geometry.get('ovality_pct', 0.0),
        geometry.get('circle_max_error_m', 0.0),
    )
    evidence.diameter_deviation_mm = float(geometry.get('diameter_deviation_mm', 0.0))
    evidence.ovality_pct = float(geometry.get('ovality_pct', 0.0))
    evidence.center_offset_mm = float(
        geometry.get('center_offset_mm', geometry.get('centre_offset_m', 0.0) * 1000.0)
    )
    evidence.stamp = stamp
    return evidence


class LidarEvidenceAdapter(Node):
    def __init__(self):
        super().__init__('lidar_evidence_adapter')
        import os
        self.noise_std = float(os.environ.get('PHASE_A_LIDAR_NOISE', 0.0))
        self.ramped_noise_start_x = float(os.environ.get('PHASE_A_RAMP_START', -1.0))
        self.ramped_noise_end_x = float(os.environ.get('PHASE_A_RAMP_END', -1.0))
        self.latest_odom_x = None
        self.odom_subscription = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)
        self.geometry_subscription = self.create_subscription(
            String, '/lidar_geometry', self.geometry_callback, 10)
        self.publisher = self.create_publisher(PerceptionEvidence, '/lidar_evidence', 10)
        self.get_logger().info('LiDAR evidence adapter started.')

    def odom_callback(self, message):
        self.latest_odom_x = message.pose.pose.position.x

    def geometry_callback(self, message):
        if self.latest_odom_x is None:
            self.get_logger().warn('Dropping LiDAR geometry until odometry is available.')
            return
        try:
            geometry = json.loads(message.data)
            
            # Apply ramped noise
            import random
            current_noise = self.noise_std
            if self.ramped_noise_start_x >= 0 and self.ramped_noise_end_x > self.ramped_noise_start_x:
                if self.latest_odom_x >= self.ramped_noise_start_x:
                    progress = min(1.0, (self.latest_odom_x - self.ramped_noise_start_x) / (self.ramped_noise_end_x - self.ramped_noise_start_x))
                    current_noise = self.noise_std + progress * 5.0  # Ramps up significantly
                    
            geometry['ovality_pct'] = geometry.get('ovality_pct', 0.0) + random.gauss(0, current_noise)
            geometry['circle_max_error_m'] = geometry.get('circle_max_error_m', 0.0) + random.gauss(0, current_noise * 0.01)
            geometry['center_offset_mm'] = geometry.get('center_offset_mm', 0.0) + random.gauss(0, current_noise)
            
            stamp = self.get_clock().now().to_msg()
            evidence = evidence_from_geometry(geometry, self.latest_odom_x, stamp)
        except (json.JSONDecodeError, KeyError, TypeError, ValueError) as error:
            self.get_logger().error(f'Invalid LiDAR geometry for evidence: {error}')
            return
        self.publisher.publish(evidence)


def main(args=None):
    rclpy.init(args=args)
    node = LidarEvidenceAdapter()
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
