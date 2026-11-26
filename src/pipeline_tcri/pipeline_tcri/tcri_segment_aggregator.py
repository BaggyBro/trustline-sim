#!/usr/bin/env python3

import json
import math
from collections import defaultdict

import rclpy
from nav_msgs.msg import Odometry
from pipeline_msgs.msg import PerceptionEvidence
from rclpy.node import Node
from std_msgs.msg import String

from catdiser_engine import CaT_DISeR_Config


# YOLO/oracle names are mapped to CaT-DISeR's structural-degradation visual channel.
# Obstacle is intentionally near zero: it is physical obstruction, not structural
# degradation, and the engine has no dedicated obstruction channel. It remains in
# the bundle's visual evidence rather than being silently discarded.
CLASS_TO_CRACK_RELEVANCE = {
    'Deformation': 0.90,
    'Obstacle': 0.05,
    'Rupture': 1.00,
    'Disconnect': 0.85,
    'Misalignment': 0.65,
    'Deposition': 0.25,
    'OVAL': 0.85,
    'LOCAL_DEFORMED': 0.90,
    'ENLARGED': 0.55,
    'NARROWED': 0.70,
    'IRREGULAR': 0.75,
    # Oracle evidence uses the scenario's zone names.
    'Oval': 0.85,
    'Dent': 0.90,
    'Protrusion': 0.90,
    'Bend': 0.65,
}


def clamp01(value):
    return max(0.0, min(1.0, float(value)))


def estimate_trend_proxy(segment_ovality, trend_window_segments=5):
    """Estimate normalized ovality slope, a lightweight non-LSTM trend proxy."""
    values = list(segment_ovality)[-max(2, int(trend_window_segments)):]
    if len(values) < 2:
        return 0.0
    x_mean = (len(values) - 1) / 2.0
    y_mean = sum(values) / len(values)
    denominator = sum((index - x_mean) ** 2 for index in range(len(values)))
    slope = sum((index - x_mean) * (value - y_mean)
                for index, value in enumerate(values)) / denominator
    return clamp01(slope * 10.0)


def aggregate_evidence(segment_id, segment_start_x, segment_end_x, lidar, vision, trend):
    lidar = list(lidar)
    vision = list(vision)
    if lidar:
        delta_diameter = sum(abs(item.diameter_deviation_mm) for item in lidar) / len(lidar)
        ovality_index = clamp01(sum(abs(item.ovality_pct) / 100.0 for item in lidar) / len(lidar))
        center_shift = sum(abs(item.center_offset_mm) for item in lidar) / len(lidar)
    else:
        delta_diameter = ovality_index = center_shift = 0.0

    if vision:
        relevance = [CLASS_TO_CRACK_RELEVANCE.get(item.defect_hypothesis, 0.0)
                     for item in vision]
        crack_probability = max(
            (item.confidence * weight for item, weight in zip(vision, relevance)),
            default=0.0,
        )
        crack_severity = max((item.geometric_severity for item in vision), default=0.0)
        cnn_confidence = max((item.confidence for item in vision), default=0.85)
    else:
        # No image detection means unknown visual evidence, not an untrusted CNN.
        crack_probability = crack_severity = 0.0
        cnn_confidence = 0.85

    return {
        'segment_id': int(segment_id),
        'segment_start_x': float(segment_start_x),
        'segment_end_x': float(segment_end_x),
        'delta_diameter': float(delta_diameter),
        'ovality_index': float(ovality_index),
        'center_shift': float(center_shift),
        'lstm_trend_score': float(estimate_trend_proxy(trend)),
        'crack_probability': float(crack_probability),
        'crack_severity': float(clamp01(crack_severity)),
        'cnn_confidence': float(clamp01(cnn_confidence)),
        # These channels are not physically simulated in this project; use the
        # engine's documented neutral defaults rather than inventing observations.
        'imu_roll_deg': 0.0,
        'imu_pitch_deg': 0.0,
        'motor_current_spike': 0.0,
        'acoustic_anomaly': 0.0,
        'temperature_celsius': 25.0,
        'humidity_percent': 60.0,
    }


class TCRISegmentAggregator(Node):
    def __init__(self):
        super().__init__('tcri_segment_aggregator')
        self.segment_length = float(CaT_DISeR_Config.SEGMENT_LENGTH_M)
        self.declare_parameter('trend_window_segments', 5)
        self.trend_window = int(self.get_parameter('trend_window_segments').value)
        self.current_segment = None
        self.current_lidar = []
        self.current_vision = []
        self.segment_ovality = []
        self.latest_x = None
        self.bundle_publisher = self.create_publisher(String, '/tcri/segment_bundle', 10)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.create_subscription(PerceptionEvidence, '/lidar_evidence', self.lidar_callback, 10)
        self.create_subscription(PerceptionEvidence, '/vision_evidence', self.vision_callback, 10)
        self.get_logger().info('TCRI segment aggregator started.')

    def odom_callback(self, message):
        x_position = float(message.pose.pose.position.x)
        segment = math.floor(x_position / self.segment_length)
        self.latest_x = x_position
        if self.current_segment is None:
            self.current_segment = segment
        elif segment > self.current_segment:
            # Only forward progress closes a segment. While the rover reverses
            # (RETREAT) its evidence stays in the current segment, so the same
            # stretch of pipe is not re-decided over and over.
            self.flush_segment()
            self.current_segment = segment
            self.current_lidar = []
            self.current_vision = []

    def lidar_callback(self, message):
        if self.current_segment is not None:
            self.current_lidar.append(message)

    def vision_callback(self, message):
        if self.current_segment is not None:
            self.current_vision.append(message)

    def flush_segment(self):
        start = self.current_segment * self.segment_length
        end = start + self.segment_length
        bundle = aggregate_evidence(
            self.current_segment, start, end,
            self.current_lidar, self.current_vision, self.segment_ovality,
        )
        self.segment_ovality.append(bundle['ovality_index'])
        self.segment_ovality = self.segment_ovality[-self.trend_window:]
        message = String()
        message.data = json.dumps(bundle)
        self.bundle_publisher.publish(message)
        self.get_logger().info(
            f'Flushed TCRI segment {self.current_segment}: '
            f'geometry={len(self.current_lidar)} vision={len(self.current_vision)}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = TCRISegmentAggregator()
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
