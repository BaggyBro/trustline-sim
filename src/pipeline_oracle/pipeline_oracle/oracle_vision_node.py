#!/usr/bin/env python3

import random

import rclpy
from nav_msgs.msg import Odometry
from pipeline_msgs.msg import GroundTruthDefect, GroundTruthDefectArray, PerceptionEvidence
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


def clamp01(value):
    return max(0.0, min(1.0, float(value)))


def evidence_for_defect(defect, rover_x, noise_std=0.05, dropout_rate=0.0, rng=None, stamp=None):
    if not defect.x_start <= rover_x <= defect.x_end:
        return None
    rng = rng or random
    if rng.random() < dropout_rate:
        return None
    noise = rng.gauss(0.0, noise_std)
    evidence = PerceptionEvidence()
    evidence.source = 'vision_oracle'
    evidence.defect_hypothesis = defect.defect_type
    evidence.confidence = clamp01(defect.severity + noise)
    evidence.x_position = float(rover_x)
    evidence.x_uncertainty = max(0.01, (defect.x_end - defect.x_start) / 2.0)
    evidence.geometric_severity = clamp01(defect.severity + noise)
    if stamp is not None:
        evidence.stamp = stamp
    return evidence


class OracleVisionNode(Node):
    def __init__(self):
        super().__init__('oracle_vision')
        import os
        self.noise_std = float(os.environ.get('PHASE_A_VIS_NOISE', 0.0))
        self.dropout_rate = float(os.environ.get('PHASE_A_VIS_DROPOUT', 0.0))
        self.ramped_noise_start_x = float(os.environ.get('PHASE_A_RAMP_START', -1.0))
        self.ramped_noise_end_x = float(os.environ.get('PHASE_A_RAMP_END', -1.0))
        self.defects = []
        self.rover_x = None
        self.publisher = self.create_publisher(PerceptionEvidence, '/vision_evidence', 10)
        self.defect_subscription = self.create_subscription(
            GroundTruthDefectArray,
            '/ground_truth/defects',
            self.defects_callback,
            QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )
        self.odom_subscription = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)
        self.get_logger().info('Oracle vision source started.')

    def defects_callback(self, message):
        self.defects = list(message.defects)

    def odom_callback(self, message):
        self.rover_x = message.pose.pose.position.x
        if not self.defects:
            return
        stamp = self.get_clock().now().to_msg()
        for defect in self.defects:
            current_noise = self.noise_std
            current_dropout = self.dropout_rate
            if self.ramped_noise_start_x >= 0 and self.ramped_noise_end_x > self.ramped_noise_start_x:
                if self.rover_x >= self.ramped_noise_start_x:
                    progress = min(1.0, (self.rover_x - self.ramped_noise_start_x) / (self.ramped_noise_end_x - self.ramped_noise_start_x))
                    current_noise = self.noise_std * (1.0 + 5.0 * progress)
                    current_dropout = self.dropout_rate + (1.0 - self.dropout_rate) * progress * 0.8
                    
            evidence = evidence_for_defect(
                defect,
                self.rover_x,
                current_noise,
                current_dropout,
                stamp=stamp,
            )
            if evidence is not None:
                self.publisher.publish(evidence)


def main(args=None):
    rclpy.init(args=args)
    node = OracleVisionNode()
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
