#!/usr/bin/env python3

import json
import os

import rclpy
from ament_index_python.packages import get_package_share_directory
from pipeline_msgs.msg import GroundTruthDefect, GroundTruthDefectArray
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


def build_ground_truth_message(payload):
    defects = payload['defects']
    if not isinstance(defects, list):
        raise ValueError('defects must be a JSON list')
    message = GroundTruthDefectArray()
    for defect_data in defects:
        defect = GroundTruthDefect()
        defect.defect_type = str(defect_data['defect_type'])
        defect.x_start = float(defect_data['x_start'])
        defect.x_end = float(defect_data['x_end'])
        defect.severity = float(defect_data['severity'])
        defect.size_params_json = str(defect_data['size_params_json'])
        defect.orientation_deg = float(defect_data['orientation_deg'])
        message.defects.append(defect)
    return message


class GroundTruthPublisher(Node):
    def __init__(self):
        super().__init__('ground_truth_publisher')
        default_path = os.path.join(
            get_package_share_directory('pipeline_rover_description'),
            'scenarios',
            'scenario_baseline_ground_truth.json',
        )
        self.declare_parameter('ground_truth_file', default_path)
        ground_truth_file = self.get_parameter('ground_truth_file').value
        self.publisher = self.create_publisher(
            GroundTruthDefectArray,
            '/ground_truth/defects',
            QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )
        self.publish_ground_truth(ground_truth_file)

    def publish_ground_truth(self, path):
        try:
            with open(path, encoding='utf-8') as ground_truth_file:
                payload = json.load(ground_truth_file)
            message = build_ground_truth_message(payload)
            self.publisher.publish(message)
            self.get_logger().info(
                f'Published {len(message.defects)} ground-truth defects from {path}'
            )
        except (OSError, KeyError, TypeError, ValueError, json.JSONDecodeError) as error:
            self.get_logger().fatal(f'Failed to load ground truth from {path}: {error}')
            raise


def main(args=None):
    rclpy.init(args=args)
    node = GroundTruthPublisher()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
