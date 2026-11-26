#!/usr/bin/env python3

import json

import rclpy
from nav_msgs.msg import Odometry
from pipeline_msgs.msg import PerceptionEvidence
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from vision_msgs.msg import Detection2D, Detection2DArray


def clamp01(value):
    return max(0.0, min(1.0, float(value)))


def detection_to_evidence(class_name, confidence, bbox_center_x, image_width, fov_rad, odom_x, radius_m, stamp):
    bearing = ((float(bbox_center_x) / float(image_width)) - 0.5) * float(fov_rad)
    evidence = PerceptionEvidence()
    evidence.source = 'vision_yolo'
    evidence.defect_hypothesis = str(class_name)
    evidence.confidence = clamp01(confidence)
    evidence.x_position = float(odom_x)
    # The detection is assumed to lie on the inner wall; LiDAR radius supplies
    # the concurrent depth scale for the image-column bearing estimate.
    evidence.x_uncertainty = max(0.01, float(radius_m) * abs(bearing))
    evidence.geometric_severity = clamp01(confidence)
    evidence.stamp = stamp
    return evidence


class YoloEvidenceAdapter(Node):
    def __init__(self):
        super().__init__('yolo_evidence_adapter')
        self.declare_parameter('camera_fov_rad', 1.5708)
        self.declare_parameter('image_width', 640)
        self.camera_fov = float(self.get_parameter('camera_fov_rad').value)
        self.image_width = int(self.get_parameter('image_width').value)
        self.latest_odom_x = None
        self.latest_radius_m = 0.15
        self.publisher = self.create_publisher(PerceptionEvidence, '/vision_evidence', 10)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.create_subscription(String, '/lidar_geometry', self.geometry_callback, 10)
        self.create_subscription(Detection2DArray, '/yolo/detections', self.detection_callback, 10)
        self.get_logger().info('YOLO evidence adapter started.')

    def odom_callback(self, message):
        self.latest_odom_x = message.pose.pose.position.x

    def geometry_callback(self, message):
        try:
            self.latest_radius_m = float(json.loads(message.data)['radius_m'])
        except (json.JSONDecodeError, KeyError, TypeError, ValueError) as error:
            self.get_logger().error(f'Invalid LiDAR geometry for YOLO depth: {error}')

    def detection_callback(self, message):
        if self.latest_odom_x is None:
            self.get_logger().warn('Dropping YOLO detection until odometry is available.')
            return
        for detection in message.detections:
            if not detection.results:
                continue
            hypothesis = detection.results[0].hypothesis
            evidence = detection_to_evidence(
                hypothesis.class_id,
                hypothesis.score,
                detection.bbox.center.position.x,
                self.image_width,
                self.camera_fov,
                self.latest_odom_x,
                self.latest_radius_m,
                message.header.stamp,
            )
            self.publisher.publish(evidence)


def main(args=None):
    rclpy.init(args=args)
    node = YoloEvidenceAdapter()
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
