#!/usr/bin/env python3

import os
import time

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose


class YoloInferenceNode(Node):
    def __init__(self):
        super().__init__('yolo_inference')
        self.declare_parameter(
            'model_path', os.path.expanduser('~/pipeline_ws/yolo_model/best.pt'))
        self.declare_parameter('inference_every_n_frames', 3)
        self.model_path = self.get_parameter('model_path').value
        self.frame_interval = max(1, int(self.get_parameter('inference_every_n_frames').value))
        if not os.path.isfile(self.model_path):
            self.get_logger().fatal(f'YOLO model does not exist: {self.model_path}')
            raise FileNotFoundError(self.model_path)
        try:
            from ultralytics import YOLO
            self.model = YOLO(self.model_path)
        except Exception as error:
            self.get_logger().fatal(f'Failed to load YOLO model {self.model_path}: {error}')
            raise
        self.frame_count = 0
        self.inference_times_ms = []
        self.detection_publisher = self.create_publisher(
            Detection2DArray, '/yolo/detections', 10)
        self.annotated_publisher = self.create_publisher(Image, '/yolo/annotated', 10)
        self.subscription = self.create_subscription(
            Image, '/camera/image_raw', self.image_callback, 10)
        self.get_logger().info(
            f'YOLO loaded from {self.model_path}; inference every {self.frame_interval} frames'
        )

    def image_callback(self, message):
        self.frame_count += 1
        if self.frame_count % self.frame_interval != 0:
            return
        if message.encoding not in {'rgb8', 'bgr8'}:
            self.get_logger().error(f'Unsupported camera encoding: {message.encoding}')
            return
        channels = 3
        expected_size = message.height * message.step
        if len(message.data) < expected_size:
            self.get_logger().error('Camera image data is shorter than its declared step/height')
            return
        frame = np.frombuffer(message.data, dtype=np.uint8).reshape(
            (message.height, message.step))[:, :message.width * channels]
        frame = frame.reshape((message.height, message.width, channels))
        try:
            started = time.perf_counter()
            results = self.model.predict(frame, verbose=False)
            self.inference_times_ms.append((time.perf_counter() - started) * 1000.0)
            result = results[0]
        except Exception as error:
            self.get_logger().error(f'YOLO inference failed: {error}')
            return
        if len(self.inference_times_ms) == 100:
            times = sorted(self.inference_times_ms)
            self.get_logger().info(
                f'YOLO inference over last 100 frames: mean '
                f'{sum(times) / len(times):.1f} ms, p95 {times[94]:.1f} ms')
            self.inference_times_ms = []

        detections = Detection2DArray()
        detections.header = message.header
        for box in result.boxes:
            class_id = int(box.cls[0].item())
            confidence = float(box.conf[0].item())
            x_min, y_min, x_max, y_max = [float(value) for value in box.xyxy[0].tolist()]
            detection = Detection2D()
            detection.bbox.center.position.x = (x_min + x_max) / 2.0
            detection.bbox.center.position.y = (y_min + y_max) / 2.0
            detection.bbox.size_x = x_max - x_min
            detection.bbox.size_y = y_max - y_min
            hypothesis = ObjectHypothesisWithPose()
            hypothesis.hypothesis.class_id = str(self.model.names[class_id])
            hypothesis.hypothesis.score = confidence
            detection.results.append(hypothesis)
            detections.detections.append(detection)
        self.detection_publisher.publish(detections)

        annotated = result.plot()
        annotated_message = Image()
        annotated_message.header = message.header
        annotated_message.height = annotated.shape[0]
        annotated_message.width = annotated.shape[1]
        annotated_message.encoding = 'bgr8'
        annotated_message.is_bigendian = 0
        annotated_message.step = annotated.shape[1] * 3
        annotated_message.data = annotated.tobytes()
        self.annotated_publisher.publish(annotated_message)


def main(args=None):
    rclpy.init(args=args)
    node = YoloInferenceNode()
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
