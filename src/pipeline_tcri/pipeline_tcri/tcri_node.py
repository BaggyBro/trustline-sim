#!/usr/bin/env python3

import json

import rclpy
from nav_msgs.msg import Odometry
from pipeline_msgs.msg import RoverDirective, TCRISegmentReport
from rclpy.node import Node
from std_msgs.msg import Float32, String

from catdiser_engine import CaT_DISeR
from pipeline_tcri.action_executor import ActionExecutor


def result_to_report(result, segment_id, segment_start, segment_end, stamp):
    report = TCRISegmentReport()
    report.segment_id = segment_id
    report.segment_start_x = segment_start
    report.segment_end_x = segment_end
    report.failure_probability = result['failure_probability']
    report.optimal_action = result['optimal_action']
    report.escalation_level = result['escalation_level']
    report.trust_mean = result['trust_mean']
    report.trust_velocity_mean = result['trust_velocity_mean']
    latent = result['latent_states']
    report.causal_label = latent['causal_label']
    report.p_structural_degradation = latent['P_SD']
    report.p_sensor_fault = latent['P_SF']
    report.p_rover_fault = latent['P_RF']
    report.p_environmental = latent['P_ED']
    factors = result['top_causal_factors']
    report.top_causal_factor_names = [factor for factor, _ in factors]
    report.top_causal_factor_scores = [score for _, score in factors]
    report.explainability_report = result['explainability_report']
    report.stamp = stamp
    return report


class TCRINode(Node):
    def __init__(self):
        super().__init__('tcri')
        self.declare_parameter('retreat_distance_m', 0.3)
        self.declare_parameter('rescan_pause_sec', 2.0)
        self.declare_parameter(
            'speed_for_action',
            '{"CONTINUE": 1.0, "SLOW": 0.3, "STOP_RESCAN": 0.0, "RETREAT": -0.3}',
        )
        speed_parameter = self.get_parameter('speed_for_action').value
        try:
            self.speed_for_action = json.loads(speed_parameter)
        except (TypeError, json.JSONDecodeError) as error:
            self.get_logger().fatal(f'speed_for_action must be a JSON object: {error}')
            raise
        self.executor = ActionExecutor(
            self.speed_for_action,
            retreat_distance_m=float(self.get_parameter('retreat_distance_m').value),
            rescan_pause_ns=int(float(self.get_parameter('rescan_pause_sec').value) * 1e9),
        )
        self.engine = CaT_DISeR()
        self.rover_x = None
        self.report_publisher = self.create_publisher(
            TCRISegmentReport, '/tcri/segment_report', 10)
        self.directive_publisher = self.create_publisher(RoverDirective, '/directive', 10)
        self.override_publisher = self.create_publisher(Float32, '/nav/speed_override', 10)
        self.create_subscription(String, '/tcri/segment_bundle', self.bundle_callback, 10)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.create_timer(0.1, self.motion_timer_callback)
        self.get_logger().info('TCRI CaT-DISeR engine started and persists across segments.')

    def odom_callback(self, message):
        self.rover_x = float(message.pose.pose.position.x)
        scale = self.executor.on_odom(self.rover_x)
        if scale is not None:
            self.publish_motion('CONTINUE', scale, 'Retreat clearance reached')

    def motion_timer_callback(self):
        scale = self.executor.on_tick(self.get_clock().now().nanoseconds)
        if scale is not None:
            self.publish_motion('CONTINUE', scale, 'Rescan pause complete')

    def bundle_callback(self, message):
        try:
            bundle = json.loads(message.data)
            segment_id = int(bundle.pop('segment_id'))
            segment_start = float(bundle.pop('segment_start_x'))
            segment_end = float(bundle.pop('segment_end_x'))
            result = self.engine.analyze_segment(
                segment_id=segment_id, **bundle, verbose=False)
        except (json.JSONDecodeError, KeyError, TypeError, ValueError) as error:
            self.get_logger().fatal(f'Invalid TCRI segment bundle: {error}')
            raise

        self.publish_report(result, segment_id, segment_start, segment_end)
        action = result['optimal_action']
        scale = self.executor.start(
            action, self.rover_x, self.get_clock().now().nanoseconds)
        self.publish_motion(action, scale, (
            f'{result["latent_states"]["causal_label"]} / '
            f'{result["escalation_level"]}'
        ), result=result)
        if action in {'STOP_RESCAN', 'RETREAT'}:
            self.get_logger().warn(result['explainability_report'])

    def publish_report(self, result, segment_id, start, end):
        report = result_to_report(
            result, segment_id, start, end, self.get_clock().now().to_msg())
        self.report_publisher.publish(report)

    def publish_motion(self, action, scale, reason, result=None):
        directive = RoverDirective()
        directive.action = action
        directive.target_linear_x = scale
        directive.reason = reason
        directive.related_defect_type = ''
        directive.x_position = self.rover_x or 0.0
        directive.stamp = self.get_clock().now().to_msg()
        self.directive_publisher.publish(directive)
        override = Float32()
        override.data = scale
        self.override_publisher.publish(override)
        self.get_logger().info(f'TCRI directive {action}: speed scale {scale:.2f} ({reason})')


def main(args=None):
    rclpy.init(args=args)
    node = TCRINode()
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
