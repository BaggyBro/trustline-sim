#!/usr/bin/env python3

import numpy as np

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class ScanDiagnostic(Node):

    def __init__(self):
        super().__init__('scan_diagnostic')

        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.callback,
            10
        )

        self.done = False

    def callback(self, msg):

        if self.done:
            return

        self.done = True

        ranges = np.asarray(msg.ranges, dtype=float)

        angles = (
            msg.angle_min
            + np.arange(len(ranges))
            * msg.angle_increment
        )

        valid = (
            np.isfinite(ranges)
            & (ranges >= msg.range_min)
            & (ranges <= msg.range_max)
        )

        ranges = ranges[valid]
        angles = angles[valid]

        # LiDAR scan-plane coordinates
        x = ranges * np.cos(angles)
        y = ranges * np.sin(angles)

        print()
        print('==============================================')
        print('LIDAR SCAN DIAGNOSTIC')
        print('==============================================')

        print(f'Total measurements : {len(msg.ranges)}')
        print(f'Valid measurements : {len(ranges)}')

        print()
        print('Range statistics:')
        print(f'  Minimum : {ranges.min():.4f} m')
        print(f'  Maximum : {ranges.max():.4f} m')
        print(f'  Mean    : {ranges.mean():.4f} m')
        print(f'  Median  : {np.median(ranges):.4f} m')

        print()
        print('Cartesian scan bounds:')
        print(f'  X min : {x.min():.4f} m')
        print(f'  X max : {x.max():.4f} m')
        print(f'  Y min : {y.min():.4f} m')
        print(f'  Y max : {y.max():.4f} m')

        print()
        print('Expected simulation geometry:')
        print('  Pipe centre Z : 0.1500 m')
        print('  LiDAR Z       : 0.0400 m')
        print('  Expected centre in LiDAR frame: (-0.1100, 0.0000) m')
        print('  Expected radius: 0.1500 m')

        print()
        print('Selected measurements:')

        sample_angles = [
            -180,
            -150,
            -120,
            -90,
            -60,
            -30,
            0,
            30,
            60,
            90,
            120,
            150,
            180
        ]

        for deg in sample_angles:

            target = np.deg2rad(deg)

            index = np.argmin(
                np.abs(
                    (
                        msg.angle_min
                        + np.arange(len(msg.ranges))
                        * msg.angle_increment
                    )
                    - target
                )
            )

            value = msg.ranges[index]

            print(
                f'  {deg:>4} deg : {value:.4f} m'
            )

        print()
        print('==============================================')

        if rclpy.ok():
            rclpy.shutdown()


def main(args=None):

    rclpy.init(args=args)

    node = ScanDiagnostic()

    rclpy.spin(node)


if __name__ == '__main__':
    main()
