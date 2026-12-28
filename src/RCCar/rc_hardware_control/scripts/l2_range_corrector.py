#!/usr/bin/env python3
"""L2 range corrector: the driver's cloud with this L2's range error taken out
(l2_range.py has the measurements).

    /unilidar/cloud -> /unilidar/cloud_corrected

The odometry, the costmaps, the viewer's cloud and the Perception watchdog use
the corrected cloud; bags record the driver's. Only x, y and z change.

Parameters: input_topic, output_topic, divisor (1.0: no correction).
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import dtype_from_fields

from rc_hardware_control.l2_range import CORRECTED_CLOUD, DIVISOR, RAW_CLOUD, correct_fields


class RangeCorrector(Node):
    def __init__(self):
        super().__init__('l2_range_corrector')
        self.declare_parameter('input_topic', RAW_CLOUD)
        self.declare_parameter('output_topic', CORRECTED_CLOUD)
        self.declare_parameter('divisor', DIVISOR)
        input_topic, output_topic, self._divisor = (
            self.get_parameter(name).value for name in ('input_topic', 'output_topic', 'divisor'))
        if self._divisor <= 0:
            raise ValueError('divisor must be positive')
        # Reliable both ways, as the driver publishes and Point-LIO subscribes.
        self._publisher = self.create_publisher(PointCloud2, output_topic, 10)
        self.create_subscription(PointCloud2, input_topic, self._on_cloud, 10)
        self.get_logger().info(f'{input_topic} -> {output_topic}: distances divided by {self._divisor:g}')

    def _on_cloud(self, msg):
        dtype = dtype_from_fields(msg.fields, point_step=msg.point_step)
        msg.data = correct_fields(msg.data, dtype, self._divisor)
        self._publisher.publish(msg)


def main():
    rclpy.init()
    node = RangeCorrector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
