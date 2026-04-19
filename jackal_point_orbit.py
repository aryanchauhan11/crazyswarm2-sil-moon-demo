#!/usr/bin/env python3
"""Publish the Jackal as a point (TF + RViz marker). Holds at +2 m until /jackal_point/start_orbit."""

from __future__ import annotations

import math
import sys

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker


class JackalPointOrbit(Node):
    def __init__(self) -> None:
        super().__init__('jackal_point_orbit')
        # Declaring use_sim_time when it is already passed via --ros-args causes
        # ParameterAlreadyDeclaredException; only declare if absent (e.g. plain python3 run).
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)
        self.declare_parameter('hold_xy', [2.0, 0.0])
        self.declare_parameter('z', 0.12)
        self.declare_parameter('orbit_radius', 2.0)
        self.declare_parameter('omega', 0.12)
        self.declare_parameter('marker_scale', 0.18)

        hold = self.get_parameter('hold_xy').get_parameter_value().double_array_value
        self._hold = [float(hold[0]), float(hold[1])]
        self._z = float(self.get_parameter('z').value)
        self._R = float(self.get_parameter('orbit_radius').value)
        self._omega = float(self.get_parameter('omega').value)
        self._scale = float(self.get_parameter('marker_scale').value)

        self._tf_broadcaster = TransformBroadcaster(self)
        self._marker_pub = self.create_publisher(Marker, '/jackal_point/marker', 10)
        self._srv = self.create_service(Trigger, '/jackal_point/start_orbit', self._on_start_orbit)

        self._orbit = False
        self._t0 = None

        self.create_timer(1.0 / 30.0, self._tick)
        self.get_logger().info(
            f'Jackal point: hold at ({self._hold[0]:.2f}, {self._hold[1]:.2f}, {self._z:.2f}) m; '
            f'call `ros2 service call /jackal_point/start_orbit std_srvs/srv/Trigger` to orbit R={self._R} m.'
        )

    def _on_start_orbit(self, _req: Trigger.Request, resp: Trigger.Response) -> Trigger.Response:
        if self._orbit:
            resp.success = True
            resp.message = 'already orbiting'
            return resp
        self._orbit = True
        self._t0 = self.get_clock().now()
        resp.success = True
        resp.message = 'orbit started'
        self.get_logger().info('Orbit phase started (large circle).')
        return resp

    def _pose(self):
        if not self._orbit or self._t0 is None:
            return float(self._hold[0]), float(self._hold[1]), float(self._z)
        tau = (self.get_clock().now() - self._t0).nanoseconds * 1e-9
        th = self._omega * tau
        return self._R * math.cos(th), self._R * math.sin(th), float(self._z)

    def _tick(self) -> None:
        x, y, z = self._pose()
        now = self.get_clock().now().to_msg()

        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id = 'world'
        t.child_frame_id = 'jackal_point'
        t.transform.translation.x = x
        t.transform.translation.y = y
        t.transform.translation.z = z
        t.transform.rotation.w = 1.0
        self._tf_broadcaster.sendTransform(t)

        m = Marker()
        m.header.frame_id = 'world'
        m.header.stamp = now
        m.ns = 'jackal_point'
        m.id = 0
        m.type = Marker.SPHERE
        m.action = Marker.ADD
        m.pose.position.x = x
        m.pose.position.y = y
        m.pose.position.z = z
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = self._scale
        m.color.r = 0.2
        m.color.g = 0.55
        m.color.b = 1.0
        m.color.a = 1.0
        self._marker_pub.publish(m)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = JackalPointOrbit()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main(sys.argv)
