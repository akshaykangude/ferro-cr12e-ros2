#!/usr/bin/env python3
"""
joint_axes.py - draws every joint's ROTATION AXIS in RViz (arrow + rotation ring + label "J1".."J6").

Reads /robot_description, publishes visualization_msgs/MarkerArray on /ferro/joint_axes (latched).
Markers are frame-locked to each joint's child link, so they follow the robot without TF lookups.
Started by display.launch.py and the MoveIt RViz launch; in RViz: MarkerArray display "JointAxes".

  ros2 run ferro_description joint_axes.py
"""
import math
import xml.etree.ElementTree as ET

import rclpy
from geometry_msgs.msg import Point, Vector3
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

ARROW = ColorRGBA(r=1.0, g=0.78, b=0.05, a=0.95)      # amber: rotation axis
RING = ColorRGBA(r=1.0, g=0.55, b=0.0, a=0.9)          # orange: positive rotation direction
TEXT = ColorRGBA(r=1.0, g=1.0, b=1.0, a=0.95)


def _perp(a):
    """Two unit vectors perpendicular to a."""
    ax, ay, az = a
    t = (1.0, 0.0, 0.0) if abs(ax) < 0.9 else (0.0, 1.0, 0.0)
    u = (ay * t[2] - az * t[1], az * t[0] - ax * t[2], ax * t[1] - ay * t[0])
    n = math.sqrt(sum(c * c for c in u))
    u = tuple(c / n for c in u)
    v = (ay * u[2] - az * u[1], az * u[0] - ax * u[2], ax * u[1] - ay * u[0])
    return u, v


class JointAxes(Node):
    def __init__(self):
        super().__init__("joint_axes")
        self.declare_parameter("scale", 1.0)
        self.declare_parameter("arm_only", False)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(MarkerArray, "/ferro/joint_axes", latched)
        self.create_subscription(String, "/robot_description", self.on_urdf, latched)

    def on_urdf(self, msg):
        try:
            root = ET.fromstring(msg.data)
        except ET.ParseError as e:
            self.get_logger().error("bad URDF: %s" % e)
            return
        s = float(self.get_parameter("scale").value)
        arm_only = bool(self.get_parameter("arm_only").value)
        out = MarkerArray()
        clear = Marker(action=Marker.DELETEALL)
        out.markers.append(clear)
        k = 0
        for j in root.findall("joint"):
            if j.get("type") not in ("revolute", "continuous", "prismatic"):
                continue
            name = j.get("name")
            if arm_only and "joint_" not in name:
                continue
            child = j.find("child").get("link")
            ax = j.find("axis")
            a = tuple(float(v) for v in (ax.get("xyz") if ax is not None else "1 0 0").split())
            n = math.sqrt(sum(c * c for c in a)) or 1.0
            a = tuple(c / n for c in a)
            big = "joint_" in name and name[-1] in "123"
            arm = "joint_" in name
            L = (0.40 if big else 0.27) * s if arm else 0.06 * s          # long enough to leave the housings
            label = "J" + name.rsplit("_", 1)[1] if arm else name.replace("ee_", "").replace("_joint", "")

            arr = Marker(ns="axis", id=k, type=Marker.ARROW, action=Marker.ADD, frame_locked=True)
            arr.header.frame_id = child
            arr.points = [Point(x=-a[0] * L * 0.3, y=-a[1] * L * 0.3, z=-a[2] * L * 0.3),
                          Point(x=a[0] * L, y=a[1] * L, z=a[2] * L)]
            arr.scale = Vector3(x=0.012 * s, y=0.026 * s, z=0.04 * s)
            arr.color = ARROW
            out.markers.append(arr)

            if j.get("type") != "prismatic":                      # ring with arrow head = +rotation
                u, v = _perp(a)
                r = (0.10 if big else 0.07) * s
                c0 = [a[i] * L * 0.82 for i in range(3)]          # ring sits near the arrow tip, outside the housing
                ring = Marker(ns="rotation", id=k, type=Marker.LINE_STRIP, action=Marker.ADD, frame_locked=True)
                ring.header.frame_id = child
                ring.scale.x = 0.006 * s
                ring.color = RING
                for i in range(0, 271, 10):
                    t = math.radians(i)
                    ring.points.append(Point(x=c0[0] + r * (math.cos(t) * u[0] + math.sin(t) * v[0]),
                                             y=c0[1] + r * (math.cos(t) * u[1] + math.sin(t) * v[1]),
                                             z=c0[2] + r * (math.cos(t) * u[2] + math.sin(t) * v[2])))
                out.markers.append(ring)
                t = math.radians(270)
                p0 = [c0[i] + r * (math.cos(t) * u[i] + math.sin(t) * v[i]) for i in range(3)]
                tang = [-math.sin(t) * u[i] + math.cos(t) * v[i] for i in range(3)]
                head = Marker(ns="rotation_head", id=k, type=Marker.ARROW, action=Marker.ADD, frame_locked=True)
                head.header.frame_id = child
                head.points = [Point(x=p0[0], y=p0[1], z=p0[2]),
                               Point(x=p0[0] + tang[0] * 0.035 * s, y=p0[1] + tang[1] * 0.035 * s,
                                     z=p0[2] + tang[2] * 0.035 * s)]
                head.scale = Vector3(x=0.0, y=0.02 * s, z=0.03 * s)
                head.color = RING
                out.markers.append(head)

            txt = Marker(ns="label", id=k, type=Marker.TEXT_VIEW_FACING, action=Marker.ADD, frame_locked=True)
            txt.header.frame_id = child
            txt.pose.position.x, txt.pose.position.y, txt.pose.position.z = (c * (L + 0.04 * s) for c in a)
            txt.pose.orientation.w = 1.0
            txt.scale.z = 0.05 * s
            txt.color = TEXT
            txt.text = label
            out.markers.append(txt)
            k += 1
        self.pub.publish(out)
        self.get_logger().info("joint axes for %d joints on /ferro/joint_axes" % k)


def main():
    rclpy.init()
    n = JointAxes()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, getattr(rclpy.executors, "ExternalShutdownException", KeyboardInterrupt)):
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
