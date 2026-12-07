"""
ferro_workspace - shows in RViz WHERE the FERRO tool centre point can go (MarkerArray /ferro/workspace).

  * OUTER boundary : semi-transparent blue dome = maximum reach around the shoulder (J2 axis), cut at the floor
  * INNER boundary : semi-transparent red cylinder around the base axis (J1) - keep the TCP outside it:
                     inside, the shoulder singularity and the robot's own body make motion unreliable
                     (radius = parameter inner_radius, default 0.15 m: below that > 35 % of poses are singular)
  * text           : reach figures
  * points (off by default, show_points:=true): sampled reachable TCP positions coloured by dexterity
Computed once from the robot description (joint range from the URDF = the active limits file).

  ros2 run ferro_sdk ferro_workspace [--ros-args -p samples:=12000]
"""
import math
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

from ferro_sdk.guard import Guard

ARM = ["joint_%d" % i for i in range(1, 7)]


class Workspace(Node):
    def __init__(self):
        super().__init__("ferro_workspace")
        self.declare_parameter("base_frame", "world")
        self.declare_parameter("samples", 12000)
        self.declare_parameter("floor_z", 0.02)
        self.declare_parameter("show_points", False)
        self.declare_parameter("inner_radius", 0.15)
        self.declare_parameter("alpha", 0.22)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(MarkerArray, "/ferro/workspace", latched)
        self.urdf = self.srdf = None
        self.done = False
        self.create_subscription(String, "/robot_description", self._urdf, latched)
        self.create_subscription(String, "/robot_description_semantic", self._srdf, latched)
        self.create_timer(1.0, self._try)

    def _urdf(self, m):
        self.urdf = ET.fromstring(m.data)

    def _srdf(self, m):
        self.srdf = ET.fromstring(m.data)

    def _try(self):
        if self.done or self.urdf is None:
            return
        tip = "tcp"
        if self.srdf is not None:
            c = self.srdf.find("./group[@name='arm']/chain")
            tip = c.get("tip_link") if c is not None else tip
        lim = {}
        for j in self.urdf.findall("joint"):
            li = j.find("limit")
            if li is not None and j.get("name") in ARM:
                lim[j.get("name")] = {k: float(li.get(k, "nan")) for k in ("lower", "upper", "velocity")}
        if len(lim) < 6:
            return
        g = None
        for base in (self.get_parameter("base_frame").value, "base_link"):
            try:
                g = Guard(self.urdf, base, tip, ARM, lim)
                break
            except Exception:  # noqa: BLE001
                continue
        if g is None:
            return
        self.done = True
        self.publish(g, lim)

    def publish(self, g, lim):
        frame = self.get_parameter("base_frame").value
        n = int(self.get_parameter("samples").value) if self.get_parameter("show_points").value else 0
        fz = float(self.get_parameter("floor_z").value)
        rng = np.random.default_rng(7)
        lo = np.array([max(lim[j]["lower"], -math.pi) for j in ARM])     # one turn is enough for positions
        hi = np.array([min(lim[j]["upper"], math.pi) for j in ARM])
        T0, axes = g._frames([0.0] * 6)
        sh = np.array(axes[1][1])
        reach = float(np.linalg.norm(T0[:3, 3] - sh))
        pts, cols = [], []
        q = rng.uniform(lo, hi, size=(n, 6))
        for qi in q:
            p = g.fk(qi)[:3, 3]
            if p[2] < fz:
                continue
            s = g.sigma(qi)
            pts.append(p)
            cols.append((0.1, 0.75, 0.25) if s > 0.10 else ((0.95, 0.75, 0.1) if s > 0.06 else (0.9, 0.15, 0.1)))
        ma = MarkerArray()
        stamp = self.get_clock().now().to_msg()

        def mk(i, typ):
            m = Marker()
            m.header.frame_id, m.header.stamp = frame, stamp
            m.ns, m.id, m.type, m.action = "ferro_workspace", i, typ, Marker.ADD
            m.pose.orientation.w = 1.0
            return m

        alpha = float(self.get_parameter("alpha").value)
        rin = float(self.get_parameter("inner_radius").value)
        # points (optional)
        m = mk(0, Marker.POINTS)
        m.scale.x = m.scale.y = 0.012
        for p, c in zip(pts, cols):
            m.points.append(Point(x=float(p[0]), y=float(p[1]), z=float(p[2])))
            m.colors.append(ColorRGBA(r=c[0], g=c[1], b=c[2], a=0.55))
        if not pts:
            m.action = Marker.DELETE
        ma.markers.append(m)
        # dome (sphere shell around the shoulder, cut at the floor)
        d = mk(1, Marker.TRIANGLE_LIST)
        d.scale.x = d.scale.y = d.scale.z = 1.0
        d.color.r, d.color.g, d.color.b, d.color.a = 0.2, 0.6, 1.0, alpha
        nu, nv = 48, 24
        zc = float(sh[2])

        def sp(u, v):
            x = reach * math.cos(v) * math.cos(u)
            y = reach * math.cos(v) * math.sin(u)
            z = zc + reach * math.sin(v)
            return Point(x=float(sh[0] + x), y=float(sh[1] + y), z=float(max(z, 0.0)))
        vmin = math.asin(max(-1.0, (0.0 - zc) / reach))
        for i in range(nu):
            for k in range(nv):
                u0, u1 = 2 * math.pi * i / nu, 2 * math.pi * (i + 1) / nu
                v0 = vmin + (math.pi / 2 - vmin) * k / nv
                v1 = vmin + (math.pi / 2 - vmin) * (k + 1) / nv
                a, b, c_, e = sp(u0, v0), sp(u1, v0), sp(u1, v1), sp(u0, v1)
                d.points += [a, b, c_, a, c_, e]
        ma.markers.append(d)
        # floor circle of the reach
        r0 = math.sqrt(max(0.0, reach ** 2 - zc ** 2))
        c = mk(2, Marker.LINE_STRIP)
        c.scale.x = 0.006
        c.color.r, c.color.g, c.color.b, c.color.a = 0.2, 0.6, 1.0, 0.9
        for i in range(97):
            u = 2 * math.pi * i / 96
            c.points.append(Point(x=float(sh[0] + r0 * math.cos(u)), y=float(sh[1] + r0 * math.sin(u)), z=0.002))
        ma.markers.append(c)
        top = zc + reach
        # inner boundary: cylinder around the J1 axis (side wall + top cap), semi-transparent red
        ic = mk(4, Marker.TRIANGLE_LIST)
        ic.scale.x = ic.scale.y = ic.scale.z = 1.0
        ic.color.r, ic.color.g, ic.color.b, ic.color.a = 1.0, 0.25, 0.15, min(1.0, alpha + 0.1)
        nseg = 48
        for i in range(nseg):
            u0, u1 = 2 * math.pi * i / nseg, 2 * math.pi * (i + 1) / nseg
            a = Point(x=rin * math.cos(u0), y=rin * math.sin(u0), z=0.0)
            b = Point(x=rin * math.cos(u1), y=rin * math.sin(u1), z=0.0)
            a2 = Point(x=a.x, y=a.y, z=top)
            b2 = Point(x=b.x, y=b.y, z=top)
            ic.points += [a, b, b2, a, b2, a2, Point(x=0.0, y=0.0, z=top), a2, b2]
        ma.markers.append(ic)
        # outline rings (outer at floor, inner at floor and top)
        for mid, rr, zz, col in ((5, rin, 0.002, (1.0, 0.3, 0.2)), (6, rin, top, (1.0, 0.3, 0.2))):
            ring = mk(mid, Marker.LINE_STRIP)
            ring.scale.x = 0.006
            ring.color.r, ring.color.g, ring.color.b, ring.color.a = (*col, 0.9)
            for i in range(97):
                u = 2 * math.pi * i / 96
                ring.points.append(Point(x=rr * math.cos(u), y=rr * math.sin(u), z=zz))
            ma.markers.append(ring)
        t = mk(3, Marker.TEXT_VIEW_FACING)
        t.pose.position.x, t.pose.position.y, t.pose.position.z = 0.0, -r0 - 0.12, 0.08
        t.scale.z = 0.05
        t.color.r = t.color.g = t.color.b = t.color.a = 1.0
        t.text = "reach %.2f m | inner r %.2f m" % (reach, rin)
        ma.markers.append(t)
        self.pub.publish(ma)
        self.get_logger().info("workspace published: outer reach %.3f m (floor radius %.3f m), inner radius %.2f m%s"
                               % (reach, r0, rin, ", %d points" % len(pts) if pts else ""))


def main(args=None):
    rclpy.init(args=args)
    n = Workspace()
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
