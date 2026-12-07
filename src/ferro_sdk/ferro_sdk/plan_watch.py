"""
ferro_plan_watch - checks EVERY plan MoveIt makes (also the ones you make in RViz with the MotionPlanning panel)
for joint range and singularities, and warns:  console (GUARD/RViz), /ferro/warnings, and a red text in RViz
(Marker display on /ferro/guard_marker).

  ros2 run ferro_sdk ferro_plan_watch            (started by real.launch.py)

RViz plans cannot be changed from outside, so here it only WARNS. Moves sent through the SDK / REST API /
ferro_cli / topic inputs are also CORRECTED (see ferro_sdk.guard).
"""
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from moveit_msgs.msg import DisplayTrajectory
from std_msgs.msg import String
from visualization_msgs.msg import Marker

from ferro_sdk.guard import Guard


class PlanWatch(Node):
    def __init__(self):
        super().__init__("ferro_plan_watch")
        self.declare_parameter("base_frame", "world")
        self.declare_parameter("arm_group", "arm")
        self.urdf = self.srdf = None
        self.guard = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/robot_description", self._urdf, latched)
        self.create_subscription(String, "/robot_description_semantic", self._srdf, latched)
        self.create_subscription(DisplayTrajectory, "/display_planned_path", self._plan, 10)
        self.warn_pub = self.create_publisher(String, "/ferro/warnings", 10)
        self.marker = self.create_publisher(Marker, "/ferro/guard_marker", latched)
        self.get_logger().info("watching MoveIt / RViz plans for joint range + singularities")

    def _urdf(self, m):
        self.urdf = ET.fromstring(m.data)
        self.guard = None

    def _srdf(self, m):
        self.srdf = ET.fromstring(m.data)
        self.guard = None

    def _get_guard(self):
        if self.guard is None and self.urdf is not None and self.srdf is not None:
            grp = self.get_parameter("arm_group").value
            g = self.srdf.find("./group[@name='%s']/chain" % grp)
            tip = g.get("tip_link") if g is not None else "tool0"
            names, limits = [], {}
            for j in self.urdf.findall("joint"):
                lim = j.find("limit")
                if lim is not None and j.get("type") in ("revolute", "continuous"):
                    limits[j.get("name")] = {k: float(lim.get(k, "nan")) for k in ("lower", "upper", "velocity")}
            names = ["joint_%d" % i for i in range(1, 7)]
            for base in (self.get_parameter("base_frame").value, "base_link"):
                try:
                    self.guard = Guard(self.urdf, base, tip, names, limits)
                    break
                except Exception:  # noqa: BLE001
                    continue
        return self.guard

    def _plan(self, m):
        g = self._get_guard()
        if g is None or not m.trajectory:
            return
        warns = []
        for t in m.trajectory:
            jt = t.joint_trajectory
            if not jt.points:
                continue
            times = [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in jt.points]
            rep = g.check_path(list(jt.joint_names), [list(p.positions) for p in jt.points], times)
            warns += rep["warnings"]
            # the goal itself
            warns += g.check_goal([jt.points[-1].positions[list(jt.joint_names).index(n)] for n in g.names])[1]
        mk = Marker()
        mk.header.frame_id = self.get_parameter("base_frame").value
        mk.header.stamp = self.get_clock().now().to_msg()
        mk.ns, mk.id, mk.type = "ferro_guard", 0, Marker.TEXT_VIEW_FACING
        mk.pose.position.z = 1.75
        mk.pose.orientation.w = 1.0
        mk.scale.z = 0.05
        if warns:
            for w in warns:
                self.get_logger().warn("PLAN CHECK: " + w)
                self.warn_pub.publish(String(data="plan check: " + w))
            mk.text = "PLAN WARNING:\n" + "\n".join(w[:90] for w in warns[:3])
            mk.color.r, mk.color.g, mk.color.b, mk.color.a = 0.9, 0.1, 0.1, 1.0
        else:
            mk.text = "plan OK: in range, no singularity"
            mk.color.r, mk.color.g, mk.color.b, mk.color.a = 0.1, 0.6, 0.2, 1.0
            self.get_logger().info("PLAN CHECK: OK (in range, no singularity)")
        self.marker.publish(mk)


def main(args=None):
    rclpy.init(args=args)
    n = PlanWatch()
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
