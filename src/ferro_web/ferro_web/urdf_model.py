"""
ferro_web.urdf_model - turn the robot's URDF into what the web page needs to DRAW the arm, computed on the NUC.

The browser gets only: one mesh per link (by number, no file names) + a colour, and every frame the world pose
of each mesh (x y z qx qy qz qw). Joint origins, axes, limits, inertia and the URDF text stay on the NUC.
Pure Python (math only), no extra packages.
"""
import math
import os
import xml.etree.ElementTree as ET


def _f(s, n=3, d=0.0):
    v = [float(x) for x in (s or "").split()]
    return v if len(v) == n else [d] * n


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def _axis_angle(a, q):
    n = math.sqrt(sum(x * x for x in a)) or 1.0
    x, y, z = (v / n for v in a)
    c, s, C = math.cos(q), math.sin(q), 1 - math.cos(q)
    return [[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
            [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
            [z * x * C - y * s, z * y * C + x * s, c + z * z * C]]


def _T(R=None, t=(0, 0, 0)):
    R = R or [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
    return [R[0] + [t[0]], R[1] + [t[1]], R[2] + [t[2]], [0, 0, 0, 1]]


def _mul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def _quat(T):
    m00, m01, m02, m10, m11, m12, m20, m21, m22 = T[0][0], T[0][1], T[0][2], T[1][0], T[1][1], T[1][2], \
        T[2][0], T[2][1], T[2][2]
    tr = m00 + m11 + m22
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        return [(m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s, 0.25 * s]
    if m00 > m11 and m00 > m22:
        s = math.sqrt(1.0 + m00 - m11 - m22) * 2
        return [0.25 * s, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s]
    if m11 > m22:
        s = math.sqrt(1.0 + m11 - m00 - m22) * 2
        return [(m01 + m10) / s, 0.25 * s, (m12 + m21) / s, (m02 - m20) / s]
    s = math.sqrt(1.0 + m22 - m00 - m11) * 2
    return [(m02 + m20) / s, (m12 + m21) / s, 0.25 * s, (m10 - m01) / s]


def _origin(el):
    o = el.find("origin") if el is not None else None
    if o is None:
        return _T()
    return _T(_rpy(*_f(o.get("rpy"))), _f(o.get("xyz")))


def resolve(uri, pkg_dir):
    """package://pkg/path -> file; .dae -> .stl next to it (the page draws STL)."""
    if uri.startswith("package://"):
        pkg, _, rel = uri[len("package://"):].partition("/")
        base = pkg_dir(pkg)
        if not base:
            return None
        path = os.path.join(base, rel)
    elif uri.startswith("file://"):
        path = uri[len("file://"):]
    else:
        path = uri
    root, ext = os.path.splitext(path)
    if ext.lower() != ".stl":
        path = root + ".stl"
    return path if os.path.isfile(path) else None


class UrdfModel:
    def __init__(self, urdf_xml, pkg_dir):
        r = ET.fromstring(urdf_xml)
        self.joints = {}           # child link -> joint info
        for j in r.findall("joint"):
            ax = j.find("axis")
            self.joints[j.find("child").get("link")] = {
                "name": j.get("name"), "type": j.get("type"), "parent": j.find("parent").get("link"),
                "T": _origin(j), "axis": _f(ax.get("xyz") if ax is not None else "1 0 0"),
                "mimic": (j.find("mimic").get("joint"), float(j.find("mimic").get("multiplier") or 1),
                          float(j.find("mimic").get("offset") or 0)) if j.find("mimic") is not None else None}
        self.meshes = []           # {"link", "file", "T" (visual origin), "scale", "color"}
        mats = {m.get("name"): m for m in r.findall("material")}
        for link in r.findall("link"):
            for v in link.findall("visual"):
                g = v.find("geometry/mesh")
                if g is None:
                    continue
                f = resolve(g.get("filename", ""), pkg_dir)
                if not f:
                    continue
                col = [0.9, 0.91, 0.93]
                m = v.find("material")
                if m is not None:
                    c = m.find("color") if m.find("color") is not None else \
                        (mats.get(m.get("name")).find("color") if mats.get(m.get("name")) is not None else None)
                    if c is not None:
                        col = _f(c.get("rgba"), 4, 1.0)[:3]
                self.meshes.append({"link": link.get("name"), "file": f, "T": _origin(v),
                                    "scale": _f(g.get("scale"), 3, 1.0) if g.get("scale") else [1, 1, 1],
                                    "color": [round(x, 3) for x in col]})
        self.links = {link.get("name") for link in r.findall("link")}

    def info(self):
        """What the page may know: mesh numbers, scale, colour."""
        return [{"id": i, "scale": m["scale"], "color": m["color"]} for i, m in enumerate(self.meshes)]

    def poses(self, q):
        """q: {joint_name: rad} -> [[x,y,z,qx,qy,qz,qw] per mesh] in the root frame."""
        cache = {}

        def world(link, depth=0):
            if link in cache:
                return cache[link]
            j = self.joints.get(link)
            if j is None or depth > 64:
                T = _T()
            else:
                T = _mul(world(j["parent"], depth + 1), j["T"])
                v = q.get(j["name"], 0.0)
                if j["mimic"]:
                    v = q.get(j["mimic"][0], 0.0) * j["mimic"][1] + j["mimic"][2]
                if j["type"] in ("revolute", "continuous"):
                    T = _mul(T, _T(_axis_angle(j["axis"], v)))
                elif j["type"] == "prismatic":
                    T = _mul(T, _T(None, [a * v for a in j["axis"]]))
            cache[link] = T
            return T

        out = []
        for m in self.meshes:
            T = _mul(world(m["link"]), m["T"])
            out.append([round(T[0][3], 5), round(T[1][3], 5), round(T[2][3], 5)] +
                       [round(x, 5) for x in _quat(T)])
        return out

    def joint_axes(self, q, names):
        """For the collision guard's load correction (stays on the NUC): world origin + axis of each named joint
        and the 4x4 world frame of the last joint's child link (flange). Returns ([(o, z)], F) as numpy arrays."""
        import numpy as np
        cache, child = {}, {j["name"]: c for c, j in self.joints.items()}

        def world(link, depth=0):
            if link in cache:
                return cache[link]
            j = self.joints.get(link)
            if j is None or depth > 64:
                T = _T()
            else:
                T = _mul(world(j["parent"], depth + 1), j["T"])
                v = q.get(j["name"], 0.0)
                if j["mimic"]:
                    v = q.get(j["mimic"][0], 0.0) * j["mimic"][1] + j["mimic"][2]
                if j["type"] in ("revolute", "continuous"):
                    T = _mul(T, _T(_axis_angle(j["axis"], v)))
                elif j["type"] == "prismatic":
                    T = _mul(T, _T(None, [a * v for a in j["axis"]]))
            cache[link] = T
            return T

        out = []
        for n in names:
            c = child[n]
            j = self.joints[c]
            T = np.array(_mul(world(j["parent"]), j["T"]))          # joint frame (axis rotates about it)
            a = np.asarray(j["axis"], float)
            out.append((T[:3, 3], T[:3, :3] @ (a / (np.linalg.norm(a) or 1.0))))
        return out, np.array(world(child[names[-1]]))
