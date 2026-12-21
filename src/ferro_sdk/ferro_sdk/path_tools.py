"""
ferro_sdk.path_tools - helpers for planned paths that do not need ROS (unit-tested without a robot):

  is_detour(points)             a planned joint path that leaves the straight joint line (OMPL went round something)
  tcp_time_scale(fk, pts, t, v) factor to stretch a trajectory's time so the TCP stays <= v m/s
  suggestion_poses(T, shoulder) nearby poses to try when a pose is not reachable / singular / in collision:
                                tool turned about its axis, tilted (5...30 deg), then the point moved (20...500 mm)
  mesh_for_scene(path, ...)     CAD file (STEP / IGES / STL / OBJ / PLY, or a FERRO Studio data/cad/*.npz) ->
                                vertices (m) + triangles, simplified for MoveIt collision checking
"""
import math

import numpy as np


def is_detour(points, tol_deg=3.0):
    """True when the joint path leaves the straight line from its first to its last point by more than tol_deg"""
    P = np.asarray(points, float)
    if len(P) < 3:
        return False
    a, b = P[0], P[-1]
    seg = np.linalg.norm(np.diff(P, axis=0), axis=1)
    s = np.r_[0.0, np.cumsum(seg)]
    if s[-1] < 1e-9:
        return False
    lin = a + np.outer(s / s[-1], b - a)
    return bool(np.max(np.abs(P - lin)) > math.radians(tol_deg))


def tcp_time_scale(fk, points, times, limit):
    """>= 1: factor to stretch the time so the TCP speed stays <= limit (m/s). fk(q) -> 4x4."""
    t = np.asarray(times, float)
    if len(t) < 2 or limit <= 0:
        return 1.0
    p = np.array([np.asarray(fk(q))[:3, 3] for q in points])
    dt = np.maximum(np.diff(t), 1e-9)
    v = float(np.max(np.linalg.norm(np.diff(p, axis=0), axis=1) / dt))
    return max(1.0, v / limit * 1.03)


def _rot(axis, deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    if axis == 0:
        return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    if axis == 1:
        return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def suggestion_poses(T, shoulder=(0.0, 0.0, 0.163), max_tilt=30.0):
    """[(text, 4x4)] nearest first: turned about the tool axis, tilted about tool X / Y, then the point moved
    (away from the base axis, closer to the shoulder, lower, higher)"""
    T = np.asarray(T, float)
    out = []
    for spin in (15, -15, 45, -45, 90, -90, 180):
        M = T.copy()
        M[:3, :3] = T[:3, :3] @ _rot(2, spin)
        out.append((abs(spin) * 0.5, "turned %+d deg about the tool axis" % spin, M))
    for tilt in (10, 20, 30):
        if tilt > max_tilt:
            break
        for ax, nm in ((0, "X"), (1, "Y")):
            for sg in (1, -1):
                M = T.copy()
                M[:3, :3] = T[:3, :3] @ _rot(ax, sg * tilt)
                out.append((tilt * 2.0, "tilted %+d deg about tool %s" % (sg * tilt, nm), M))
    out.sort(key=lambda c: c[0])
    p0 = T[:3, 3]
    rad = np.array([p0[0], p0[1], 0.0])
    rad = rad / np.linalg.norm(rad) if np.linalg.norm(rad) > 1e-3 else np.array([1.0, 0.0, 0.0])
    tosh = np.asarray(shoulder, float) - p0
    tosh = tosh / (np.linalg.norm(tosh) or 1.0)
    for d in (0.03, 0.08, 0.15, 0.25, 0.35, 0.5):
        for vec, nm in ((rad, "away from the base axis"), (tosh, "closer to the shoulder"),
                        (np.array([0, 0, -1.0]), "lower"), (np.array([0, 0, 1.0]), "higher")):
            M = T.copy()
            M[:3, 3] = p0 + vec * d
            out.append((100 + d * 1000, "moved %.0f mm %s" % (d * 1000, nm), M))
    return [(t, M) for _c, t, M in out]


def mesh_for_scene(path, max_triangles=20000, scale=1.0, units=None):
    """vertices (m, float) and triangles (int) of a CAD file for a MoveIt collision mesh.
    units: None = from the file (STEP / IGES) or auto (mesh files: mm when > 20 units across) | 'mm' | 'm' | 'inch'"""
    from ferro_sdk import cadmodel
    if str(path).lower().endswith(".npz"):                       # cached by FERRO Studio (Workspace tab)
        z = np.load(path)
        V, F = z["v"].astype(float), z["f"].astype(np.int64)
        V, F = cadmodel._merge(V, F, 1e-6)
        V, F, _C = cadmodel.simplify(V, F, None, max_triangles)
    else:
        (V, F, C), unit = cadmodel.read_any(str(path))
        if units and not str(path).lower().endswith((".step", ".stp", ".iges", ".igs", ".brep")):
            k = {"mm": 0.001, "m": 1.0, "inch": 0.0254}[units]
            V = V * (k / (0.001 if unit == "mm" else 1.0))
        V, F, _C = cadmodel.simplify(V, F, C, max_triangles)
    return np.asarray(V, float) * float(scale), np.asarray(F, np.int64)
