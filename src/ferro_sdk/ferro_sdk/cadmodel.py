"""
ferro_sdk.cadmodel - CAD models in the robot workspace (same code as the FERRO Studio SDK, ferro.cadmodel) (fixtures, machines, conveyors, other robots ...).

Import  STEP / STP / IGES / IGS / BREP (gmsh + OpenCascade, bundled), STL (binary + ASCII), OBJ, PLY.
        Runs in its own process (python -m ferro.cadmodel <cad file> <out.npz>) so a big file never slows the robot
        control; progress lines "PROGRESS <0-100> <text>", then "DONE <out.npz>" or "ERROR <text>".
Result  one .npz per model (cached in data/cad):
          display mesh  v, f, n, c   (<= ~60 000 triangles, flat shaded, colours from the CAD file if it has them)
          light mesh    lv, lf, lc   (<= ~8 000 triangles - software view)
          distance field sdf (metres, float16) on a voxel grid (origin sdf_o, voxel size sdf_s): distance from any
                        point to the model's material (inside = 0), used for collision checks: a robot capsule
                        (segment + radius) collides when the distance along its axis is below radius + margin.
        All in the MODEL frame, metres. Placement (position, roll/pitch/yaw, scale) is applied at run time, so moving
        or turning a model costs nothing.
CadModel  loads an .npz and answers distance queries in the world (robot base) frame.
"""
import math
import os
import sys
import time

import numpy as np

CAD_EXT = (".step", ".stp", ".iges", ".igs", ".brep", ".stl", ".obj", ".ply")
DMAX = 0.15                       # distances are exact up to 0.15 m; farther = "far" (more than any capsule radius)


def _say(progress, pct, text):
    if progress:
        progress(int(pct), text)


# ----------------------------------------------------------------------------------------------- readers
def read_brep(path, progress=None):
    """STEP / IGES / BREP through gmsh (OpenCascade). -> V (m), F, per-face colour (uint8 rgb) or None"""
    import gmsh
    gmsh.initialize(["-noenv"], readConfigFiles=False)
    try:
        gmsh.option.setNumber("General.Terminal", 0)
        gmsh.option.setNumber("General.AbortOnError", 0)
        gmsh.option.setString("Geometry.OCCTargetUnit", "M")              # metres, whatever the file uses
        for k in ("OCCFixDegenerated", "OCCFixSmallEdges", "OCCFixSmallFaces"):
            gmsh.option.setNumber("Geometry." + k, 1)
        gmsh.option.setNumber("Geometry.OCCImportLabels", 1)              # colours / names from the file
        _say(progress, 5, "reading the CAD file (OpenCascade) ...")
        gmsh.model.occ.importShapes(path)
        gmsh.model.occ.synchronize()
        x0, y0, z0, x1, y1, z1 = gmsh.model.getBoundingBox(-1, -1)
        size = max(x1 - x0, y1 - y0, z1 - z0, 1e-6)
        nsurf = len(gmsh.model.getEntities(2))
        _say(progress, 40, "%d faces, %.2f x %.2f x %.2f m - meshing ..." % (nsurf, x1 - x0, y1 - y0, z1 - z0))
        gmsh.option.setNumber("Mesh.MeshSizeMin", size / 120.0)
        gmsh.option.setNumber("Mesh.MeshSizeMax", size / 12.0)
        gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 0)
        gmsh.option.setNumber("Mesh.Algorithm", 5)                        # Delaunay: fast and robust
        gmsh.option.setNumber("Mesh.MaxNumThreads1D", 1)
        gmsh.option.setNumber("Mesh.MaxNumThreads2D", 1)
        try:
            gmsh.model.mesh.generate(2)
        except Exception:  # noqa: BLE001  - a few broken faces: the rest is meshed, keep it
            pass
        _say(progress, 65, "collecting triangles ...")
        tags, xyz, _ = gmsh.model.mesh.getNodes()
        xyz = np.asarray(xyz, float).reshape(-1, 3)
        idx = np.zeros(int(tags.max()) + 1 if len(tags) else 1, np.int64)
        idx[tags] = np.arange(len(tags))
        F, C, any_col = [], [], False
        for _d, s in gmsh.model.getEntities(2):
            et, _t, nodes = gmsh.model.mesh.getElements(2, s)
            for e, n in zip(et, nodes):
                if e != 2:                                                 # 3-node triangles only
                    continue
                tri = idx[np.asarray(n, np.int64).reshape(-1, 3)]
                F.append(tri)
                try:
                    r, g, b, _a = gmsh.model.getColor(2, s)
                except Exception:  # noqa: BLE001
                    r = g = b = 0
                if (r, g, b) in ((0, 0, 0), (0, 0, 255)):                  # gmsh default = no colour in the file
                    r, g, b = 190, 192, 198                                  # -> neutral light grey
                else:
                    any_col = True
                C.append(np.tile([r, g, b], (len(tri), 1)))
        if not F:
            raise ValueError("no surface could be meshed")
        F = np.concatenate(F)
        C = np.concatenate(C).astype(np.uint8) if any_col else None
        return xyz, F, C
    finally:
        gmsh.finalize()


def read_stl(path):
    with open(path, "rb") as fh:
        data = fh.read()
    if len(data) >= 84:
        n = int(np.frombuffer(data[80:84], np.uint32)[0])
        if 84 + 50 * n == len(data):                                       # binary
            rec = np.frombuffer(data[84:], np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]), n)
            V = rec["v"].reshape(-1, 3).astype(float)
            return V, np.arange(len(V)).reshape(-1, 3), None
    txt = data.decode("latin-1").split()
    V = [[float(txt[i + 1]), float(txt[i + 2]), float(txt[i + 3])] for i, w in enumerate(txt) if w == "vertex"]
    V = np.array(V, float)
    return V, np.arange(len(V) - len(V) % 3).reshape(-1, 3), None


def read_obj(path):
    V, F = [], []
    with open(path, "r", errors="replace") as fh:
        for ln in fh:
            if ln.startswith("v "):
                V.append([float(x) for x in ln.split()[1:4]])
            elif ln.startswith("f "):
                ids = [int(t.split("/")[0]) for t in ln.split()[1:]]
                ids = [i - 1 if i > 0 else len(V) + i for i in ids]
                for k in range(1, len(ids) - 1):                          # fan triangulation of polygons
                    F.append([ids[0], ids[k], ids[k + 1]])
    return np.array(V, float), np.array(F, np.int64), None


def read_ply(path):
    with open(path, "rb") as fh:
        head, props, nv, nf, fmt = [], [], 0, 0, "ascii"
        while True:
            ln = fh.readline().decode("latin-1").strip()
            head.append(ln)
            p = ln.split()
            if not p:
                continue
            if p[0] == "format":
                fmt = p[1]
            elif p[0] == "element":
                cur = p[1]
                if cur == "vertex":
                    nv = int(p[2])
                elif cur == "face":
                    nf = int(p[2])
            elif p[0] == "property" and cur == "vertex":
                props.append(p[1])
            elif p[0] == "end_header":
                break
        tmap = {"float": "f4", "float32": "f4", "double": "f8", "uchar": "u1", "uint8": "u1", "int": "i4",
                "int32": "i4", "short": "i2", "ushort": "u2", "char": "i1", "uint": "u4"}
        if fmt == "ascii":
            rows = fh.read().decode("latin-1").split("\n")
            V = np.array([[float(x) for x in r.split()[:3]] for r in rows[:nv]], float)
            F = []
            for r in rows[nv:nv + nf]:
                ids = [int(x) for x in r.split()[1:]]
                F += [[ids[0], ids[k], ids[k + 1]] for k in range(1, len(ids) - 1)]
            return V, np.array(F, np.int64), None
        end = "<" if "little" in fmt else ">"
        vt = np.dtype([("p%d" % i, end + tmap[t]) for i, t in enumerate(props)])
        vert = np.frombuffer(fh.read(vt.itemsize * nv), vt)
        V = np.column_stack([vert["p0"], vert["p1"], vert["p2"]]).astype(float)
        F = []
        raw = fh.read()
        off = 0
        for _ in range(nf):                                               # assumes 'list uchar int vertex_indices'
            k = raw[off]
            ids = np.frombuffer(raw[off + 1:off + 1 + 4 * k], end + "i4")
            off += 1 + 4 * k
            F += [[ids[0], ids[j], ids[j + 1]] for j in range(1, k - 1)]
        return V, np.array(F, np.int64), None


def read_any(path, progress=None):
    ext = os.path.splitext(path)[1].lower()
    if ext in (".step", ".stp", ".iges", ".igs", ".brep"):
        return read_brep(path, progress), "m"
    _say(progress, 10, "reading the mesh file ...")
    V, F, C = {".stl": read_stl, ".obj": read_obj, ".ply": read_ply}[ext](path)
    if len(F) == 0:
        raise ValueError("the file contains no triangles")
    ext_size = float(np.max(V.max(0) - V.min(0)))
    unit = "mm" if ext_size > 20.0 else "m"          # mesh files have no unit: > 20 units across = millimetres
    if unit == "mm":
        V = V / 1000.0
    return (V, F, C), unit


# ----------------------------------------------------------------------------------------------- processing
def _merge(V, F, tol):
    key = np.round(V / tol).astype(np.int64)
    _, first, inv = np.unique(key, axis=0, return_index=True, return_inverse=True)
    return V[first], inv.ravel()[F]


def simplify(V, F, C, max_tris):
    """vertex clustering (per colour, so colours stay exact) until <= max_tris triangles."""
    diag = float(np.linalg.norm(V.max(0) - V.min(0))) or 1.0
    if C is None:
        C = np.full((len(F), 3), 190, np.uint8)
    _, mat = np.unique(C, axis=0, return_inverse=True)
    mat = mat.ravel()
    cell = diag / 400.0
    for _ in range(40):
        vk = np.floor(V / cell).astype(np.int64)
        tri = vk[F]                                                         # (n, 3, 3) cell of each corner
        key = np.concatenate([tri.reshape(-1, 3), np.repeat(mat, 3)[:, None]], 1)
        u, inv = np.unique(key, axis=0, return_inverse=True)
        inv = inv.ravel().reshape(-1, 3)
        ok = (inv[:, 0] != inv[:, 1]) & (inv[:, 1] != inv[:, 2]) & (inv[:, 0] != inv[:, 2])
        nf = inv[ok]
        nf_sorted = np.sort(nf, axis=1)
        _, keep = np.unique(nf_sorted, axis=0, return_index=True)
        if len(keep) <= max_tris or len(F) <= max_tris:
            break
        cell *= 1.3
    if len(F) <= max_tris:
        return V, F, C
    nv = np.zeros((len(u), 3))
    cnt = np.zeros(len(u))
    np.add.at(nv, inv.ravel(), V[F].reshape(-1, 3))
    np.add.at(cnt, inv.ravel(), 1)
    nv /= cnt[:, None]
    keep = np.sort(keep)
    return nv, nf[keep], C[ok][keep]


def flat(V, F, C):
    """unshared vertices with face normals (crisp CAD look). -> v, f, n, c (per vertex)"""
    tri = V[F]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1), 1e-12)[:, None]
    v = tri.reshape(-1, 3).astype(np.float32)
    f = np.arange(len(v), dtype=np.int32).reshape(-1, 3)
    return v, f, np.repeat(n, 3, 0).astype(np.float32), np.repeat(C, 3, 0).astype(np.uint8)


def surface_points(V, F, spacing):
    """points on every triangle, at most 'spacing' apart (corners, edge points and inner points)."""
    tri = V[F]
    e = np.maximum(np.linalg.norm(tri[:, 1] - tri[:, 0], axis=1), np.linalg.norm(tri[:, 2] - tri[:, 0], axis=1))
    e = np.maximum(e, np.linalg.norm(tri[:, 2] - tri[:, 1], axis=1))
    k = np.clip(np.ceil(e / spacing).astype(int), 1, 200)
    out = [tri.reshape(-1, 3)]
    for kk in np.unique(k):
        if kk <= 1:
            continue
        sel = tri[k == kk]
        a, b = np.meshgrid(np.arange(kk + 1), np.arange(kk + 1))
        m = (a + b) <= kk
        w1, w2 = a[m] / kk, b[m] / kk
        w0 = 1 - w1 - w2
        p = (sel[:, None, 0] * w0[None, :, None] + sel[:, None, 1] * w1[None, :, None] +
             sel[:, None, 2] * w2[None, :, None])
        out.append(p.reshape(-1, 3))
    return np.concatenate(out)


def distance_field(V, F, progress=None, max_voxels=3.0e6):
    """voxel grid around the model: distance (m) to the material, 0 inside closed solids. -> sdf, origin, step"""
    lo, hi = V.min(0), V.max(0)
    ext = float(np.max(hi - lo))
    step = float(np.clip(ext / 160.0, 0.008, 0.05))
    pad = DMAX + 2 * step
    while True:
        dims = np.ceil((hi - lo + 2 * pad) / step).astype(int) + 1
        if np.prod(dims) <= max_voxels:
            break
        step *= 1.15
        pad = DMAX + 2 * step
    origin = lo - pad
    _say(progress, 72, "collision model: %d x %d x %d voxels of %.0f mm ..." % (*dims, step * 1000))
    P = surface_points(V, F, step * 0.5)
    ijk = np.clip(np.floor((P - origin) / step).astype(int), 0, dims - 1)
    occ = np.zeros(dims, bool)
    occ[ijk[:, 0], ijk[:, 1], ijk[:, 2]] = True
    # outside = flood from the grid border through empty voxels; the rest (surface + enclosed) is material
    _say(progress, 78, "filling closed solids ...")
    out = np.zeros(dims, bool)
    out[0, :, :] = out[-1, :, :] = out[:, 0, :] = out[:, -1, :] = out[:, :, 0] = out[:, :, -1] = True
    out &= ~occ
    free = ~occ
    for _ in range(int(dims.sum()) * 2):
        grow = out.copy()
        grow[1:] |= out[:-1]
        grow[:-1] |= out[1:]
        grow[:, 1:] |= out[:, :-1]
        grow[:, :-1] |= out[:, 1:]
        grow[:, :, 1:] |= out[:, :, :-1]
        grow[:, :, :-1] |= out[:, :, 1:]
        grow &= free
        if np.array_equal(grow, out):
            break
        out = grow
    solid = ~out
    _say(progress, 88, "distances ...")
    big = np.float32(DMAX + step)
    d = np.where(solid, np.float32(0.0), big).astype(np.float32)
    offs = [(a, b, c) for a in (-1, 0, 1) for b in (-1, 0, 1) for c in (-1, 0, 1) if (a, b, c) != (0, 0, 0)]
    for _ in range(int(math.ceil(DMAX / step)) + 2):                       # chamfer distance (26 neighbours)
        prev = d.copy()
        for a, b, c in offs:
            w = np.float32(step * math.sqrt(a * a + b * b + c * c))
            src = prev[max(0, -a):dims[0] - max(0, a), max(0, -b):dims[1] - max(0, b),
                       max(0, -c):dims[2] - max(0, c)]
            dst = d[max(0, a):dims[0] - max(0, -a), max(0, b):dims[1] - max(0, -b), max(0, c):dims[2] - max(0, -c)]
            np.minimum(dst, src + w, out=dst)
        if np.array_equal(prev, d):
            break
    # a voxel holds the distance of its centre; material can be up to half a voxel diagonal closer
    d = np.maximum(d - np.float32(step * 0.87), 0.0)
    return d.astype(np.float16), origin, step


def import_cad(path, out_npz, max_tris=60000, light_tris=8000, progress=None):
    t0 = time.time()
    (V, F, C), unit = read_any(path, progress)
    _say(progress, 68, "%d triangles read - building the collision model ..." % len(F))
    sdf, so, ss = distance_field(V, F, progress)
    _say(progress, 94, "light display meshes ...")
    v1, f1, c1 = simplify(V, F, C, max_tris)
    v, f, n, c = flat(v1, f1, c1)
    v2, f2, c2 = simplify(v1, f1, c1, light_tris)
    lv, lf, _ln, lc = flat(v2, f2, c2)
    np.savez_compressed(out_npz, v=v, f=f, n=n, c=c, lv=lv, lf=lf, lc=lc, sdf=sdf, sdf_o=so, sdf_s=np.float64(ss),
                        lo=V.min(0), hi=V.max(0), src=os.path.basename(path), unit=unit,
                        tris_in=np.int64(len(F)), secs=np.float64(time.time() - t0))
    _say(progress, 100, "done: %d triangles shown, %.0f s" % (len(f), time.time() - t0))
    return out_npz


# ----------------------------------------------------------------------------------------------- run time
def rpy_matrix(rpy_deg):
    r, p, y = [math.radians(v) for v in rpy_deg]
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


class CadModel:
    """a placed CAD model: d = model.dist(points_world) -> distance to its material (m)"""

    def __init__(self, item, base_dir):
        self.item = item
        self.name = item.get("name", "model")
        path = item["file"] if os.path.isabs(item["file"]) else os.path.join(base_dir, item["file"])
        z = np.load(path)
        self.sdf = z["sdf"].astype(np.float32)
        self.so, self.ss = np.asarray(z["sdf_o"], float), float(z["sdf_s"])
        self.lo, self.hi = np.asarray(z["lo"], float), np.asarray(z["hi"], float)
        self.dims = np.array(self.sdf.shape)
        self.collision = bool(item.get("collision", True))
        self.set_pose(item.get("xyz", [0, 0, 0]), item.get("rpy_deg", [0, 0, 0]), item.get("scale", 1.0))

    def set_pose(self, xyz, rpy_deg, scale=1.0):
        self.R = rpy_matrix(rpy_deg)
        self.t = np.asarray(xyz, float)
        self.s = float(scale) or 1.0
        c = np.array([[x, y, z] for x in (self.lo[0], self.hi[0]) for y in (self.lo[1], self.hi[1])
                      for z in (self.lo[2], self.hi[2])])
        w = (c * self.s) @ self.R.T + self.t
        self.wlo, self.whi = w.min(0), w.max(0)                                # world bounding box

    def T(self):
        T = np.eye(4)
        T[:3, :3] = self.R * self.s
        T[:3, 3] = self.t
        return T

    def dist(self, P):
        P = np.atleast_2d(P)
        loc = ((P - self.t) @ self.R) / self.s                                   # world -> model frame
        g = (loc - self.so) / self.ss - 0.5
        i = np.floor(g).astype(int)
        inside = np.all((i >= 0) & (i < self.dims - 1), axis=1)
        d = np.full(len(P), DMAX * 2, float)
        if inside.any():                                                         # trilinear interpolation
            ii, ff = i[inside], g[inside] - i[inside]
            acc = 0.0
            for a in (0, 1):
                for b in (0, 1):
                    for c in (0, 1):
                        w = ((ff[:, 0] if a else 1 - ff[:, 0]) * (ff[:, 1] if b else 1 - ff[:, 1]) *
                             (ff[:, 2] if c else 1 - ff[:, 2]))
                        acc = acc + w * self.sdf[ii[:, 0] + a, ii[:, 1] + b, ii[:, 2] + c]
            d[inside] = acc
        return d * self.s

    def near(self, lo, hi, r):
        """quick reject: does the box lo..hi (world), grown by r, touch this model's bounding box?"""
        return bool(np.all(hi + r >= self.wlo) and np.all(lo - r <= self.whi))


def load_models(items, base_dir, log=None):
    out = []
    for it in items or []:
        try:
            out.append(CadModel(it, base_dir))
        except Exception as e:  # noqa: BLE001
            if log:
                log("workspace model '%s' not loaded: %s" % (it.get("name"), e), "warning")
    return out


def main(argv):
    if len(argv) < 3:
        print("usage: python -m ferro.cadmodel <cad file> <out.npz> [max_triangles]")
        return 2

    log = open(argv[2] + ".progress", "w", encoding="utf-8")          # FERRO Studio reads this (no console)

    def say(line):
        log.write(line + "\n")
        log.flush()
        try:
            print(line, flush=True)
        except Exception:  # noqa: BLE001  - pythonw: no stdout
            pass
    try:
        import_cad(argv[1], argv[2], int(argv[3]) if len(argv) > 3 else 60000,
                   progress=lambda p, t: say("PROGRESS %d %s" % (p, t)))
        say("DONE %s" % argv[2])
        return 0
    except Exception as e:  # noqa: BLE001
        say("ERROR %s: %s" % (type(e).__name__, e))
        return 1
    finally:
        log.close()


if __name__ == "__main__":
    sys.exit(main(sys.argv))
