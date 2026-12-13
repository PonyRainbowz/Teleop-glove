"""
Rigged 3D hand for fit tests: WebXR generic-hand (right), from the W3C webxr-input-profiles
repo (W3C Software and Document License).  Loads the mesh + skin, scales it, converts it to the
glove frame and poses it with linear-blend skinning.

Glove frame (same as finger_part.py hand layout): X toward the little finger, Y toward the
fingertips, Z up out of the back of the hand, mm.  Origin: middle-finger MCP joint centre
projected up onto the skin (Z = 0 at the dorsal skin over the middle knuckle).
"""
import os
import numpy as np
import pygltflib

HERE = os.path.dirname(os.path.abspath(__file__))
GLB = os.path.join(HERE, "handmodel", "right.glb")
FINGERS = ["thumb", "index", "middle", "ring", "little"]
NODE = {"thumb": "thumb", "index": "index-finger", "middle": "middle-finger",
        "ring": "ring-finger", "little": "pinky-finger"}
BONES = ["metacarpal", "phalanx-proximal", "phalanx-intermediate", "phalanx-distal", "tip"]


def _quat(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _acc(g, blob, i):
    a = g.accessors[i]
    bv = g.bufferViews[a.bufferView]
    comp = {5126: np.float32, 5123: np.uint16, 5121: np.uint8, 5125: np.uint32}[a.componentType]
    n = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4, "MAT4": 16}[a.type]
    off = (bv.byteOffset or 0) + (a.byteOffset or 0)
    stride = bv.byteStride or n * np.dtype(comp).itemsize
    raw = np.frombuffer(blob, dtype=np.uint8, count=stride * (a.count - 1) + n * np.dtype(comp).itemsize, offset=off)
    out = np.lib.stride_tricks.as_strided(raw.view(np.uint8), shape=(a.count, n * np.dtype(comp).itemsize),
                                          strides=(stride, 1)).copy().view(comp).reshape(a.count, n)
    return out


def load_raw():
    g = pygltflib.GLTF2().load(GLB)
    blob = g.binary_blob()
    prim = g.meshes[0].primitives[0]
    V = _acc(g, blob, prim.attributes.POSITION).astype(float)
    F = _acc(g, blob, prim.indices).reshape(-1, 3).astype(int)
    J = _acc(g, blob, prim.attributes.JOINTS_0).astype(int)
    W = _acc(g, blob, prim.attributes.WEIGHTS_0).astype(float)
    skin = g.skins[0]
    IBM = _acc(g, blob, skin.inverseBindMatrices).reshape(-1, 4, 4).transpose(0, 2, 1)
    names, M = [], []
    for j in skin.joints:
        n = g.nodes[j]
        T = np.eye(4)
        T[:3, :3] = _quat(n.rotation)
        T[:3, 3] = n.translation
        names.append(n.name)
        M.append(T)
    return dict(V=V, F=F, J=J, W=W, IBM=IBM, names=names, M=np.array(M))


if __name__ == "__main__":
    r = load_raw()
    print("verts", r["V"].shape, "faces", r["F"].shape)
    print("bbox", r["V"].min(0), r["V"].max(0))
    err = max(np.abs(r["M"][i] @ r["IBM"][i] - np.eye(4)).max() for i in range(len(r["M"])))
    print("bind check |M*IBM - I| max", err)
    for i, n in enumerate(r["names"]):
        R = r["M"][i][:3, :3]
        print(f"{n:36s} pos {np.round(r['M'][i][:3,3]*1000,1)}  X {np.round(R[:,0],2)} Y {np.round(R[:,1],2)} Z {np.round(R[:,2],2)}")


# ---------------------------------------------------------------------------------------
# Glove frame, scaling and posing
# ---------------------------------------------------------------------------------------
P = np.array([[0, 0, 1], [0, -1, 0], [1, 0, 0]], float)   # model (x,y,z) -> glove (X,Y,Z)
CHAIN = {f: [f"{NODE[f]}-{b}" for b in BONES] for f in FINGERS if f != "thumb"}
CHAIN["thumb"] = ["thumb-metacarpal", "thumb-phalanx-proximal", "thumb-phalanx-distal", "thumb-tip"]


class Hand:
    """Skinned hand in glove coordinates (mm).  scale: multiply the model by this."""

    def __init__(self, scale=1.0):
        import trimesh
        r = load_raw()
        self.raw, self.scale = r, scale
        self.idx = {n: i for i, n in enumerate(r["names"])}
        self.mesh0 = trimesh.Trimesh(r["V"], r["F"], process=False)
        # origin: middle MCP joint centre, projected onto the dorsal skin
        i = self.idx["middle-finger-phalanx-proximal"]
        p, d = r["M"][i][:3, 3], r["M"][i][:3, 1]
        self.origin = p + d * self._ray(p, d)
        self.h = {}   # dorsal skin height above each joint centre (glove mm), rest pose
        for n, i in self.idx.items():
            if n == "wrist" or n.endswith("tip"):
                continue
            p, d = r["M"][i][:3, 3], r["M"][i][:3, 1]
            self.h[n] = self._ray(p, d) * 1000 * scale

    def _ray(self, p, d):
        loc, _, _ = self.mesh0.ray.intersects_location([p], [d])
        return float(np.min(np.linalg.norm(loc - p, axis=1)))

    def to_glove(self, pts):
        return (np.asarray(pts) - self.origin) @ P.T * 1000 * self.scale

    def dir_to_glove(self, v):
        return np.asarray(v) @ P.T

    # ---- posing ------------------------------------------------------------------------
    def pose(self, angles=None):
        """angles: {finger: dict(mcp=, pip=, dip=, abd=)} in degrees, ADDED to the rest pose.
        Flexion + = fingertip toward the palm.  Abduction + = toward the little finger.
        Returns world joint matrices (model frame, metres)."""
        M = self.raw["M"].copy()
        for f, a in (angles or {}).items():
            ch = [self.idx[n] for n in CHAIN[f]]
            # joints: proximal phalanx origin = MCP, intermediate origin = PIP, distal = DIP
            for k, key in ((1, "mcp"), (2, "pip"), (3, "dip")):
                ang = a.get(key, 0.0)
                abd = a.get("abd", 0.0) if key == "mcp" else 0.0
                if not ang and not abd:
                    continue
                J = M[ch[k]]
                o = J[:3, 3]
                R = np.eye(3)
                if ang:     # flex: rotate about the bone's local X so the tip goes palmar (-Y)
                    R = _axis_angle(J[:3, 0], -np.radians(ang)) @ R
                if abd:     # abduction about the dorsal axis (local Y); sign checked below
                    R = _axis_angle(J[:3, 1], np.radians(abd) * self._abd_sign()) @ R
                for c in ch[k:]:
                    T = M[c].copy()
                    T[:3, :3] = R @ T[:3, :3]
                    T[:3, 3] = o + R @ (T[:3, 3] - o)
                    M[c] = T
        return M

    def _abd_sign(self):
        # + abduction must move the fingertip toward glove +X (= model +Z)
        i = self.idx["middle-finger-phalanx-proximal"]
        J = self.raw["M"][i]
        tip = -J[:3, 2]
        return 1.0 if np.cross(J[:3, 1], tip)[2] > 0 else -1.0

    def skin(self, M):
        r = self.raw
        S = np.einsum("jab,jbc->jac", M, r["IBM"])          # joint skinning matrices
        V = np.c_[r["V"], np.ones(len(r["V"]))]
        out = np.zeros((len(V), 3))
        for k in range(4):
            Sk = S[r["J"][:, k]]
            out += r["W"][:, k:k + 1] * np.einsum("vab,vb->va", Sk, V)[:, :3]
        return out

    def mesh(self, M=None):
        import trimesh
        M = self.raw["M"] if M is None else M
        return trimesh.Trimesh(self.to_glove(self.skin(M)), self.raw["F"], process=False)

    def joint(self, M, name):
        """(position, x-axis = flex axis, y-axis = dorsal, bone direction toward tip) in glove."""
        J = M[self.idx[name]]
        return (self.to_glove(J[:3, 3]), self.dir_to_glove(J[:3, 0]),
                self.dir_to_glove(J[:3, 1]), self.dir_to_glove(-J[:3, 2]))

    def dorsal_point(self, M, name):
        """Skin point above a joint (rest-pose height, carried with the bone)."""
        p, _, y, _ = self.joint(M, name)
        return p + y * self.h[name]


def _axis_angle(axis, ang):
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(ang) * K + (1 - np.cos(ang)) * K @ K
