"""3D viewer mesh streamer and MuJoCo closed-chain solver bridge."""
from collections import OrderedDict
import json
from pathlib import Path
import struct
import subprocess
import threading
import numpy as np


HERE = Path(__file__).resolve().parent
SOLVER_SRC = HERE / "mj_solver.cpp"
SOLVER_BIN = HERE / "mj_solver"
MUJOCO_DIR = HERE.parent / "mujoco-4.0.1"


def ensure_solver_binary():
    if SOLVER_BIN.is_file():
        return SOLVER_BIN, None
    include_dir = MUJOCO_DIR / "include"
    lib_dir = MUJOCO_DIR / "lib"
    if not (SOLVER_SRC.is_file() and include_dir.is_dir() and (lib_dir / "libmujoco.so").is_file()):
        return None, "未找到本机 MuJoCo 4.0.1 开发库，无法启动闭链求解器。"
    try:
        cmd = [
            "g++", "-O2", "-std=c++17",
            f"-I{include_dir}", str(SOLVER_SRC),
            f"-L{lib_dir}", f"-Wl,-rpath,{lib_dir}",
            "-lmujoco", "-o", str(SOLVER_BIN),
        ]
        result = subprocess.run(cmd, capture_output=True, text=True, timeout=60)
        if result.returncode != 0:
            return None, f"编译 mj_solver 失败: {result.stderr.strip()[:400]}"
    except Exception as exc:
        return None, f"启动 mj_solver 编译失败: {exc}"
    return SOLVER_BIN, None


class SolverClient:
    """Thread-safe wrapper around the persistent mj_solver subprocess."""

    def __init__(self):
        self._lock = threading.Lock()
        self._proc = None
        self._loaded_key = None
        self._last_error = None

    def _start(self):
        binary, err = ensure_solver_binary()
        if not binary:
            self._last_error = err
            return False
        if self._proc is not None and self._proc.poll() is None:
            return True
        self._loaded_key = None
        try:
            self._proc = subprocess.Popen(
                [str(binary)],
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                encoding="utf-8",
                bufsize=1,
            )
            self._proc.stdin.write("PING\n")
            self._proc.stdin.flush()
            line = self._proc.stdout.readline()
            if not line:
                raise RuntimeError("mj_solver 未返回响应")
            resp = json.loads(line)
            if not resp.get("ok"):
                raise RuntimeError(resp.get("error", "PING 失败"))
            self._last_error = None
            return True
        except Exception as exc:
            self._last_error = f"无法启动 MuJoCo 求解器: {exc}"
            self.close()
            return False

    def close(self):
        if self._proc is not None:
            try:
                if self._proc.poll() is None:
                    self._proc.stdin.write("QUIT\n")
                    self._proc.stdin.flush()
                    self._proc.wait(timeout=1.0)
            except Exception:
                try:
                    self._proc.kill()
                except Exception:
                    pass
            self._proc = None
        self._loaded_key = None

    def _exchange(self, payload_text):
        self._proc.stdin.write(payload_text)
        self._proc.stdin.flush()
        line = self._proc.stdout.readline()
        if not line:
            stderr = ""
            try:
                stderr = self._proc.stderr.read().strip()
            except Exception:
                pass
            self.close()
            raise RuntimeError(f"mj_solver 意外退出。{stderr[:240]}")
        return json.loads(line)

    def solve(self, scene_path, model_revision, joint_meta, ref_overrides_rad,
              test_angles_rad=None, axis_flips=None, solve_eq=True, warm_start=True):
        """Evaluate exact pose at qpos = test_angle with joint ref and optional axis flips."""
        test_angles_rad = test_angles_rad or {}
        axis_flips = axis_flips or {}
        key = (str(scene_path.resolve()), model_revision)
        with self._lock:
            if not self._start():
                return None, self._last_error
            if self._loaded_key != key:
                resp = self._exchange(f"LOAD\t{scene_path.resolve()}\n")
                if not resp.get("ok"):
                    self._loaded_key = None
                    return None, resp.get("error", "MuJoCo 加载模型失败。")
                self._loaded_key = key

            targets = []
            pinned = []
            for name, meta in joint_meta.items():
                jtype = meta["type"]
                if jtype == "hinge":
                    r0 = float(meta.get("refRad", 0.0))
                    r_new = float(ref_overrides_rad.get(name, r0))
                    q_test = float(test_angles_rad.get(name, 0.0))
                    sign = -1.0 if axis_flips.get(name) else 1.0
                    # Edited model has axis = sign * axis0 and ref = r_new.
                    # Its displacement from CAD at q_test is (q_test - r_new) about sign * axis0,
                    # which equals sign * (q_test - r_new) about axis0 in the loaded model.
                    q_loaded = r0 + sign * (q_test - r_new)
                    targets.append((name, q_loaded))
                elif jtype == "slide":
                    pinned.append(name)

            lines = [f"SOLVE\t{1 if solve_eq else 0}\t{1 if warm_start else 0}\t{len(targets)}\t{len(pinned)}\n"]
            for name, q_val in targets:
                lines.append(f"{name}\t{q_val:.12g}\n")
            for name in pinned:
                lines.append(f"{name}\n")
            resp = self._exchange("".join(lines))
            if not resp.get("ok"):
                return None, resp.get("error", "MuJoCo 求解失败。")
            # Mirror flipped joint axes in the returned pose so the 3D arrow matches the new +axis.
            for name, flipped in axis_flips.items():
                if flipped and name in resp.get("joints", {}):
                    jobj = resp["joints"][name]
                    if "axis" in jobj:
                        jobj["axis"] = [-float(v) for v in jobj["axis"]]
            return resp, None


_STL_DTYPE = np.dtype([
    ("normal", "<3f4"),
    ("v0", "<3f4"),
    ("v1", "<3f4"),
    ("v2", "<3f4"),
    ("attr", "<u2"),
])


def _compute_face_normals(tris):
    e1 = tris[:, 1] - tris[:, 0]
    e2 = tris[:, 2] - tris[:, 0]
    n = np.cross(e1, e2)
    lens = np.linalg.norm(n, axis=1, keepdims=True)
    safe = np.where(lens > 1e-12, lens, 1.0)
    return (n / safe).astype(np.float32)


def load_stl_triangles(path):
    """Return float32 array of shape (N, 3, 3) and face normals (N, 3)."""
    data = path.read_bytes()
    if len(data) >= 84:
        tri_count = struct.unpack_from("<I", data, 80)[0]
        if 84 + tri_count * 50 == len(data):
            if tri_count == 0:
                return np.zeros((0, 3, 3), dtype=np.float32), np.zeros((0, 3), dtype=np.float32)
            arr = np.frombuffer(data, dtype=_STL_DTYPE, offset=84, count=tri_count)
            tris = np.stack((arr["v0"], arr["v1"], arr["v2"]), axis=1).astype(np.float32, copy=True)
            return tris, _compute_face_normals(tris)
    text = data.decode("utf-8", errors="ignore")
    verts = []
    for line in text.splitlines():
        s = line.strip()
        if s.startswith("vertex "):
            parts = s.split()
            if len(parts) >= 4:
                verts.append((float(parts[1]), float(parts[2]), float(parts[3])))
    tri_count = len(verts) // 3
    if tri_count == 0:
        return np.zeros((0, 3, 3), dtype=np.float32), np.zeros((0, 3), dtype=np.float32)
    tris = np.asarray(verts[:tri_count * 3], dtype=np.float32).reshape(tri_count, 3, 3)
    return tris, _compute_face_normals(tris)


def _pack_mesh_binary(positions, normals):
    """Pack triangle soup into MJMS binary format: magic(4) + uint32 nVerts + uint32 0 + pos + norm."""
    pos = np.ascontiguousarray(positions, dtype=np.float32)
    norm = np.ascontiguousarray(normals, dtype=np.float32)
    header = struct.pack("<4sII", b"MJMS", len(pos), 0)
    return header + pos.tobytes() + norm.tobytes()


def decimate_triangles_grid(tris, target_tris):
    """Fast vertex-clustering decimation keeping silhouette and sharp CAD proportions."""
    n = len(tris)
    if n <= target_tris or n == 0:
        return tris
    pts = tris.reshape(-1, 3)
    lo = pts.min(axis=0)
    hi = pts.max(axis=0)
    max_span = float((hi - lo).max())
    if max_span <= 1e-9:
        return tris

    lo_res, hi_res = 12, 180
    best = tris
    for _ in range(7):
        res = (lo_res + hi_res) // 2
        cell = max_span / res
        q = np.floor((pts - lo) / cell).astype(np.int64)
        qi = q.reshape(n, 3, 3)
        keep = (
            np.any(qi[:, 0] != qi[:, 1], axis=1)
            & np.any(qi[:, 1] != qi[:, 2], axis=1)
            & np.any(qi[:, 2] != qi[:, 0], axis=1)
        )
        count = int(keep.sum())
        if count > 0:
            keys = (q[:, 0] * 1000003 + q[:, 1]) * 1000003 + q[:, 2]
            uniq, inv = np.unique(keys, return_inverse=True)
            sums = np.zeros((len(uniq), 3), dtype=np.float64)
            counts = np.bincount(inv, minlength=len(uniq)).astype(np.float64)
            np.add.at(sums, inv, pts)
            centers = (sums / counts[:, None]).astype(np.float32)
            out_tris = centers[inv.reshape(n, 3)[keep]]
            e1 = out_tris[:, 1] - out_tris[:, 0]
            e2 = out_tris[:, 2] - out_tris[:, 0]
            out_tris = out_tris[np.sum(np.cross(e1, e2) ** 2, axis=1) > 1e-18]
            best = out_tris
            if abs(len(best) - target_tris) <= target_tris * 0.25:
                break
        if count < target_tris:
            lo_res = res + 1
        else:
            hi_res = res - 1
        if lo_res > hi_res:
            break
    return best if len(best) > 0 else tris[:target_tris]


class GeometryCache:
    """Thread-safe cache for STL triangles and packed MJMS buffers."""

    def __init__(self, max_meshes=160):
        self._lock = threading.Lock()
        self._preview_bin = OrderedDict()
        self._full_bin = OrderedDict()
        self._max_meshes = max_meshes

    def _put(self, store, key, value):
        store[key] = value
        store.move_to_end(key)
        while len(store) > self._max_meshes:
            store.popitem(last=False)

    def get_mesh_binary(self, path, quality="preview"):
        st = path.stat()
        sig = (str(path.resolve()), st.st_size, st.st_mtime_ns)
        store = self._preview_bin if quality == "preview" else self._full_bin
        with self._lock:
            hit = store.get(sig)
            if hit is not None:
                store.move_to_end(sig)
                return hit
        tris, normals = load_stl_triangles(path)
        if quality == "preview" and len(tris) > 4500:
            dec = decimate_triangles_grid(tris, 3800)
            dec_n = _compute_face_normals(dec)
            buf = _pack_mesh_binary(dec.reshape(-1, 3), np.repeat(dec_n, 3, axis=0))
            tri_count = len(dec)
        else:
            buf = _pack_mesh_binary(tris.reshape(-1, 3), np.repeat(normals, 3, axis=0))
            tri_count = len(tris)
        payload = (buf, tri_count, len(tris))
        with self._lock:
            self._put(store, sig, payload)
        return payload
