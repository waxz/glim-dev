"""LID1 recordings for lio (docs/lio_design.md): convert ROS 1 / ROS 2 bags without ROS, inspect, play live, check.

    python lid.py convert  <bag> [<bag>...] <out.lid> [--lidar TOPIC] [--imu TOPIC] [--odom TOPIC]
    python lid.py info     <file.lid>
    python lid.py play-bag <bag> --prefix P [--speed 1] [--lidar ...]   live: the bag decoded and published directly
    python lid.py check    <file.lid> --prefix P [--timeout 60]          receive a replay, compare with the file

A bag is a ROS 1 .bag, a ROS 2 directory or a single .mcap; `rosbags` (pure Python) reads them. The topics are found
by type when not given: the first sensor_msgs/PointCloud2 (lidar), an Imu in the lidar's own frame tree if there is one
(else the first Imu), the first nav_msgs/Odometry (wheel odometry). Stamps are the messages' header stamps (sensor
time); the file is sorted by them (stable: lidar, then IMU, then odometry at equal stamps).

Lidar points (lio_msgs.hpp Point, 20 bytes): x y z in the sensor frame, t = seconds after the sweep start (the frame's
header stamp), intensity, ring. The per-point time is read from the driver's field:
  t            u32 ns after the stamp (Ouster)          time         f4 / f8 s after the stamp (Velodyne)
  timestamp    f8 absolute s (Hesai, others)            offset_time  u32 ns after the stamp (Livox PointCloud2)
Points with a NaN or exactly zero position (no return) are dropped and counted.

The metadata (JSON, in the file and on PREFIX.meta) records the source, topics, frames, the sensor mounting from
tf_static (T_base_lidar, T_base_imu, T_imu_lidar; 4x4 row major), counts and the checks made while converting:
per stream the rate, the largest gap, out-of-order stamps; the lidar's sweep span; the IMU's mean |acc| (about 9.81
m/s^2 when it is in m/s^2 and the robot is mostly level).
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import struct
import sys
import tempfile
import time
from pathlib import Path

import numpy as np

VERSION = 1
LIDAR, IMU, ODOM = 1, 2, 3
DATA, END, CTL = 1, 4, 10
PAUSE, RESUME, SPEED, STOP = 1, 2, 3, 4
POINT = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("t", "<f4"), ("intensity", "<u2"), ("ring", "<u2")])
LIDAR_HEAD = struct.Struct("<IIIIdd")  # version, seq, n, sensor, stamp, t_end
IMU_MSG = struct.Struct("<d3d3dII")  # stamp, gyro, acc, seq, sensor
ODOM_MSG = struct.Struct("<d3d4d3d3dII")  # stamp, p, q (xyzw), v, w, seq, sensor
REC_HEAD = struct.Struct("<BBHId")  # kind, sensor, reserved, size, stamp
ROS2NP = {1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8"}
META_BYTES, SMALL_BYTES, SMALL_CAP, META_CAP, CTL_BYTES, CTL_CAP = 65536, 256, 1024, 4, 64, 16
ARENA_CAP, ARENA_MB = 16, 64
assert POINT.itemsize == 20 and LIDAR_HEAD.size == 32 and IMU_MSG.size == 64 and ODOM_MSG.size == 120
# front-end diagnostics (lio_msgs.hpp LioDiag, one per processed scan on OUT.diag)
DIAG_VERSION = 1
DIAG_BYTES, DIAG_CAP = 1024, 256
LIO_DIAG = struct.Struct("<IId5f5I2f3f3f15df3f3fIfI")
DIAG_FLAGS = {1: "degenerate", 2: "few_matches", 4: "imu_gap", 8: "diverging", 16: "slow", 32: "no_points"}
assert LIO_DIAG.size == 248


def pad8(n):
    return (n + 7) & ~7


def stamp_of(h):
    return h.stamp.sec + 1e-9 * h.stamp.nanosec


# ---- the sensor mounting from tf_static ---------------------------------------------------------------------------------
def quat_mat(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class Tree:
    """Static transforms: T(parent <- child) per edge; T(a <- b) by the chain through their common ancestor."""

    def __init__(self):
        self.parent = {}

    def add(self, parent, child, t, q):
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = quat_mat(q), t
        self.parent[child.lstrip("/")] = (parent.lstrip("/"), T)

    def to_root(self, f):
        T, chain = np.eye(4), [f]
        while f in self.parent:
            p, Tp = self.parent[f]
            T = Tp @ T
            f = p
            chain.append(f)
        return f, T, chain

    def get(self, a, b):
        """T(a <- b), or None when they are not connected."""
        ra, Ta, _ = self.to_root(a)
        rb, Tb, _ = self.to_root(b)
        if ra != rb:
            return None
        return np.linalg.inv(Ta) @ Tb

    def root(self, f):
        return self.to_root(f)[0]


# ---- decoding -------------------------------------------------------------------------------------------------------------
def decode_cloud(m, counts):
    """PointCloud2 -> structured POINT array (times relative to the header stamp), the stamp, the time field used."""
    fields = {fl.name: (fl.offset, ROS2NP[fl.datatype]) for fl in m.fields}
    n = m.width * m.height
    raw = np.frombuffer(bytes(m.data), np.uint8).reshape(n, m.point_step)

    def col(name):
        off, dt = fields[name]
        return raw[:, off:off + np.dtype(dt).itemsize].copy().view("<" + dt).ravel()

    stamp = stamp_of(m.header)
    out = np.zeros(n, POINT)
    for k in "xyz":
        out[k] = col(k)
    if "t" in fields:
        t, how = col("t").astype(np.float64) * 1e-9, "t (ns)"
    elif "offset_time" in fields:
        t, how = col("offset_time").astype(np.float64) * 1e-9, "offset_time (ns)"
    elif "time" in fields:
        t, how = col("time").astype(np.float64), "time (s)"
        if np.nanmedian(np.abs(t)) > 1e6:  # absolute
            t, how = t - stamp, "time (absolute s)"
    elif "timestamp" in fields:
        t, how = col("timestamp").astype(np.float64), "timestamp"
        if np.nanmedian(np.abs(t)) > 1e6:
            t, how = t - stamp, "timestamp (absolute s)"
    else:
        t, how = np.zeros(n), "none (all points at the stamp)"
    out["t"] = t
    for name in ("intensity", "reflectivity", "signal"):
        if name in fields:
            out["intensity"] = np.clip(col(name).astype(np.float64), 0, 65535)
            break
    for name in ("ring", "line", "channel"):
        if name in fields:
            out["ring"] = col(name)
            break
    p = np.c_[out["x"], out["y"], out["z"]]
    ok = np.isfinite(p).all(1) & (np.abs(p).sum(1) > 0)
    counts["points_dropped"] = counts.get("points_dropped", 0) + int((~ok).sum())
    return out[ok], stamp, how


def lidar_payload(pts, stamp, seq, sensor=0):
    t_end = float(pts["t"].max()) if len(pts) else 0.0
    return LIDAR_HEAD.pack(VERSION, seq, len(pts), sensor, stamp, t_end) + pts.tobytes()


def imu_payload(m, seq, sensor=0):
    g, a = m.angular_velocity, m.linear_acceleration
    return stamp_of(m.header), IMU_MSG.pack(stamp_of(m.header), g.x, g.y, g.z, a.x, a.y, a.z, seq, sensor)


def odom_payload(m, seq, sensor=0):
    p, q = m.pose.pose.position, m.pose.pose.orientation
    v, w = m.twist.twist.linear, m.twist.twist.angular
    s = stamp_of(m.header)
    return s, ODOM_MSG.pack(s, p.x, p.y, p.z, q.x, q.y, q.z, q.w, v.x, v.y, v.z, w.x, w.y, w.z, seq, sensor)


class Bag:
    """The bag's topics chosen, the frames and the static transforms; records() decodes in bag order."""

    def __init__(self, path, lidar=None, imu=None, odom=None):
        """path: one bag, or a list of bags of one recording split in parts (read as one, merged by time)."""
        from rosbags.highlevel import AnyReader
        from rosbags.typesys import Stores, get_typestore

        self.paths = [Path(p) for p in path] if isinstance(path, (list, tuple)) else [Path(path)]
        self.path = self.paths[0]
        self.reader = AnyReader(self.paths, default_typestore=get_typestore(Stores.ROS2_HUMBLE))
        self.reader.open()
        r = self.reader
        by_type = {}
        for c in r.connections:
            by_type.setdefault(c.msgtype.replace("/msg/", "/"), []).append(c)
        topics = {c.topic: c for c in r.connections}

        def pick(given, typ):
            if given:
                if given not in topics:
                    raise SystemExit(f"no topic {given} in the bag")
                return topics[given]
            cs = by_type.get(typ, [])
            return cs[0] if cs else None

        self.lidar = pick(lidar, "sensor_msgs/PointCloud2")
        if self.lidar is None:
            raise SystemExit("no sensor_msgs/PointCloud2 topic in the bag")
        self.odom = pick(odom, "nav_msgs/Odometry")
        self.tree = Tree()
        for c in by_type.get("tf2_msgs/TFMessage", []):
            if c.topic.endswith("tf_static"):
                for con, _t, raw in r.messages(connections=[c]):
                    msg = r.deserialize(raw, con.msgtype)
                    for tr in msg.transforms:
                        tt, q = tr.transform.translation, tr.transform.rotation
                        self.tree.add(tr.header.frame_id, tr.child_frame_id, (tt.x, tt.y, tt.z), (q.x, q.y, q.z, q.w))
        self.frames = {}
        for name, c in (("lidar", self.lidar), ("odom", self.odom)):
            if c is not None:
                self.frames[name] = self.first_frame(c)
        # the IMU: given, else one in the lidar's own frame tree below its sensor (os_sensor -> os_imu), else the first
        imus = by_type.get("sensor_msgs/Imu", [])
        if imu:
            self.imu = pick(imu, "sensor_msgs/Imu")
        elif imus:
            lf = self.frames["lidar"]
            lp = self.tree.parent.get(lf, (None,))[0]
            same = [c for c in imus if self.tree.parent.get(self.first_frame(c), (None,))[0] == lp and lp is not None]
            self.imu = same[0] if same else imus[0]
        else:
            self.imu = None
        if self.imu is not None:
            self.frames["imu"] = self.first_frame(self.imu)

    def first_frame(self, c):
        for con, _t, raw in self.reader.messages(connections=[c]):
            return self.reader.deserialize(raw, con.msgtype).header.frame_id.lstrip("/")
        return ""

    def extrinsics(self):
        lf, imf = self.frames.get("lidar"), self.frames.get("imu")
        # the base frame: base_link when the lidar is connected to it, else the root of the lidar's tree
        if lf and self.tree.get("base_link", lf) is not None:
            base = "base_link"
        else:
            base = self.tree.root(lf) if lf else ""
        out = {"base_frame": base}
        for name, f in (("T_base_lidar", lf), ("T_base_imu", imf)):
            T = self.tree.get(base, f) if f else None
            out[name] = None if T is None else np.round(T, 9).ravel().tolist()
        T = self.tree.get(imf, lf) if (imf and lf) else None
        out["T_imu_lidar"] = None if T is None else np.round(T, 9).ravel().tolist()
        return out

    def records(self, counts, how):
        """(kind, sensor, stamp, payload) in bag order."""
        # every connection on the chosen topics: a recording split in several bags has one per bag and topic
        chosen = {c.topic for c in (self.lidar, self.imu, self.odom) if c is not None}
        cons = [c for c in self.reader.connections if c.topic in chosen]
        seq = {LIDAR: 0, IMU: 0, ODOM: 0}
        for con, _t, raw in self.reader.messages(connections=cons):
            m = self.reader.deserialize(raw, con.msgtype)
            if con is self.lidar or con.topic == self.lidar.topic:
                pts, s, h = decode_cloud(m, counts)
                how.add(h)
                yield LIDAR, 0, s, lidar_payload(pts, s, seq[LIDAR])
                seq[LIDAR] += 1
            elif self.imu is not None and con.topic == self.imu.topic:
                s, p = imu_payload(m, seq[IMU])
                yield IMU, 0, s, p
                seq[IMU] += 1
            else:
                s, p = odom_payload(m, seq[ODOM])
                yield ODOM, 0, s, p
                seq[ODOM] += 1

    def base_meta(self):
        return {"format": "LID1", "version": VERSION, "source": str(self.path) if len(self.paths) == 1 else [str(p) for p in self.paths],
                "source_bytes": sum(source_bytes(p) for p in self.paths),
                "topics": {"lidar": self.lidar.topic, "imu": self.imu.topic if self.imu else None,
                           "odom": self.odom.topic if self.odom else None},
                "frames": self.frames, "extrinsics": self.extrinsics(),
                "units": {"point_time": "s after the frame stamp", "gyro": "rad/s", "acc": "m/s^2"}}


def source_bytes(p):
    p = Path(p)
    return sum(f.stat().st_size for f in p.rglob("*") if f.is_file()) if p.is_dir() else p.stat().st_size


# ---- checks while converting ----------------------------------------------------------------------------------------------
class Stats:
    def __init__(self):
        self.t = {LIDAR: [], IMU: [], ODOM: []}
        self.ooo = {LIDAR: 0, IMU: 0, ODOM: 0}
        self.t_end, self.npts, self.acc = [], [], []

    def add(self, kind, stamp, payload):
        if self.t[kind] and stamp < self.t[kind][-1]:
            self.ooo[kind] += 1
        self.t[kind].append(stamp)
        if kind == LIDAR:
            _, _, n, _, _, te = LIDAR_HEAD.unpack_from(payload)
            self.t_end.append(te)
            self.npts.append(n)
        elif kind == IMU:
            v = IMU_MSG.unpack_from(payload)
            self.acc.append(math.sqrt(v[4] ** 2 + v[5] ** 2 + v[6] ** 2))

    def report(self):
        out = {}
        for kind, name in ((LIDAR, "lidar"), (IMU, "imu"), (ODOM, "odom")):
            t = np.sort(np.asarray(self.t[kind]))
            if len(t) < 2:
                out[name] = {"count": int(len(t))}
                continue
            dt = np.diff(t)
            out[name] = {"count": int(len(t)), "rate_hz": float((len(t) - 1) / (t[-1] - t[0])),
                         "gap_max_s": float(dt.max()), "gap_median_s": float(np.median(dt)),
                         "out_of_order": int(self.ooo[kind])}
        if self.t_end:
            out["lidar"].update({"points_per_frame_median": int(np.median(self.npts)),
                                 "sweep_span_s_median": float(np.median(self.t_end)),
                                 "sweep_span_s_max": float(np.max(self.t_end))})
        if self.acc:
            out["imu"]["acc_norm_mean"] = float(np.mean(self.acc))
        ts = [t for v in self.t.values() for t in v]
        out["t_first"], out["t_last"] = (float(min(ts)), float(max(ts))) if ts else (0.0, 0.0)
        return out


# ---- the file -------------------------------------------------------------------------------------------------------------
def extrinsics_file(path):
    """A JSON file of extrinsics for a bag without them (no /tf_static): {"base_frame", "T_base_lidar", "T_base_imu",
    "T_imu_lidar" (row-major 4x4, any may be null), "source": where the numbers come from}."""
    e = json.loads(Path(path).read_text())
    for k in ("T_base_lidar", "T_base_imu", "T_imu_lidar"):
        if e.get(k) is not None and len(e[k]) != 16:
            raise SystemExit(f"{path}: {k} needs 16 numbers")
    return e


def convert(bag, out, lidar=None, imu=None, odom=None, extrinsics=None):
    t0 = time.perf_counter()
    b = Bag(bag, lidar, imu, odom)
    counts, how, st = {}, set(), Stats()
    index = []  # (stamp, kind, order, offset, size) into the temporary payload file
    with tempfile.TemporaryFile() as tmp:
        for k, (kind, sensor, stamp, payload) in enumerate(b.records(counts, how)):
            st.add(kind, stamp, payload)
            index.append((stamp, kind, k, tmp.tell(), len(payload), sensor))
            tmp.write(payload)
        index.sort(key=lambda r: (r[0], r[1], r[2]))
        meta = b.base_meta()
        if extrinsics:  # the bag's own transforms win; the file fills what the bag lacks, and says so
            ex, filled = meta["extrinsics"], []
            # another base (a bag with no tree: its "base" is the lidar frame itself) -> the file's set, whole
            other_base = bool(extrinsics.get("base_frame")) and extrinsics["base_frame"] != ex.get("base_frame")
            for k in ("T_base_lidar", "T_base_imu", "T_imu_lidar"):
                if (ex.get(k) is None or (other_base and k != "T_imu_lidar")) and extrinsics.get(k) is not None:
                    ex[k] = extrinsics[k]
                    filled.append(k)
            if filled:
                if extrinsics.get("base_frame"):
                    ex["base_frame"] = extrinsics["base_frame"]
                ex["from_file"] = {"keys": filled, "source": extrinsics.get("source")}
        meta["point_time_field"] = sorted(how)
        meta["checks"] = st.report()
        meta["checks"]["points_dropped"] = counts.get("points_dropped", 0)
        meta["created"] = time.strftime("%Y-%m-%dT%H:%M:%S")
        mj = json.dumps(meta, indent=1).encode()
        lidar_offsets = []
        with open(out, "wb") as f:
            f.write(b"LID1" + struct.pack("<II", VERSION, len(mj)) + mj)
            f.write(b"\0" * (pad8(f.tell()) - f.tell()))
            for stamp, kind, _k, off, size, sensor in index:
                if kind == LIDAR:
                    lidar_offsets.append(f.tell())
                tmp.seek(off)
                f.write(REC_HEAD.pack(kind, sensor, 0, size, stamp))
                f.write(tmp.read(size))
                f.write(b"\0" * (pad8(size) - size))
            io = f.tell()
            f.write(b"IDX1" + struct.pack("<Q", len(lidar_offsets)))
            f.write(np.asarray(lidar_offsets, "<u8").tobytes())
            f.write(struct.pack("<Q", io) + b"LIDE")
    b.reader.close()
    meta["convert_s"] = round(time.perf_counter() - t0, 2)
    return meta


class LidFile:
    def __init__(self, path):
        self.path = Path(path)
        self.buf = np.memmap(self.path, np.uint8, "r")
        b = self.buf
        if bytes(b[:4]) != b"LID1":
            raise ValueError(f"{path}: not a LID1 file")
        self.version, ml = struct.unpack_from("<II", b, 4)
        self.meta = json.loads(bytes(b[12:12 + ml]))
        self.first = pad8(12 + ml)
        if bytes(b[-4:]) != b"LIDE":
            raise ValueError(f"{path}: no tail (truncated?)")
        (io,) = struct.unpack_from("<Q", b, len(b) - 12)
        self.end = io
        (n,) = struct.unpack_from("<Q", b, io + 4)
        self.lidar_offsets = np.frombuffer(b, "<u8", n, io + 12)

    def records(self):
        """(kind, sensor, stamp, payload memoryview) in file order."""
        off, b = self.first, self.buf
        while off + 16 <= self.end:
            kind, sensor, _r, size, stamp = REC_HEAD.unpack_from(b, off)
            yield kind, sensor, stamp, memoryview(b[off + 16:off + 16 + size])
            off += 16 + pad8(size)

    def frame(self, i):
        """Lidar frame i: (stamp, t_end, points)."""
        off = int(self.lidar_offsets[i])
        _k, _s, _r, size, stamp = REC_HEAD.unpack_from(self.buf, off)
        _v, _seq, n, _sen, st, te = LIDAR_HEAD.unpack_from(self.buf, off + 16)
        return st, te, np.frombuffer(self.buf, POINT, n, off + 16 + LIDAR_HEAD.size)


def parse_lidar(payload):
    v, seq, n, sensor, stamp, t_end = LIDAR_HEAD.unpack_from(payload)
    return stamp, t_end, np.frombuffer(payload, POINT, n, LIDAR_HEAD.size)


def parse_diag(payload):
    """LioDiag bytes -> dict of plain numbers (JSON ready); None for another version."""
    f = LIO_DIAG.unpack_from(payload)
    if f[0] != DIAG_VERSION:
        return None
    it = iter(f[1:])
    take = lambda n: [next(it) for _ in range(n)]
    d = {"seq": next(it), "stamp": next(it)}
    d["ms"] = dict(zip(("imu", "down", "update", "map", "total"), take(5)))
    for k in ("points_in", "points_down", "effective", "map_points", "imu_samples", "imu_gap_max", "res_mean"):
        d[k] = next(it)
    d["info_t"], d["info_r"] = take(3), take(3)
    for k in ("p", "v", "rpy", "bg", "ba"):
        d[k] = take(3)
    d["grav_norm"] = next(it)
    d["sigma_p"], d["sigma_r"] = take(3), take(3)
    d["flags"] = next(it)
    d["period_s"] = next(it)
    d["flag_names"] = [n for b, n in DIAG_FLAGS.items() if d["flags"] & b]
    return d


# ---- topics ---------------------------------------------------------------------------------------------------------------
def unlink_topics(prefix):
    import fastmq

    for t in ("meta", "lidar", "imu", "odom", "ctl"):
        try:
            fastmq.unlink(f"{prefix}.{t}")
        except Exception:  # noqa: BLE001  not there
            pass


class Publishers:
    """The topics as loader3d publishes them (lio_msgs.hpp), for the live bag player."""

    def __init__(self, prefix):
        import fastmq

        unlink_topics(prefix)
        self.meta = fastmq.Publisher(prefix + ".meta", max_size=META_BYTES, capacity=META_CAP)
        self.lidar = fastmq.ArenaPublisher(prefix + ".lidar", capacity=ARENA_CAP, arena_mb=ARENA_MB)
        self.small = {IMU: fastmq.Publisher(prefix + ".imu", max_size=SMALL_BYTES, capacity=SMALL_CAP),
                      ODOM: fastmq.Publisher(prefix + ".odom", max_size=SMALL_BYTES, capacity=SMALL_CAP)}
        # control from the web UI (pause, resume, speed, stop): the UI publishes, the player polls
        self.ctl = fastmq.Subscriber(prefix + ".ctl", max_size=CTL_BYTES, capacity=CTL_CAP)

    def poll_ctl(self):
        """The control messages that arrived: a list of (cmd, value)."""
        out = []
        m = self.ctl.receive(timeout=0)
        while m is not None:
            if len(m.data) >= 16:
                cmd, _pad, value = struct.unpack_from("<IId", bytes(m.data))
                out.append((cmd, value))
            m = self.ctl.receive(timeout=0)
        return out

    def send(self, kind, payload, n=0, sensor=0):
        if kind == LIDAR:
            fr = self.lidar.claim(len(payload))
            while fr is None:  # no room: the subscriber has not taken the frames (back-pressure)
                time.sleep(0.0005)
                fr = self.lidar.claim(len(payload))
            np.frombuffer(fr.buffer, np.uint8)[:] = np.frombuffer(payload, np.uint8)
            fr.publish(type=DATA, width=n, height=sensor)
        else:
            while not self.small[kind].publish(payload, type=DATA, timeout=0.05):
                pass

    def end(self):
        fr = self.lidar.claim(8)
        while fr is None:
            time.sleep(0.001)
            fr = self.lidar.claim(8)
        fr.publish(type=END)
        for p in self.small.values():
            while not p.publish(b"", type=END, timeout=0.05):
                pass


def play_bag(bag, prefix, speed=1.0, lidar=None, imu=None, odom=None):
    b = Bag(bag, lidar, imu, odom)
    pub = Publishers(prefix)
    meta = b.base_meta()
    meta["live"] = True
    pub.meta.publish(json.dumps(meta).encode()[:META_BYTES], type=DATA, timeout=5.0)
    counts, how = {}, set()
    wall0, t0, n, paused, stop = None, None, 0, False, False
    for kind, sensor, stamp, payload in b.records(counts, how):
        while True:  # control: pause holds the clock, a new speed restarts it from this stamp
            for cmd, value in pub.poll_ctl():
                if cmd == PAUSE:
                    paused = True
                elif cmd == RESUME:
                    paused, wall0 = False, None
                elif cmd == SPEED:
                    speed, wall0 = value, None
                elif cmd == STOP:
                    stop = True
            if not paused or stop:
                break
            time.sleep(0.02)
        if stop:
            break
        if speed > 0:
            if wall0 is None:
                wall0, t0 = time.monotonic(), stamp
            wait = wall0 + (stamp - t0) / speed - time.monotonic()
            if wait > 0:
                time.sleep(wait)
        npts = LIDAR_HEAD.unpack_from(payload)[2] if kind == LIDAR else 0
        pub.send(kind, payload, npts, sensor)
        n += 1
    pub.end()
    print(json.dumps({"published": n, "points_dropped": counts.get("points_dropped", 0)}))
    time.sleep(1.0)


def check(path, prefix, timeout=60.0):
    """Receive a replay of `path` (loader3d or play-bag) and compare: each stream equal to the file, and the order
    a consumer gets by merging the streams by stamp (as lio will) equal to the file's."""
    import fastmq

    f = LidFile(path)
    exp = {LIDAR: [], IMU: [], ODOM: []}
    file_order = hashlib.sha256()
    for kind, _s, stamp, p in f.records():
        exp[kind].append(hashlib.sha256(bytes(p)).hexdigest())
        file_order.update(struct.pack("<Bd", kind, stamp) + bytes(p))
    meta_sub = fastmq.Subscriber(prefix + ".meta", max_size=META_BYTES, capacity=META_CAP)
    lid = fastmq.ArenaSubscriber(prefix + ".lidar", capacity=ARENA_CAP, arena_mb=ARENA_MB)
    small = {IMU: fastmq.Subscriber(prefix + ".imu", max_size=SMALL_BYTES, capacity=SMALL_CAP),
             ODOM: fastmq.Subscriber(prefix + ".odom", max_size=SMALL_BYTES, capacity=SMALL_CAP)}
    got = {LIDAR: [], IMU: [], ODOM: []}
    recs = []
    done = {LIDAR: False, IMU: not exp[IMU], ODOM: not exp[ODOM]}
    meta = None
    t_end = time.time() + timeout
    while not all(done.values()) and time.time() < t_end:
        if meta is None:
            m = meta_sub.receive(timeout=0)
            if m is not None:
                meta = json.loads(bytes(m.data))
        for kind, sub in small.items():
            m = sub.receive(timeout=0)
            while m is not None:
                if m.type == END:
                    done[kind] = True
                    break
                d = bytes(m.data)
                got[kind].append(hashlib.sha256(d).hexdigest())
                recs.append((struct.unpack_from("<d", d)[0], kind, d))
                m = sub.receive(timeout=0)
        fr = lid.receive(timeout=0.001)
        if fr is not None:
            if fr.type == END:
                done[LIDAR] = True
            else:
                d = bytes(fr.data)
                got[LIDAR].append(hashlib.sha256(d).hexdigest())
                recs.append((LIDAR_HEAD.unpack_from(d)[4], LIDAR, d))
    recs.sort(key=lambda r: (r[0], r[1]))  # merged by stamp, as a consumer must
    merged = hashlib.sha256()
    for stamp, kind, d in recs:
        merged.update(struct.pack("<Bd", kind, stamp) + d)
    res = {"meta": meta is not None, "ended": done}
    for kind, name in ((LIDAR, "lidar"), (IMU, "imu"), (ODOM, "odom")):
        res[name] = {"file": len(exp[kind]), "received": len(got[kind]), "equal": got[kind] == exp[kind]}
    res["merged_order_equal"] = merged.hexdigest() == file_order.hexdigest()
    res["ok"] = all(res[k]["equal"] for k in ("lidar", "imu", "odom")) and res["merged_order_equal"] and res["meta"]
    return res


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sp = ap.add_subparsers(dest="cmd", required=True)
    for name in ("convert", "play-bag"):
        p = sp.add_parser(name)
        p.add_argument("bag", nargs="+", help="a bag, or the parts of one split recording")
        if name == "convert":
            p.add_argument("out")
            p.add_argument("--extrinsics", help="JSON extrinsics for a bag without /tf_static (lid.extrinsics_file)")
        else:
            p.add_argument("--prefix", required=True)
            p.add_argument("--speed", type=float, default=1.0)
        for t in ("lidar", "imu", "odom"):
            p.add_argument("--" + t)
    p = sp.add_parser("info")
    p.add_argument("file")
    p = sp.add_parser("check")
    p.add_argument("file")
    p.add_argument("--prefix", required=True)
    p.add_argument("--timeout", type=float, default=60.0)
    a = ap.parse_args()
    if a.cmd == "convert":
        meta = convert(a.bag, a.out, a.lidar, a.imu, a.odom, extrinsics_file(a.extrinsics) if a.extrinsics else None)
        print(json.dumps({k: meta[k] for k in ("topics", "frames", "extrinsics", "checks", "point_time_field", "convert_s")},
                         indent=1))
    elif a.cmd == "info":
        f = LidFile(a.file)
        print(json.dumps(f.meta, indent=1))
    elif a.cmd == "play-bag":
        play_bag(a.bag, a.prefix, a.speed, a.lidar, a.imu, a.odom)
    elif a.cmd == "check":
        r = check(a.file, a.prefix, a.timeout)
        print(json.dumps(r, indent=1))
        sys.exit(0 if r["ok"] else 1)


if __name__ == "__main__":
    main()
