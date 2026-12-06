#!/usr/bin/env python3
"""Live (semi-live) 3D reconstruction of the ultrasound scans in napari.

Normally started by the "3D view" button of frame_receiver, or by hand:

    python3 live_view.py                          follow the session that is being recorded now
    python3 live_view.py --session DIR            a session folder (or the folder that holds the sessions)
    python3 live_view.py --replay --session DIR --speed 2     replay a finished session in real time

Nothing is sent over the network. The viewer FOLLOWS the files of a session folder while they grow:
    scans.csv + frames.bin   written by frame_receiver ("Record")
    pose_*.csv               written by franka_logger (started by "Record" when 'Robot pose' is ticked)
Start order does not matter. In live mode, when --session is a folder of sessions, the viewer waits
for the session that is being written NOW (modified after the viewer started) and sticks to it.
A scan is added when the pose log covers its time, so the picture is about 0.1 s behind the probe.

Settings come from config.ini next to this file (command-line options win). Same geometry as
offline_view.py (the two programs are kept self-contained on purpose; offline_view.py does the same
calculation for a finished session and is the one that saves/exports).

Time of a scan:  est_scan_steady_ns - (total_delay_ms - mean(t2 - est_scan))   i.e. the total delay
measured in the temporal calibration (image lags robot, relative to the arrival t2), reduced by the
part that est_scan_steady_ns already removed (TCP/IP delay + half the poll window), taken from the
scans themselves.

The grid is not known in advance: it grows (by --margin mm) when the probe leaves it.
0 = not scanned, 1..255 = scanned (grey value). Axes are the robot base axes in mm.

Options (default in config.ini)
  --session DIR         session folder, or the folder of sessions       (sessions_dir)
  --pose FILE_OR_DIR    default: pose_*.csv inside the session folder
  --replay, --speed S   replay a finished session; S = 1 real time, 0 = as fast as possible
  --voxel MM            voxel size                                      (voxel)
  --mode M              napari 3D rendering: average, attenuated_mip, mip, translucent, additive, iso  (mode)
  --total-delay-ms MS   total image delay                               (total_delay_ms)
  --tcp-depth-mm MM|auto  depth of the TCP in the image; auto = the crosshair value the receiver saved
  --tcp-col COL|auto    column of the TCP (auto = centre of the image area)
  --cols C0 C1          image area, if the automatic detection fails
  --depth-min/--depth-max MM, --min-mean V, --pixel-step N, --max-pose-gap-ms MS, --margin MM,
  --refresh S, --max-voxels N
  --save DIR            when the window is closed, write volume.npy + volume_meta.json
"""
import argparse
import collections
import configparser
import glob
import io
import itertools
import json
import os
import re
import sys
import threading
import time
import traceback

import numpy as np
import pandas as pd

POSE_COLS = ["t_steady_ns", "robot_time_ms", "x_m", "y_m", "z_m"] + ["O_T_EE_%d" % i for i in range(16)]
SCAN_COLS = ["est_scan_steady_ns", "t2_steady_ns", "width", "height", "pixel_format",
             "offset_bytes", "size_bytes", "res_x_mm_per_px", "res_y_mm_per_px"]
N_AREA = 10                       # scans used to find the image area (non-black columns)

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULTS = dict(sessions_dir="../data/sessions", total_delay_ms="90.1", tcp_depth_mm="auto", tcp_col="auto",
                voxel="0.5", mode="average", pixel_step="2", max_pose_gap_ms="5.0", min_mean="0",
                margin="15", max_voxels="1e8", refresh="0.3", python="")


def read_config(path):
    """key = value file (sections optional, '#' / ';' comments). Returns (dict, folder of the file)."""
    kv = dict(DEFAULTS)
    if path is None:
        path = os.path.join(HERE, "config.ini")
    if not os.path.isfile(path):
        return kv, HERE
    cp = configparser.ConfigParser(inline_comment_prefixes=("#", ";"), interpolation=None)
    with open(path) as f:
        text = f.read()
    if not re.search(r"^\s*\[[^\]]+\]\s*$", text, re.M):        # no [section]: add one
        text = "[visualizer]\n" + text
    cp.read_string(text)
    for sec in cp.sections():
        for k, v in cp.items(sec):
            if v != "":
                kv[k.lower()] = v
    return kv, os.path.dirname(os.path.abspath(path))


def resolve_path(p, base):
    p = os.path.expanduser(p)
    return p if os.path.isabs(p) else os.path.normpath(os.path.join(base, p))



def ensure_napari_python(cfg, base):
    """The viewer needs napari. If this Python does not have it, restart the program with the interpreter
    named by 'python' in config.ini (e.g. ~/napari-env/bin/python), so no virtual environment has to be
    activated by hand."""
    import importlib.util
    if importlib.util.find_spec("napari") is not None or os.environ.get("US3D_REEXEC"):
        return
    py = cfg.get("python", "").strip()
    if not py:
        return
    py = resolve_path(py, base) if ("/" in py or py.startswith("~")) else py
    if not (os.path.isfile(py) and os.access(py, os.X_OK)):
        print("napari is not installed in this Python and 'python' in config.ini (%s) does not exist" % py)
        return
    print("napari not found in this Python; restarting with %s" % py, flush=True)
    os.environ["US3D_REEXEC"] = "1"
    os.execv(py, [py] + sys.argv)

def read_session_info(session):
    """session_info.ini written by frame_receiver ('key = value')."""
    kv = {}
    try:
        with open(os.path.join(session, "session_info.ini")) as f:
            for ln in f:
                ln = ln.strip()
                if ln and ln[0] not in "#;[" and "=" in ln:
                    k, v = ln.split("=", 1)
                    kv[k.strip().lower()] = v.split("#")[0].strip()
    except OSError:
        pass
    return kv


# ----------------------------------------------------------------------------- files

class Tail:
    """Returns the complete new lines of a growing text file (a half-written last line is kept back)."""

    def __init__(self, path):
        self.path = path
        self.pos = 0
        self.buf = b""

    def read_lines(self):
        try:
            size = os.path.getsize(self.path)
        except OSError:
            return []
        if size < self.pos:                       # file was replaced
            self.pos, self.buf = 0, b""
        if size == self.pos:
            return []
        with open(self.path, "rb") as f:
            f.seek(self.pos)
            data = f.read()
        self.pos += len(data)
        data = self.buf + data
        cut = data.rfind(b"\n")
        if cut < 0:
            self.buf = data
            return []
        self.buf = data[cut + 1:]
        return data[:cut].decode("ascii", "replace").splitlines()


def pick_session(path, since):
    """A session folder (has scans.csv) or a parent folder: the newest child that is being written."""
    path = os.path.expanduser(path)
    if os.path.isfile(os.path.join(path, "scans.csv")):
        return path
    best = None
    for p in glob.glob(os.path.join(path, "*", "scans.csv")):
        m = os.path.getmtime(p)
        if since is not None and m < since:
            continue
        if best is None or m > best[0]:
            best = (m, os.path.dirname(p))
    return best[1] if best else None


def pick_pose(path, since):
    """A pose file, or a folder: its newest pose_*.csv (modified after `since`, if given)."""
    path = os.path.expanduser(path)
    if os.path.isfile(path):
        return path
    best = None
    for p in glob.glob(os.path.join(path, "pose_*.csv")):
        m = os.path.getmtime(p)
        if since is not None and m < since:
            continue
        if best is None or m > best[0]:
            best = (m, p)
    return best[1] if best else None


class PoseLog:
    def __init__(self):
        self.n = 0
        self.t = np.empty(1 << 16, np.int64)
        self.T = np.empty((1 << 16, 16), np.float64)

    def add(self, t, T):
        m = len(t)
        while self.n + m > len(self.t):
            self.t = np.concatenate([self.t, np.empty_like(self.t)])
            self.T = np.concatenate([self.T, np.empty_like(self.T)])
        self.t[self.n:self.n + m] = t
        self.T[self.n:self.n + m] = T
        self.n += m

    def nearest(self, ts):
        t = self.t[:self.n]
        i = int(np.clip(np.searchsorted(t, ts), 1, self.n - 1))
        if abs(int(t[i - 1]) - ts) <= abs(int(t[i]) - ts):
            i -= 1
        return i


def detect_area(colmean):
    """First/last column of the longest run of non-black columns, or None."""
    ok = colmean > 0.5                         # > 0.5: also true for a mask session where the image area is all 1
    best, cur, start, best_start = 0, 0, 0, 0
    for x, v in enumerate(ok):
        if v:
            if cur == 0:
                start = x
            cur += 1
            if cur > best:
                best, best_start = cur, start
        else:
            cur = 0
    if best < 20:
        return None
    return best_start, best_start + best - 1


# ----------------------------------------------------------------------------- reconstruction

class Recon:
    """Follows the two files and grows the volume. poll() and process() are called from ONE thread."""

    def __init__(self, a, replay):
        self.a = a
        self.replay = replay
        self.since = None if replay else time.time() - 2.0
        self.stamp_col = "est_scan_steady_ns"
        self.total_ns = int(round(a.total_delay_ms * 1e6))
        self.bias_sum = 0.0                        # sum / count of (t2 - est_scan) over all scans seen
        self.bias_n = 0
        self.v = float(a.voxel)
        self.tcp_depth = None

        self.session = None
        self.pose_path = None
        self.scan_tail = None
        self.pose_tail = None
        self.names = None
        self.frames = None
        self.pose = PoseLog()
        self.pending = collections.deque()
        self.t_replay0 = None
        self.t_wall0 = None

        self.area = None                           # (c0, c1)
        self.loc = self.corners = self.rows = self.cols = None
        self.res_x = self.res_y = None
        self.oi = None                             # origin as integer voxel index (origin_mm = oi * v)
        self.dims = None
        self.ssum = self.cnt = self.vol = None
        self.view = None                           # (vol, origin_mm) - what the GUI draws
        self.plane = None                          # 5 x 3: four corners of the last scan + TCP (mm)
        self.version = 0

        self.used = self.filled = 0
        self.drop = collections.Counter()
        self.latency_ms = None
        self.error = None
        self.stop_flag = False

    # ---- delay: the total delay minus what est_scan_steady_ns already removed (mean over the scans)
    def hw_delay_ns(self):
        bias = self.bias_sum / self.bias_n if self.bias_n else 0.0
        return int(round(self.total_ns - bias))

    @property
    def delay_ms(self):
        return self.hw_delay_ns() / 1e6

    # ---- time
    def now_ns(self):
        if not self.replay:
            return time.monotonic_ns()
        if self.a.speed <= 0:
            return 1 << 62
        if self.t_replay0 is None:
            return -1
        return self.t_replay0 + int(self.a.speed * (time.perf_counter() - self.t_wall0) * 1e9)

    # ---- reading the files
    def poll(self):
        """Read new lines of both files. Returns the number of new lines."""
        return self._poll_scans() + self._poll_pose()

    def _poll_scans(self):
        if self.scan_tail is None:
            d = pick_session(self.a.session, self.since)
            if d is None:
                return 0
            self.session = d
            self.scan_tail = Tail(os.path.join(d, "scans.csv"))
        lines = self.scan_tail.read_lines()
        if self.names is None and lines:
            self.names = lines[0].strip().split(",")
            lines = lines[1:]
            miss = [c for c in SCAN_COLS if c not in self.names]
            if miss:
                self.error = "scans.csv has no column(s) %s" % ", ".join(miss)
                return 0
        if not lines:
            return 0
        df = pd.read_csv(io.StringIO("\n".join(lines)), header=None, names=self.names)
        self.bias_sum += float((df["t2_steady_ns"] - df["est_scan_steady_ns"]).sum())
        self.bias_n += len(df)
        for r in df[SCAN_COLS].itertuples(index=False, name="Scan"):
            self.pending.append(r)
        if self.replay and self.t_replay0 is None and self.pending:
            self.t_replay0 = int(getattr(self.pending[0], self.stamp_col))
            self.t_wall0 = time.perf_counter()
        return len(lines)

    def _poll_pose(self):
        if self.pose_tail is None:
            if self.a.pose:
                p = pick_pose(self.a.pose, self.since)
            elif self.session:
                p = pick_pose(self.session, None)         # pose_*.csv inside the session folder
            else:
                p = None
            if p is None:
                return 0
            self.pose_path = p
            self.pose_tail = Tail(p)
        lines = self.pose_tail.read_lines()
        rows = []
        for ln in lines:
            if not ln or ln[0] == "#":
                continue
            if ln.startswith("t_steady_ns"):
                if ln.strip().split(",") != POSE_COLS:
                    self.error = "unexpected columns in the pose file %s" % self.pose_path
                    return 0
                continue
            rows.append(ln)
        if rows:
            df = pd.read_csv(io.StringIO("\n".join(rows)), header=None, names=POSE_COLS)
            self.pose.add(df["t_steady_ns"].to_numpy(np.int64), df[POSE_COLS[5:]].to_numpy(float))
        return len(lines)

    def read_frame(self, r):
        if self.frames is None:
            try:
                self.frames = open(os.path.join(self.session, "frames.bin"), "rb")
            except OSError:
                return None
        off, size = int(r.offset_bytes), int(r.size_bytes)
        if os.fstat(self.frames.fileno()).st_size < off + size:
            return None
        self.frames.seek(off)
        buf = np.frombuffer(self.frames.read(size), np.uint8)
        w, h = int(r.width), int(r.height)
        if int(r.pixel_format) == 1:
            return buf.reshape(h, w).astype(np.float32)
        return buf.reshape(h, w, 3).astype(np.float32).mean(axis=2)

    # ---- geometry of one scan plane
    def try_area(self):
        """Find the image area from the first scans. Returns True when the geometry is ready."""
        need = N_AREA
        if len(self.pending) < need:
            if self.replay and self.pending:
                need = len(self.pending)
            else:
                return False
        rows = list(itertools.islice(self.pending, need))
        imgs = []
        for r in rows:
            img = self.read_frame(r)
            if img is None:
                return False
            imgs.append(img)
        a = self.a
        if a.cols:
            area = (int(a.cols[0]), int(a.cols[1]))
        else:
            area = detect_area(np.mean([im.mean(axis=0) for im in imgs], axis=0))
            if area is None:                         # probe in air: discard these scans, try the next ones
                for _ in rows:
                    self.pending.popleft()
                self.drop["dark start"] += len(rows)
                return False
        self.res_y = float(np.median([r.res_y_mm_per_px for r in rows]))
        self.res_x = float(np.median([r.res_x_mm_per_px for r in rows]))
        if not self.res_x > 0:
            print("warning: res_x is not valid in scans.csv, using res_y")
            self.res_x = self.res_y
        c0, c1 = area
        h = int(rows[0].height)
        self.area = area
        self.cols = np.arange(c0, c1 + 1, a.pixel_step)
        r0 = 0 if a.depth_min is None else int(round(a.depth_min / self.res_y))
        r1 = h - 1 if a.depth_max is None else min(h - 1, int(round(a.depth_max / self.res_y)))
        self.rows = np.arange(r0, r1 + 1, a.pixel_step)
        tcp_col = a.tcp_col if a.tcp_col is not None else 0.5 * (c0 + c1 + 1)
        self.tcp_col = tcp_col
        depth = a.tcp_depth_mm
        src = "config/option"
        if depth is None:
            info = read_session_info(self.session)
            depth = float(info["tcp_depth_mm"]) if "tcp_depth_mm" in info else 10.0
            src = "session_info.ini (crosshair of the receiver)" if "tcp_depth_mm" in info else "default"
        self.tcp_depth = depth
        Y = (tcp_col - (self.cols + 0.5)) * self.res_x
        Z = (self.rows + 0.5) * self.res_y - depth
        YY, ZZ = np.meshgrid(Y, Z)
        self.loc = np.stack([np.zeros(YY.size), YY.ravel(), ZZ.ravel()], axis=0)
        self.corners = np.array([[0, Y.min(), Z.min()], [0, Y.min(), Z.max()],
                                 [0, Y.max(), Z.max()], [0, Y.max(), Z.min()]]).T
        print("image area columns %d..%d, rows %d..%d, res x=%.5f y=%.5f mm/px; TCP depth %.2f mm (%s); "
              "total delay %.1f ms - mean(t2 - est_scan) %.1f ms = %.1f ms applied to est_scan_steady_ns"
              % (c0, c1, r0, r1, self.res_x, self.res_y, depth, src, a.total_delay_ms,
                 a.total_delay_ms - self.delay_ms, self.delay_ms), flush=True)
        return True

    # ---- the volume
    def ensure_grid(self, lo, hi):
        """Make sure the grid contains [lo, hi] (mm). False if it would exceed --max-voxels."""
        v, m = self.v, self.a.margin
        if self.oi is None:
            self.oi = np.floor((lo - m) / v).astype(np.int64)
            end = np.ceil((hi + m) / v).astype(np.int64) + 1
            self.dims = (end - self.oi).astype(np.int64)
            if float(np.prod(self.dims.astype(np.float64))) > self.a.max_voxels:
                self.oi = None
                return False
            self._alloc(None, None)
            return True
        origin = self.oi * v
        stop = origin + self.dims * v
        if (lo >= origin).all() and (hi < stop).all():
            return True
        k_lo = np.where(lo < origin, np.ceil((origin - (lo - m)) / v), 0).astype(np.int64)
        k_hi = np.where(hi >= stop, np.ceil(((hi + m) - stop) / v), 0).astype(np.int64)
        new_dims = self.dims + k_lo + k_hi
        if float(np.prod(new_dims.astype(np.float64))) > self.a.max_voxels:
            return False
        old = (self.ssum, self.cnt, self.vol, self.dims)
        self.oi = self.oi - k_lo
        self.dims = new_dims
        self._alloc(old, k_lo)
        return True

    def _alloc(self, old, k_lo):
        shape = tuple(int(d) for d in self.dims)
        ssum = np.zeros(shape, np.float32)
        cnt = np.zeros(shape, np.uint16)
        vol = np.zeros(shape, np.uint8)
        if old is not None:
            s0, c0_, v0, d0 = old
            sl = tuple(slice(int(k), int(k) + int(d)) for k, d in zip(k_lo, d0))
            ssum[sl], cnt[sl], vol[sl] = s0, c0_, v0
        self.ssum, self.cnt = ssum, cnt
        self.vol = vol
        self.view = (vol, (self.oi * self.v).copy())        # published last, one object -> consistent for the GUI
        self.version += 1

    def add_scan(self, img, T):
        R, t = T[:3, :3], T[:3, 3:4] * 1000.0
        Pc = R @ self.corners + t
        if not self.ensure_grid(Pc.min(axis=1), Pc.max(axis=1)):
            self.drop["grid limit"] += 1
            return
        v = self.v
        P = R @ self.loc + t
        ij = np.floor((P - (self.oi * v)[:, None]) / v).astype(np.int64)
        lin = (ij[0] * self.dims[1] + ij[1]) * self.dims[2] + ij[2]
        u, inv = np.unique(lin, return_inverse=True)
        inv = inv.ravel()
        g = img[np.ix_(self.rows, self.cols)].ravel()
        sf, cf, vf = self.ssum.reshape(-1), self.cnt.reshape(-1), self.vol.reshape(-1)
        self.filled += int((cf[u] == 0).sum())
        sf[u] += np.bincount(inv, weights=g).astype(np.float32)
        cf[u] += np.bincount(inv).astype(np.uint16)
        vf[u] = np.clip(np.rint(sf[u] / cf[u]), 1, 255).astype(np.uint8)
        self.plane = np.vstack([Pc.T, t.T])
        self.used += 1
        self.version += 1

    # ---- main step
    def process(self, budget_s=0.25):
        """Add the scans that are ready. Returns how many scans were consumed (used or dropped)."""
        end = time.perf_counter() + budget_s
        n = 0
        a = self.a
        while self.pending and time.perf_counter() < end:
            if self.area is None and not self.try_area():
                break
            if self.area is None or not self.pending:
                continue
            r = self.pending[0]
            stamp = int(getattr(r, self.stamp_col))
            if self.replay and stamp > self.now_ns():
                break                                 # replay: this scan has not 'happened' yet
            ts = stamp - self.hw_delay_ns()
            p = self.pose
            if p.n < 2:
                break
            if ts > p.t[p.n - 1]:
                if self.replay:                       # the whole pose log is read: nothing newer will come
                    self.pending.popleft(); n += 1; self.drop["outside pose log"] += 1
                    continue
                break                                 # live: the pose log has not reached this scan yet
            if ts < p.t[0]:
                self.pending.popleft(); n += 1; self.drop["before pose log"] += 1
                continue
            i = p.nearest(ts)
            if abs(int(p.t[i]) - ts) / 1e6 > a.max_pose_gap_ms:
                self.pending.popleft(); n += 1; self.drop["pose gap"] += 1
                continue
            img = self.read_frame(r)
            if img is None:
                break
            self.pending.popleft()
            n += 1
            if a.min_mean > 0 and img[:, self.area[0]:self.area[1] + 1].mean() < a.min_mean:
                self.drop["dark"] += 1
                continue
            self.add_scan(img, p.T[i].reshape(4, 4, order="F"))
            if not self.replay:
                self.latency_ms = (time.monotonic_ns() - stamp) / 1e6
        return n

    def drain(self, max_s=120.0):
        """Headless: process everything that is available (used by tests / --save without GUI)."""
        t0 = time.time()
        while time.time() - t0 < max_s:
            got = self.poll()
            n = self.process(1.0)
            if got == 0 and n == 0:
                break

    # ---- worker thread
    def run_forever(self):
        while not self.stop_flag:
            try:
                got = self.poll()
                n = self.process()
                if got == 0 and n == 0:
                    time.sleep(0.03)
            except Exception:
                self.error = traceback.format_exc()
                print(self.error, file=sys.stderr, flush=True)
                return

    # ---- text for the GUI
    def status(self):
        if self.error:
            return "ERROR: " + self.error.strip().splitlines()[-1]
        wait = []
        if self.session is None:
            wait.append("waiting for a session folder that is being recorded ('Record' in frame_receiver)")
        if self.pose_path is None or self.pose.n == 0:
            wait.append("waiting for a pose file that is being written (franka_logger)")
        if wait and self.used == 0:
            return "\n".join(wait)
        s = "scans %d | waiting %d | filled %.2f M voxels" % (self.used, len(self.pending), self.filled / 1e6)
        if self.dims is not None:
            s += " | grid %d x %d x %d" % tuple(int(d) for d in self.dims)
        if self.latency_ms is not None:
            s += " | delay of the picture %.0f ms" % self.latency_ms
        if self.drop:
            s += "\nskipped: " + ", ".join("%s %d" % kv for kv in self.drop.items())
        if self.pending and self.pose.n and not self.replay:
            lag = (time.monotonic_ns() - int(self.pose.t[self.pose.n - 1])) / 1e6
            if lag > 500:
                s += "\nno new poses for %.1f s (is franka_logger running?)" % (lag / 1e3)
        return s


# ----------------------------------------------------------------------------- main

def num(v):
    return None if v is None or str(v).strip().lower() == "auto" else float(v)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=None)
    ap.add_argument("--session", default=None)
    ap.add_argument("--pose", default=None)
    ap.add_argument("--replay", action="store_true")
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--voxel", type=float, default=None)
    ap.add_argument("--mode", default=None,
                    choices=("average", "attenuated_mip", "mip", "translucent", "additive", "iso"))
    ap.add_argument("--refresh", type=float, default=None)
    ap.add_argument("--margin", type=float, default=None)
    ap.add_argument("--max-voxels", type=float, default=None)
    ap.add_argument("--total-delay-ms", type=float, default=None)
    ap.add_argument("--tcp-depth-mm", default=None)
    ap.add_argument("--tcp-col", default=None)
    ap.add_argument("--cols", type=int, nargs=2, default=None)
    ap.add_argument("--depth-min", type=float, default=None)
    ap.add_argument("--depth-max", type=float, default=None)
    ap.add_argument("--min-mean", type=float, default=None)
    ap.add_argument("--pixel-step", type=int, default=None)
    ap.add_argument("--max-pose-gap-ms", type=float, default=None)
    ap.add_argument("--save", default=None)
    ap.add_argument("--no-gui", action="store_true", help="no window: process everything, then --save (for tests)")
    a = ap.parse_args()

    cfg, base = read_config(a.config)                # command line > config.ini > built-in default
    if not a.no_gui:
        ensure_napari_python(cfg, base)
    for name in ("voxel", "refresh", "margin", "max_voxels", "total_delay_ms", "min_mean", "pixel_step",
                 "max_pose_gap_ms"):
        if getattr(a, name) is None:
            setattr(a, name, float(cfg[name]) if name != "pixel_step" else int(float(cfg[name])))
    if a.mode is None:
        a.mode = cfg["mode"]
    a.tcp_depth_mm = num(a.tcp_depth_mm if a.tcp_depth_mm is not None else cfg["tcp_depth_mm"])
    a.tcp_col = num(a.tcp_col if a.tcp_col is not None else cfg["tcp_col"])
    a.session = os.path.expanduser(a.session) if a.session else resolve_path(cfg["sessions_dir"], base)
    if a.pose:
        a.pose = os.path.expanduser(a.pose)

    rec = Recon(a, a.replay)
    if a.no_gui:
        rec.drain()
        print(rec.status())
        save(rec, a.save)
        return

    import napari                                    # after argparse so --help works without napari
    from qtpy.QtCore import QTimer

    viewer = napari.Viewer(ndisplay=3)
    state = {"layer": None, "probe": None, "ver": -1, "text_ok": True}

    def set_text(s):
        if not state["text_ok"]:
            return
        try:
            viewer.text_overlay.visible = True
            viewer.text_overlay.text = s
        except Exception:
            state["text_ok"] = False
            print(s)

    def redraw():
        try:
            if rec.view is not None and rec.version != state["ver"] and not state.get("dead"):
                state["ver"] = rec.version
                vol, origin = rec.view
                lay = state["layer"]
                if lay is None:
                    state["dead"] = True                 # stays True if add_image fails (e.g. no OpenGL): no retry loop
                    lay = viewer.add_image(
                        vol, name="volume", scale=(rec.v,) * 3, translate=origin, rendering=a.mode,
                        colormap="gray", contrast_limits=(1, 255),
                        blending="translucent" if a.mode in ("mip", "iso") else "additive")
                    state["dead"] = False
                    state["layer"] = lay                 # remember it first: a later failure must not add it again
                    for fn in (lambda: setattr(viewer.dims, "axis_labels", ("x", "y", "z")),
                               lambda: setattr(viewer.scale_bar, "visible", True),
                               viewer.reset_view):
                        try:
                            fn()
                        except Exception:
                            pass
                else:
                    lay.translate = origin
                    lay.data = vol                       # same array -> re-upload; new array -> grown grid
                if rec.plane is not None:
                    if state["probe"] is None:
                        pts = viewer.add_points(
                            rec.plane, name="probe", size=2.5, ndim=3,
                            face_color=["yellow"] * 4 + ["red"])
                        state["probe"] = pts
                    else:
                        state["probe"].data = rec.plane
            set_text(rec.status())
        except Exception:
            traceback.print_exc()

    th = threading.Thread(target=rec.run_forever, daemon=True)
    th.start()
    timer = QTimer()
    timer.setInterval(max(50, int(a.refresh * 1000)))
    timer.timeout.connect(redraw)
    timer.start()
    redraw()
    napari.run()
    rec.stop_flag = True
    th.join(timeout=2)
    save(rec, a.save)


def save(rec, out):
    if not out:
        return
    if rec.vol is None:
        print("nothing to save: no scan was added")
        return
    os.makedirs(out, exist_ok=True)
    np.save(os.path.join(out, "volume.npy"), rec.vol)
    meta = dict(origin_mm=(rec.oi * rec.v).tolist(), voxel_mm=rec.v, shape=[int(d) for d in rec.dims],
                order="x,y,z", frame="robot base", total_delay_ms=rec.a.total_delay_ms, delay_ms=rec.delay_ms,
                stamp=rec.stamp_col, tcp_depth_mm=rec.tcp_depth, tcp_col=rec.tcp_col, res_x=rec.res_x,
                res_y=rec.res_y)
    with open(os.path.join(out, "volume_meta.json"), "w") as f:
        json.dump(meta, f, indent=2)
    print("saved %s (volume.npy, volume_meta.json)" % out)


if __name__ == "__main__":
    main()
