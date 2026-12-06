#!/usr/bin/env python3
"""Offline 3D reconstruction of a finished session, and a napari view of it.

    python3 offline_view.py [SESSION_DIR]            reconstruct (or load the saved result), write volume.nrrd etc.
                                                     (export = 1 in config.ini), and open napari
    python3 offline_view.py SESSION_DIR --no-export  do not write the export files
    python3 offline_view.py SESSION_DIR --no-view    only compute and save
    python3 offline_view.py SESSION_DIR --no-view --no-figures --segment
                                                     what frame_receiver runs for 'Build .nrrd': volume.nrrd (+ volume_mask.nrrd
                                                     with --segment) and summary.txt, without the figures

SESSION_DIR is a folder written by frame_receiver ("Record"): scans.csv, frames.bin, pose_*.csv
(+ session_info.ini). Without it the newest session in sessions_dir (config.ini) is used.

The result goes to SESSION_DIR/reconstruction/ (volume.npy, volume_meta.json). The next call with the
same parameters loads it instead of computing again (only if the export files below exist, when export is on);
--recompute forces the calculation, --export forces it together with the export. The export writes
    volume.nrrd         for other 3D programs (mm; origin = corner of the grid in the base frame)
    slices.png/.svg     orthogonal slices and maximum-intensity projections
    path.png/.svg       path of the TCP and spacing between consecutive scans
    summary.txt         counts, fill %, scan spacing
    volume_mask.nrrd    only with --segment: the lumen of every scan found by ../segmentation/segment.py (parameters from its
                        config.ini), put into the same voxels. Binary, uint8: 1 = lumen, 0 = anything else (at least half of
                        the samples that fell into a voxel must be lumen; a voxel that was not scanned is 0 as well)

How it works (the same geometry as live_view.py; the two programs are kept self-contained on purpose)
  1. Time of each scan = est_scan_steady_ns - (total_delay_ms - mean(t2 - est_scan)): the total delay from
     the temporal calibration, reduced by what est_scan_steady_ns already removed (TCP/IP delay + half
     the poll window). Both logs use the same monotonic clock, so they are joined directly.
  2. The robot pose at that time is the nearest sample of the 1 kHz log.
  3. A pixel (column, row) is a point in the TCP frame:
         x = 0 (the image plane),
         y = (centre_column - column) * res_x      (+y = to the LEFT of the displayed image)
         z = row * res_y - tcp_depth               (+z = depth; the TCP is at tcp_depth in the image)
     and in the base frame:  p = R * [0, y, z] + t   (O_T_EE = [R t], t in mm).
  4. Each pixel goes to the nearest voxel; a voxel is the mean of the pixels that fell into it.
     Empty voxels are 0 and scanned voxels are 1..255, so 0 always means 'not scanned'. No hole filling.

Settings come from config.ini next to this file; command-line options win.
Options (default in config.ini)
  --pose FILE           default: pose_*.csv inside the session folder
  --out DIR             default: SESSION_DIR/reconstruction
  --voxel MM, --pixel-step N, --total-delay-ms MS, --max-pose-gap-ms MS, --min-mean V
  --tcp-depth-mm MM|auto   auto = the crosshair value saved by the receiver (session_info.ini), else 10
  --tcp-col COL|auto       auto = centre of the image area
  --depth-min/--depth-max MM   use only this depth range of the image
  --t-start/--t-stop S         use only scans in this range of seconds from the first scan
  --every N            use only every N-th scan (default 1 = all): simulates N times faster motion over the tissue
  --max-voxels N       refuse a larger grid (default 3e8)
  --segment            also build the lumen mask volume (volume_mask.nrrd, see above); segmentation_dir in config.ini
  --no-figures         the export writes volume.nrrd and summary.txt only (no slices.png/.svg, path.png/.svg)
  --nice N             lower the priority of this process by N (Linux): used when the receiver starts it
  --mode M             napari 3D rendering: average (default), attenuated_mip, mip, translucent, additive, iso, minip
  --vessels            show DARK structures: minimum-intensity rendering, not-scanned voxels (0) set to white
  --slices             start in 2D slice view (toggle with the 2D/3D button, bottom left)
  --gamma G            brightness curve (default 1.0)
  --lang hr|en         language of the exported figures (default hr)
"""
import argparse
import configparser
import glob
import json
import os
import re
import sys

import numpy as np
import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULTS = dict(sessions_dir="../data/sessions", total_delay_ms="90.1", tcp_depth_mm="auto", tcp_col="auto",
                voxel="0.5", mode="average", pixel_step="2", max_pose_gap_ms="5.0", min_mean="0", export="1", python="",
                segmentation_dir="../segmentation")


# ----------------------------------------------------------------------------- config / files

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
    if not re.search(r"^\s*\[[^\]]+\]\s*$", text, re.M):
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


def num(v):
    return None if v is None or str(v).strip().lower() == "auto" else float(v)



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


def newest_session(folder):
    best = None
    for p in glob.glob(os.path.join(folder, "*", "scans.csv")):
        m = os.path.getmtime(p)
        if best is None or m > best[0]:
            best = (m, os.path.dirname(p))
    return best[1] if best else None


def find_pose(session):
    files = sorted(glob.glob(os.path.join(session, "pose_*.csv")), key=os.path.getmtime)
    return files[-1] if files else None


def load_segmenter(folder):
    """segment.py of the segmentation folder (its config.ini gives the parameters) -> (module, parameter dict)."""
    if not os.path.isfile(os.path.join(folder, "segment.py")):
        sys.exit(f"segmentation: {folder}/segment.py not found (segmentation_dir in config.ini)")
    sys.path.insert(0, folder)
    try:
        import segment
    except ImportError as e:
        sys.exit(f"segmentation needs numpy and scipy in this Python ({e}); see 'python' in config.ini")
    finally:
        sys.path.remove(folder)
    return segment, segment.config_params()


def load_session(session_dir):
    scans = pd.read_csv(os.path.join(session_dir, "scans.csv"))
    data = np.memmap(os.path.join(session_dir, "frames.bin"), dtype=np.uint8, mode="r")
    return scans, data


def get_frame(data, off, size, w, h, fmt):
    buf = np.asarray(data[off:off + size])
    if fmt == 1:                                           # Gray8
        return buf.reshape(h, w).astype(np.float32)
    return buf.reshape(h, w, 3).astype(np.float32).mean(axis=2)


def image_area(data, scans):
    """First and last column that contain image data (not the black padding)."""
    idx = np.linspace(0, len(scans) - 1, min(20, len(scans))).astype(int)
    acc = None
    for i in idx:
        r = scans.iloc[i]
        img = get_frame(data, int(r.offset_bytes), int(r.size_bytes), int(r.width), int(r.height),
                        int(r.pixel_format))
        cm = img.mean(axis=0)
        acc = cm if acc is None else acc + cm
    ok = (acc / len(idx)) > 0.5                 # > 0.5: also true for a mask session where the image area is all 1
    best, cur, start, best_start = 0, 0, 0, 0              # longest contiguous run of columns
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
        raise SystemExit("could not find the image area (all columns dark?)")
    return best_start, best_start + best - 1


TXT = {
    "hr": dict(slice="Presjek", mip="Maksimalna projekcija", x="x [mm]", y="y [mm]", z="z [mm]",
               path="Putanja TCP-a", spacing="Razmak uzastopnih scanova [mm]", n="Broj scanova",
               s_xy="(a) z = {v:.1f} mm", s_xz="(b) y = {v:.1f} mm", s_yz="(c) x = {v:.1f} mm"),
    "en": dict(slice="Slice", mip="Maximum projection", x="x [mm]", y="y [mm]", z="z [mm]",
               path="TCP path", spacing="Spacing of consecutive scans [mm]", n="Number of scans",
               s_xy="(a) z = {v:.1f} mm", s_xz="(b) y = {v:.1f} mm", s_yz="(c) x = {v:.1f} mm"),
}


def write_nrrd(path, vol, origin_mm, voxel_mm):
    """Raw NRRD, 3D uint8; vol is indexed [x, y, z]."""
    nx, ny, nz = vol.shape
    data = np.ascontiguousarray(vol.transpose(2, 1, 0))     # x varies fastest
    hdr = ("NRRD0004\n"
           "type: uint8\n"
           "dimension: 3\n"
           "space: left-posterior-superior\n"
           f"sizes: {nx} {ny} {nz}\n"
           f"space directions: ({voxel_mm},0,0) (0,{voxel_mm},0) (0,0,{voxel_mm})\n"
           "kinds: domain domain domain\n"
           "endian: little\n"
           "encoding: raw\n"
           f"space origin: ({origin_mm[0]:.4f},{origin_mm[1]:.4f},{origin_mm[2]:.4f})\n"
           "\n")
    with open(path, "wb") as f:
        f.write(hdr.encode("ascii"))
        f.write(data.tobytes())


# ----------------------------------------------------------------------------- reconstruction

def reconstruct(a, session, pose_path, out, export):
    """Computes the volume. Returns (vol, origin_mm, meta). With export=True also writes NRRD, figures, summary."""
    L = TXT[a.lang]
    stamp_col = "est_scan_steady_ns"
    seg = seg_params = None
    if a.segment:
        seg, seg_params = load_segmenter(a.segmentation_dir)
        print("segmentation: " + " ".join(f"{k}={v}" for k, v in seg_params.items()))

    scans, data = load_session(session)
    pose = pd.read_csv(pose_path, comment="#")
    tp = pose["t_steady_ns"].to_numpy(np.int64)
    if np.any(np.diff(tp) < 0):
        pose = pose.iloc[np.argsort(tp)].reset_index(drop=True)
        tp = pose["t_steady_ns"].to_numpy(np.int64)
    T_all = pose[[f"O_T_EE_{i}" for i in range(16)]].to_numpy(float)     # column-major 4x4, metres

    # time of each scan: est_scan - (total delay - what est_scan already removed)
    bias_ms = float(np.mean((scans["t2_steady_ns"] - scans[stamp_col]).to_numpy(float))) / 1e6
    delay_ms = a.total_delay_ms - bias_ms
    ts = scans[stamp_col].to_numpy(np.int64) - int(round(delay_ms * 1e6))
    t0 = scans[stamp_col].iloc[0]
    sel = np.ones(len(scans), bool)
    why = {"outside pose log": 0, "time range": 0, "dark (air)": 0}
    idx = np.clip(np.searchsorted(tp, ts), 1, len(tp) - 1)
    idx = np.where(np.abs(tp[idx - 1] - ts) <= np.abs(tp[idx] - ts), idx - 1, idx)
    gap_ms = np.abs(tp[idx] - ts) / 1e6
    bad = (ts < tp[0]) | (ts > tp[-1]) | (gap_ms > a.max_pose_gap_ms)
    why["outside pose log"] = int(bad.sum())
    sel &= ~bad
    rel_s = (scans[stamp_col].to_numpy() - t0) / 1e9
    if a.t_start is not None:
        sel &= rel_s >= a.t_start
    if a.t_stop is not None:
        sel &= rel_s <= a.t_stop
    why["time range"] = int((~sel).sum()) - why["outside pose log"]
    if a.every > 1:        # simulates N times faster motion: same path, N times fewer scans
        before = int(sel.sum())
        sel &= (np.arange(len(scans)) % a.every == 0)
        why["every"] = before - int(sel.sum())
    if not sel.any():
        sys.exit("no scan overlaps the pose log: are both logs from the same boot of the computer?")

    res_y = float(np.median(scans["res_y_mm_per_px"]))
    res_x = float(np.median(scans["res_x_mm_per_px"]))
    if not res_x > 0:
        print("warning: res_x is not valid in scans.csv, using res_y")
        res_x = res_y
    c0, c1 = image_area(data, scans)
    cols = np.arange(c0, c1 + 1, a.pixel_step)
    h = int(scans["height"].iloc[0])
    r0 = 0 if a.depth_min is None else int(round(a.depth_min / res_y))
    r1 = h - 1 if a.depth_max is None else min(h - 1, int(round(a.depth_max / res_y)))
    rows = np.arange(r0, r1 + 1, a.pixel_step)
    tcp_col = a.tcp_col if a.tcp_col is not None else 0.5 * (c0 + c1 + 1)       # in pixel-centre units
    Y = (tcp_col - (cols + 0.5)) * res_x                       # +y to the left of the displayed image
    Z = (rows + 0.5) * res_y - a.tcp_depth_mm                  # +z = depth
    YY, ZZ = np.meshgrid(Y, Z)                                 # [row, col]
    loc = np.stack([np.zeros(YY.size), YY.ravel(), ZZ.ravel()], axis=0)   # 3 x N (TCP frame)
    print(f"scans {len(scans)}, selected {int(sel.sum())}; res x={res_x:.5f} y={res_y:.5f} mm/px; "
          f"columns {c0}..{c1}, rows {r0}..{r1}, step {a.pixel_step}; TCP depth {a.tcp_depth_mm:.2f} mm; "
          f"total delay {a.total_delay_ms} ms - mean(t2 - est_scan) {bias_ms:.2f} ms = {delay_ms:.2f} ms on {stamp_col}")

    # grid extent (corners of every selected scan plane)
    corners = np.array([[0, Y.min(), Z.min()], [0, Y.min(), Z.max()],
                        [0, Y.max(), Z.min()], [0, Y.max(), Z.max()]]).T
    lo = np.full(3, np.inf)
    hi = np.full(3, -np.inf)
    for i in np.where(sel)[0]:
        T = T_all[idx[i]].reshape(4, 4, order="F")
        P = T[:3, :3] @ corners + T[:3, 3:4] * 1000.0
        lo = np.minimum(lo, P.min(axis=1))
        hi = np.maximum(hi, P.max(axis=1))
    v = a.voxel
    origin = np.floor(lo / v) * v
    dims = np.ceil((hi - origin) / v).astype(np.int64) + 1
    nvox = int(np.prod(dims.astype(np.float64)))
    print(f"grid {dims[0]} x {dims[1]} x {dims[2]} voxels of {v} mm ({nvox / 1e6:.1f} M); "
          f"extent {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2] - lo[2]:.0f} mm")
    if nvox > a.max_voxels:
        sys.exit(f"grid has {nvox / 1e6:.0f} M voxels (limit {a.max_voxels / 1e6:.0f} M): "
                 f"use a larger --voxel, or restrict the scans with --t-start/--t-stop")

    # accumulate
    ssum = np.zeros(nvox, np.float32)
    cnt = np.zeros(nvox, np.uint16)
    mcnt = np.zeros(nvox, np.uint16) if seg else None     # samples of a voxel that are lumen
    used = []
    for k, i in enumerate(np.where(sel)[0]):
        r = scans.iloc[i]
        img = get_frame(data, int(r.offset_bytes), int(r.size_bytes), int(r.width), int(r.height), int(r.pixel_format))
        if a.min_mean > 0 and img[:, c0:c1 + 1].mean() < a.min_mean:
            why["dark (air)"] += 1
            continue
        g = img[np.ix_(rows, cols)].ravel()
        T = T_all[idx[i]].reshape(4, 4, order="F")
        P = T[:3, :3] @ loc + T[:3, 3:4] * 1000.0
        ij = np.floor((P - origin[:, None]) / v).astype(np.int64)
        lin = (ij[0] * dims[1] + ij[1]) * dims[2] + ij[2]
        u, inv = np.unique(lin, return_inverse=True)
        inv = inv.ravel()
        ssum[u] += np.bincount(inv, weights=g).astype(np.float32)
        cnt[u] += np.bincount(inv).astype(np.uint16)
        if seg:
            lumen = seg.segment(img.astype(np.uint8), float(r.res_y_mm_per_px), **seg_params).mask
            mcnt[u] += np.bincount(inv, weights=(lumen[np.ix_(rows, cols)].ravel() > 0)).astype(np.uint16)
        used.append(i)
        if (k + 1) % (50 if seg else 200) == 0:
            print(f"  {k + 1}/{int(sel.sum())} scans", flush=True)
    if not used:
        sys.exit("no scan was used (all dark?)")
    filled = cnt > 0
    mask = None
    if seg:                                                   # lumen = at least half of the samples in the voxel
        mask = (filled & (mcnt.astype(np.int32) * 2 >= cnt.astype(np.int32))).astype(np.uint8).reshape(tuple(dims))
    vol = np.zeros(nvox, np.uint8)
    vol[filled] = np.clip(np.rint(ssum[filled] / cnt[filled]), 1, 255).astype(np.uint8)   # 0 = not scanned
    vol = vol.reshape(tuple(dims))
    filled = filled.reshape(tuple(dims))
    cnt = cnt.reshape(tuple(dims))

    meta = dict(origin_mm=origin.tolist(), voxel_mm=v, shape=[int(d) for d in dims], order="x,y,z",
                frame="robot base", total_delay_ms=a.total_delay_ms, delay_ms=delay_ms, stamp=stamp_col,
                tcp_depth_mm=a.tcp_depth_mm, tcp_col=tcp_col, res_x=res_x, res_y=res_y, segmentation=seg_params)
    os.makedirs(out, exist_ok=True)
    used_pos = np.array([T_all[idx[i]][12:15] * 1000.0 for i in used])
    step = np.linalg.norm(np.diff(used_pos, axis=0), axis=1) if len(used_pos) > 1 else np.zeros(1)
    fill_pct = 100.0 * filled.sum() / filled.size
    box = [np.where(filled.any(axis=ax))[0] for ax in ((1, 2), (0, 2), (0, 1))]
    inbox = np.prod([b[-1] - b[0] + 1 for b in box])
    lines = [
        f"session: {session}",
        f"scans in session: {len(scans)}   used: {len(used)}",
        f"skipped: outside pose log {why['outside pose log']}, outside time range {why['time range']}, dark {why['dark (air)']}"
        + (f", dropped by --every {a.every}: {why['every']}" if a.every > 1 else ""),
        f"time correction: total {a.total_delay_ms} ms - mean(t2 - est_scan) {bias_ms:.2f} ms = {delay_ms:.2f} ms on {stamp_col}; "
        f"pose gap median {np.median(gap_ms[sel]):.2f} ms, max {gap_ms[sel].max():.2f} ms",
        f"grid: {dims[0]} x {dims[1]} x {dims[2]} voxels of {v} mm; origin {origin[0]:.1f}, {origin[1]:.1f}, {origin[2]:.1f} mm (robot base)",
        f"filled voxels: {int(filled.sum())} ({fill_pct:.1f} % of the grid, {100.0 * filled.sum() / inbox:.1f} % of its bounding box)",
        f"samples per filled voxel: mean {cnt[filled].mean():.1f}, median {np.median(cnt[filled]):.0f}, max {int(cnt.max())}",
        f"spacing of consecutive scans: median {np.median(step):.2f} mm, 95th percentile {np.percentile(step, 95):.2f} mm, max {step.max():.2f} mm",
    ]
    if seg:
        nl = int(mask.sum())
        lines += [f"segmentation: {nl} lumen voxels = {100.0 * nl / max(1, int(filled.sum())):.2f} % of the filled voxels "
                  f"(volume_mask.nrrd: 1 = lumen, 0 = other or not scanned)",
                  "segmentation parameters: " + ", ".join(f"{k} = {v}" for k, v in seg_params.items())]
    print("\n" + "\n".join(lines))
    if export:
        write_nrrd(os.path.join(out, "volume.nrrd"), vol, origin, v)
        names = "volume.nrrd"
        if seg:
            write_nrrd(os.path.join(out, "volume_mask.nrrd"), mask, origin, v)
            names += ", volume_mask.nrrd"
        with open(os.path.join(out, "summary.txt"), "w") as f:
            f.write("\n".join(lines) + "\n")
        if a.no_figures:
            print(f"exported to {out}: {names}, summary.txt")
        else:
            try:
                figures(out, vol, filled, origin, v, used_pos, step, L)
                print(f"exported to {out}: {names}, slices.png/.svg, path.png/.svg, summary.txt")
            except Exception as e:                   # e.g. matplotlib missing: the NRRD is already written
                print(f"exported to {out}: {names}, summary.txt (figures skipped: {e})")
    return vol, origin, meta, mask


def figures(out, vol, filled, origin, v, used_pos, step, L):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 10})
    dims = vol.shape
    ii, jj, kk = np.nonzero(filled[::2, ::2, ::2])
    cx, cy, cz = (int(np.median(ii)) * 2, int(np.median(jj)) * 2, int(np.median(kk)) * 2)
    ex = [origin[0], origin[0] + dims[0] * v]
    ey = [origin[1], origin[1] + dims[1] * v]
    ez = [origin[2], origin[2] + dims[2] * v]
    fig, ax = plt.subplots(2, 3, figsize=(14, 8.5))
    panels = [
        (vol[:, :, cz].T, [ex[0], ex[1], ey[0], ey[1]], L["x"], L["y"], L["s_xy"].format(v=origin[2] + (cz + .5) * v)),
        (vol[:, cy, :].T, [ex[0], ex[1], ez[0], ez[1]], L["x"], L["z"], L["s_xz"].format(v=origin[1] + (cy + .5) * v)),
        (vol[cx, :, :].T, [ey[0], ey[1], ez[0], ez[1]], L["y"], L["z"], L["s_yz"].format(v=origin[0] + (cx + .5) * v)),
    ]
    for k, (im, ext, xl, yl, ttl) in enumerate(panels):
        ax[0][k].imshow(im, cmap="gray", vmin=0, vmax=255, origin="lower", extent=ext, aspect="equal")
        ax[0][k].set_title(L["slice"] + " " + ttl, fontsize=10)
        ax[0][k].set_xlabel(xl); ax[0][k].set_ylabel(yl)
    mips = [(vol.max(axis=2).T, panels[0][1], L["x"], L["y"]),
            (vol.max(axis=1).T, panels[1][1], L["x"], L["z"]),
            (vol.max(axis=0).T, panels[2][1], L["y"], L["z"])]
    for k, (im, ext, xl, yl) in enumerate(mips):
        ax[1][k].imshow(im, cmap="gray", vmin=0, vmax=255, origin="lower", extent=ext, aspect="equal")
        ax[1][k].set_title(L["mip"], fontsize=10)
        ax[1][k].set_xlabel(xl); ax[1][k].set_ylabel(yl)
    fig.tight_layout()
    for e in ("png", "svg"):
        fig.savefig(os.path.join(out, f"slices.{e}"), dpi=200)
    plt.close(fig)

    from mpl_toolkits.mplot3d import Axes3D  # noqa: F401
    fig = plt.figure(figsize=(12, 5))
    a3 = fig.add_subplot(1, 2, 1, projection="3d")
    a3.plot(used_pos[:, 0], used_pos[:, 1], used_pos[:, 2], "-", color="tab:red", lw=1)
    a3.set_xlabel(L["x"]); a3.set_ylabel(L["y"]); a3.set_zlabel(L["z"]); a3.set_title(L["path"])
    a2 = fig.add_subplot(1, 2, 2)
    a2.hist(step, bins=60, color="tab:blue")
    a2.set_xlabel(L["spacing"]); a2.set_ylabel(L["n"])
    fig.tight_layout()
    for e in ("png", "svg"):
        fig.savefig(os.path.join(out, f"path.{e}"), dpi=200)
    plt.close(fig)


# ----------------------------------------------------------------------------- viewing

def view(a, vol, meta):
    import napari                                   # only needed here, so --no-view works without it
    v = float(meta["voxel_mm"])
    origin = meta["origin_mm"]
    mode = a.mode
    if a.vessels:
        mode = "minip"
        vol = vol.copy()
        vol[vol == 0] = 255                          # not scanned -> white, does not win the minimum
    viewer = napari.Viewer(ndisplay=2 if a.slices else 3)
    layer = viewer.add_image(
        vol, name="volume", scale=(v, v, v), translate=origin, rendering=mode,
        colormap="gray", contrast_limits=(1, 255), gamma=a.gamma,
        blending="translucent" if mode in ("mip", "minip", "iso") else "additive")
    viewer.dims.axis_labels = ("x", "y", "z")
    viewer.scale_bar.visible = True
    try:
        viewer.scale_bar.unit = "mm"                 # older napari (0.4.x)
    except Exception:
        try:                                         # newer napari: units belong to the layer
            layer.units = ("mm", "mm", "mm")
        except Exception:
            pass
    print(f"volume {vol.shape}, voxel {v} mm, origin {origin} mm, rendering '{mode}'")
    print("Tip: drag the contrast slider (layer controls, top left) to change what is visible; "
          "right-click a slider for exact values.")
    napari.run()


# ----------------------------------------------------------------------------- main

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("session", nargs="?", default=None)
    ap.add_argument("--config", default=None)
    ap.add_argument("--pose", default=None)
    ap.add_argument("--out", default=None)
    ap.add_argument("--recompute", action="store_true")
    ap.add_argument("--export", action="store_true")
    ap.add_argument("--no-export", action="store_true")
    ap.add_argument("--no-view", action="store_true")
    ap.add_argument("--voxel", type=float, default=None)
    ap.add_argument("--pixel-step", type=int, default=None)
    ap.add_argument("--total-delay-ms", type=float, default=None)
    ap.add_argument("--max-pose-gap-ms", type=float, default=None)
    ap.add_argument("--min-mean", type=float, default=None)
    ap.add_argument("--tcp-depth-mm", default=None)
    ap.add_argument("--tcp-col", default=None)
    ap.add_argument("--depth-min", type=float, default=None)
    ap.add_argument("--depth-max", type=float, default=None)
    ap.add_argument("--every", type=int, default=1)
    ap.add_argument("--t-start", type=float, default=None)
    ap.add_argument("--t-stop", type=float, default=None)
    ap.add_argument("--max-voxels", type=float, default=3e8)
    ap.add_argument("--mode", default=None,
                    choices=("average", "attenuated_mip", "mip", "translucent", "additive", "iso", "minip"))
    ap.add_argument("--segment", action="store_true")
    ap.add_argument("--no-figures", action="store_true")
    ap.add_argument("--nice", type=int, default=0)
    ap.add_argument("--vessels", action="store_true")
    ap.add_argument("--slices", action="store_true")
    ap.add_argument("--gamma", type=float, default=1.0)
    ap.add_argument("--lang", choices=("hr", "en"), default="hr")
    a = ap.parse_args()

    if a.nice:
        try:
            os.nice(a.nice)
        except (AttributeError, OSError):
            pass
    cfg, base = read_config(a.config)                # command line > config.ini > built-in default
    a.segmentation_dir = resolve_path(cfg["segmentation_dir"], base)
    if not a.no_view:
        ensure_napari_python(cfg, base)
    for name in ("voxel", "total_delay_ms", "min_mean", "max_pose_gap_ms"):
        if getattr(a, name) is None:
            setattr(a, name, float(cfg[name]))
    if a.pixel_step is None:
        a.pixel_step = int(float(cfg["pixel_step"]))
    if a.mode is None:
        a.mode = cfg["mode"]

    session = a.session
    if session is None:
        folder = resolve_path(cfg["sessions_dir"], base)
        session = newest_session(folder)
        if session is None:
            sys.exit(f"no session found in {folder}")
        print(f"newest session: {session}")
    session = os.path.expanduser(session)
    if not os.path.isfile(os.path.join(session, "scans.csv")):
        sys.exit(f"{session} is not a session folder (no scans.csv)")
    pose_path = os.path.expanduser(a.pose) if a.pose else find_pose(session)
    if not pose_path or not os.path.isfile(pose_path):
        sys.exit(f"no pose file: there is no pose_*.csv in {session} (was 'Robot pose' ticked?). Give --pose FILE.")

    tcp_depth = num(a.tcp_depth_mm if a.tcp_depth_mm is not None else cfg["tcp_depth_mm"])
    if tcp_depth is None:
        info = read_session_info(session)
        tcp_depth = float(info["tcp_depth_mm"]) if "tcp_depth_mm" in info else 10.0
        print(f"TCP depth {tcp_depth:.2f} mm from " + ("session_info.ini (crosshair of the receiver)"
                                                       if "tcp_depth_mm" in info else "the default"))
    a.tcp_depth_mm = tcp_depth
    a.tcp_col = num(a.tcp_col if a.tcp_col is not None else cfg["tcp_col"])

    out = os.path.expanduser(a.out) if a.out else os.path.join(session, "reconstruction")
    seg_params = load_segmenter(a.segmentation_dir)[1] if a.segment else None
    params = dict(segment=a.segment, seg_params=seg_params, voxel=a.voxel, pixel_step=a.pixel_step, total_delay_ms=a.total_delay_ms, tcp_depth_mm=a.tcp_depth_mm,
                  tcp_col=a.tcp_col, depth_min=a.depth_min, depth_max=a.depth_max, t_start=a.t_start,
                  t_stop=a.t_stop, every=a.every, min_mean=a.min_mean, max_pose_gap_ms=a.max_pose_gap_ms,
                  pose=os.path.basename(pose_path), pose_bytes=os.path.getsize(pose_path),
                  scans_bytes=os.path.getsize(os.path.join(session, "scans.csv")))

    vol = meta = None
    npy, mj = os.path.join(out, "volume.npy"), os.path.join(out, "volume_meta.json")
    npy_mask = os.path.join(out, "volume_mask.npy")
    want_export = a.export or (str(cfg["export"]).strip().lower() in ("1", "true", "yes", "on") and not a.no_export)
    if not (a.recompute or a.export) and os.path.isfile(npy) and os.path.isfile(mj) and \
            (not a.segment or os.path.isfile(npy_mask)) and \
            (not want_export or (os.path.isfile(os.path.join(out, "volume.nrrd")) and
                                 (not a.segment or os.path.isfile(os.path.join(out, "volume_mask.nrrd"))))):
        with open(mj) as f:
            m = json.load(f)
        if m.get("params") == params:
            vol, meta = np.load(npy), m
            print(f"loaded the saved reconstruction from {out} (same parameters; --recompute to redo)")
    if vol is None:
        vol, origin, meta, mask = reconstruct(a, session, pose_path, out, want_export)
        meta["params"] = params
        os.makedirs(out, exist_ok=True)
        np.save(npy, vol)
        if mask is not None:
            np.save(npy_mask, mask)
        with open(mj, "w") as f:
            json.dump(meta, f, indent=2)
        print(f"saved {npy}")
    if not a.no_view:
        view(a, vol, meta)


if __name__ == "__main__":
    main()
