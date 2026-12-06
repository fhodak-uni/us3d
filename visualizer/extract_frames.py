#!/usr/bin/env python3
"""Cut a small sample out of a (large) session: same format, only some scans.

    python3 extract_frames.py SESSION_DIR --out SAMPLE_DIR [--count 40 | --every 25 | --frames 10 500 900]
                              [--first N] [--last N] [--t-start S --t-stop S] [--with-pose]

The result is a normal session folder (scans.csv, frames.bin, session_info.ini, session.txt) that
offline_view.py / live_view.py can read; zip it and send it. Scans are picked evenly over the chosen time range
(--count, default 40) or every N-th (--every) or by row number in scans.csv (--frames).
--first / --last keep one contiguous range of scans (all of them, unless --every / --count is also given), e.g.
`--last 2400` cuts everything after scan 2400; row numbers are the frame numbers shown in tune.py.
--with-pose also copies the poses around the picked scans (+-1 s), so the sample can be reconstructed too.
Offsets in scans.csv are rewritten for the new frames.bin; everything else in a row is kept unchanged.
"""
import argparse
import glob
import os
import shutil
import sys

import numpy as np
import pandas as pd


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("session")
    ap.add_argument("--out", required=True)
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--count", type=int, default=None)
    g.add_argument("--every", type=int, default=None)
    g.add_argument("--frames", type=int, nargs="+", default=None, help="row numbers (0-based) in scans.csv")
    ap.add_argument("--first", type=int, default=None, help="first scan to keep (row number in scans.csv, as in tune.py)")
    ap.add_argument("--last", type=int, default=None, help="last scan to keep (inclusive); everything after it is cut")
    ap.add_argument("--t-start", type=float, default=None, help="seconds from the first scan")
    ap.add_argument("--t-stop", type=float, default=None)
    ap.add_argument("--with-pose", action="store_true")
    a = ap.parse_args()

    session = os.path.expanduser(a.session)
    scans = pd.read_csv(os.path.join(session, "scans.csv"))
    data = np.memmap(os.path.join(session, "frames.bin"), dtype=np.uint8, mode="r")
    stamp = "est_scan_steady_ns"
    rel = (scans[stamp].to_numpy() - scans[stamp].iloc[0]) / 1e9

    if a.frames:
        pick = np.array([i for i in a.frames if 0 <= i < len(scans)], int)
    else:
        ok = np.ones(len(scans), bool)
        if a.first is not None:
            ok &= np.arange(len(scans)) >= a.first
        if a.last is not None:
            ok &= np.arange(len(scans)) <= a.last
        if a.t_start is not None:
            ok &= rel >= a.t_start
        if a.t_stop is not None:
            ok &= rel <= a.t_stop
        rows = np.where(ok)[0]
        if len(rows) == 0:
            sys.exit("no scan in that time range")
        if a.every:
            pick = rows[::a.every]
        elif (a.first is not None or a.last is not None) and a.count is None:
            pick = rows                                   # a cut range keeps every scan in it
        else:
            n = min(a.count or 40, len(rows))
            pick = rows[np.linspace(0, len(rows) - 1, n).round().astype(int)]
    if len(pick) == 0:
        sys.exit("nothing selected")

    out = os.path.expanduser(a.out)
    os.makedirs(out, exist_ok=True)
    sub = scans.iloc[pick].copy()
    pos = 0
    with open(os.path.join(out, "frames.bin"), "wb") as f:
        for k, i in enumerate(pick):
            r = scans.iloc[i]
            buf = np.asarray(data[int(r.offset_bytes):int(r.offset_bytes) + int(r.size_bytes)])
            f.write(buf.tobytes())
            sub.iloc[k, sub.columns.get_loc("offset_bytes")] = pos
            pos += len(buf)
    sub.to_csv(os.path.join(out, "scans.csv"), index=False)
    for name in ("session_info.ini", "session.txt"):
        if os.path.isfile(os.path.join(session, name)):
            shutil.copy(os.path.join(session, name), out)

    if a.with_pose:
        pf = sorted(glob.glob(os.path.join(session, "pose_*.csv")), key=os.path.getmtime)
        if not pf:
            print("no pose_*.csv in the session, nothing to copy")
        else:
            lines = open(pf[-1]).read().splitlines()
            head = [l for l in lines if l.startswith("#") and not l.startswith("# end")]
            cols = [l for l in lines if l.startswith("t_steady_ns")][0]
            body = [l for l in lines if l and l[0] != "#" and not l.startswith("t_steady_ns")]
            t = np.array([int(l.split(",", 1)[0]) for l in body], np.int64)
            ts = scans[stamp].to_numpy()[pick]
            keep = np.zeros(len(t), bool)
            for s in ts:                                    # +-1 s around every picked scan
                keep |= (t >= s - 1_000_000_000) & (t <= s + 1_000_000_000)
            with open(os.path.join(out, os.path.basename(pf[-1])), "w") as f:
                f.write("\n".join(head + [cols] + [b for b, k in zip(body, keep) if k]) + "\n")
            print(f"pose rows kept: {int(keep.sum())} of {len(body)}")

    size = os.path.getsize(os.path.join(out, "frames.bin")) / 1e6
    print(f"{len(pick)} of {len(scans)} scans -> {out}  (frames.bin {size:.1f} MB)")
    print("rows in scans.csv:", " ".join(str(int(i)) for i in pick[:20]) + (" ..." if len(pick) > 20 else ""))


if __name__ == "__main__":
    main()
