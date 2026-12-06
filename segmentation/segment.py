#!/usr/bin/env python3
"""Segmentacija lumena na sirovim ultrazvučnim slikama - standardni koraci iz literature i jedno vlastito pravilo (okruženost tkivom).

    python3 segment.py SESIJA [--frames 0 3 5] [--out MAPA] [--depth-mm 27] [--passes 3] [--sigma 2]
                       [--depth-comp 1.0] [--ratio-hi 1.6] [--min-area-mm2 4] [--min-ring 0.7] [--contour-smooth 2]
    python3 segment.py SESIJA --export       (maske svih skenova kao nova sesija)
    python3 segment.py --worker              (stdin/stdout: segmentira slike koje šalje frame_receiver, vidi dolje)

Koraci:
  1  odbacivanje vodenog sloja i crnih rubnih stupaca
  2  Gaussov filtar (--passes prolaza, sigma --sigma px)
  3  izravnavanje po dubini (kompenzacija slabljenja, vrsta TGC-a): dijeli se tipičnom svjetlinom na svakoj dubini
  4  mjera tamnoće = globalna razina tkiva (medijan slike) / piksel
  5  prag: piksel pripada lumenu ako je mjera tamnoće > --ratio-hi
  6  morfološko otvaranje
  7  uklanjanje područja manjih od --min-area-mm2
  7b (nije iz literature) okruženost tkivom: najmanje --min-ring prstena 0,6-2,5 mm oko područja mora biti svijetlo
     tkivo; sjene i zrak imaju tamnu okolinu. 0 = isključeno.
  8  glađenje konture (Gaussov filtar maske, prag 0,5)
Sve zadane vrijednosti dolaze iz config.ini (isti ključevi kao opcije), pa naredba, tune.py, frame_receiver i
offline_view.py uvijek koriste iste parametre.

--export zapisuje maske SVIH skenova kao novu sesiju pokraj SESIJE, nazvanu SESIJA + output_suffix (_OBRADA; _OBRADA_2
ako postoji): frames.bin sadrži 255 unutar lumena i 1 drugdje u području slike (0 u crnoj podlozi), ostalo je preslikano,
pa offline_view.py prikazuje lumene kao svijetle voksele. segmentation_params.txt bilježi postavke.

--worker: za frame_receiver (kvačica Segmentation). Čita zahtjeve sa stdin: zaglavlje <4s q I I f> = 'FRM1', broj slike,
širina, visina, mm po pikselu (y), zatim širina*visina bajtova (Gray8). Odgovara na stdout: <4s q I I f> = 'MSK1',
broj slike, širina, visina, trajanje obrade u ms (-1 = pogreška), zatim širina*visina bajtova (255 = lumen, 0 = ostalo).
Na stderr ispisuje 'READY parametri' kad je spreman. Završava kad se stdin zatvori.
"""
import argparse, os, shutil, glob, datetime, struct, sys, time
import numpy as np
from scipy import ndimage as ndi


HERE = os.path.dirname(os.path.abspath(__file__))


def read_config(path=None):
    """key = value lines of config.ini ('#' starts a comment). Missing file = empty dict."""
    kv = {}
    try:
        with open(path or os.path.join(HERE, "config.ini")) as f:
            for ln in f:
                ln = ln.split("#")[0].strip()
                if ln and ln[0] not in ";[" and "=" in ln:
                    k, v = ln.split("=", 1)
                    kv[k.strip().lower()] = v.strip()
    except OSError:
        pass
    return kv


CFG = read_config()


def cfg(key, default):
    """Default from config.ini, converted to the type of the built-in default."""
    try:
        return type(default)(CFG[key]) if key in CFG else default
    except ValueError:
        return default


def config_params():
    """The algorithm parameters as set in config.ini (what tune.py, the receiver and offline_view use)."""
    return dict(depth_mm=cfg("depth_mm", 27.0), passes=cfg("passes", 3), sigma=cfg("sigma", 2.0),
                depth_comp=cfg("depth_comp", 1.0), ratio_hi=cfg("ratio_hi", 1.6),
                min_area_mm2=cfg("min_area_mm2", 4.0), min_ring=cfg("min_ring", 0.7),
                contour_smooth=cfg("contour_smooth", 2.0))


class Result(object):
    pass


def load(session):
    import pandas as pd
    s = pd.read_csv(os.path.join(session, "scans.csv"))
    d = np.fromfile(os.path.join(session, "frames.bin"), np.uint8)
    return s, d


RING_MM, RING_GAP_MM = 2.5, 0.6      # the ring around a blob: from 0.6 to 2.5 mm outside its edge
TISSUE_RATIO = 1.25                  # a pixel is 'tissue' if it is not darker than tissue level / 1.25


def depth_compensate(g, active, strength, res_mm):
    """Divide by the typical tissue brightness at each depth (75th percentile of the row, smoothed along depth)."""
    if strength <= 0 or not active.any():
        return g
    rows = np.where(active.any(1))[0]
    cols = np.where(active.any(0))[0]
    prof = np.percentile(g[rows[0]:rows[-1] + 1, cols[0]:cols[-1] + 1], 75, axis=1)
    prof = ndi.gaussian_filter1d(prof, max(1.0, 3.0 / res_mm), mode="nearest")
    ref = np.median(prof)
    fac = np.clip((ref / np.maximum(prof, 1.0)) ** strength, 0.5, 3.0)
    out = g.copy()
    out[rows[0]:rows[-1] + 1] *= fac[:, None]
    return out


def segment(img, res_mm, depth_mm=27.0, passes=3, sigma=2.0, depth_comp=1.0, ratio_hi=1.6,
            min_area_mm2=4.0, contour_smooth=2.0, min_ring=0.7):
    h, w = img.shape
    r0 = int(round(depth_mm / res_mm))
    cols = np.where(img.max(0) > 0)[0]
    c0, c1 = (cols.min() + 3, cols.max() - 2) if len(cols) else (0, w)
    active = np.zeros((h, w), bool)
    active[r0:, c0:c1 + 1] = True
    g = img.astype(np.float32)
    g[~active] = np.median(g[active]) if active.any() else 0
    for _ in range(passes):
        g = ndi.gaussian_filter(g, sigma)
    g_gauss = g.copy()
    g = depth_compensate(g, active, depth_comp, res_mm)
    level = float(np.median(g[active])) if active.any() else 1.0
    score = level / np.maximum(g, 1.0)
    thr = active & (score > ratio_hi)                      # prag: dovoljno tamnije od medijana slike
    opened = ndi.binary_opening(thr, iterations=1)
    lab, n = ndi.label(opened)
    area_ok = np.zeros((h, w), bool)
    ring_ok = np.zeros((h, w), bool)
    P = int(RING_MM / res_mm) + 2
    tissue = np.pad(active & (score <= TISSUE_RATIO), P)   # izvan analiziranog područja = nije tkivo
    for i in range(1, n + 1):
        m = lab == i
        if m.sum() * res_mm * res_mm < min_area_mm2:
            continue
        area_ok |= m
        if min_ring > 0:                                   # okruženost tkivom (vlastito pravilo)
            ys, xs = np.where(m)
            sl = (slice(ys.min(), ys.max() + 2 * P + 1), slice(xs.min(), xs.max() + 2 * P + 1))
            dist = ndi.distance_transform_edt(~np.pad(m, P)[sl]) * res_mm
            ring = (dist > RING_GAP_MM) & (dist <= RING_MM)
            if tissue[sl][ring].sum() < min_ring * ring.sum():
                continue
        ring_ok |= m
    final = ndi.gaussian_filter(ring_ok.astype(np.float32), contour_smooth) > 0.5 if contour_smooth > 0 else ring_ok
    lab, n = ndi.label(final)
    blobs = []
    for i in range(1, n + 1):
        m = lab == i
        a = m.sum() * res_mm * res_mm
        blobs.append((a, 2 * np.sqrt(a / np.pi), ndi.center_of_mass(m)))
    R = Result()
    R.mask = (final * 255).astype(np.uint8)
    R.blobs, R.smooth, R.score, R.active, R.g_gauss = blobs, g, score, active, g_gauss
    R.stages = [thr, opened, area_ok, ring_ok, final]
    return R


def image_columns(data, s):
    """First and last column that contain image data (not the black padding), as offline_view.py finds them."""
    idx = np.linspace(0, len(s) - 1, min(20, len(s))).astype(int)
    acc = 0
    for i in idx:
        r = s.iloc[i]
        h, w, off = int(r.height), int(r.width), int(r.offset_bytes)
        acc = acc + np.asarray(data[off:off + h * w]).reshape(h, w).mean(axis=0)
    ok = (acc / len(idx)) > 1.0
    best = cur = start = best_start = 0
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
        raise ValueError("could not find the image area (all columns dark?)")
    return best_start, best_start + best - 1


def unique_dir(path):
    """path, or path_2, path_3, ... if it already exists (nothing is ever overwritten)."""
    if not os.path.exists(path):
        return path
    k = 2
    while os.path.exists("%s_%d" % (path, k)):
        k += 1
    return "%s_%d" % (path, k)


def export_session(session, params, suffix=None, progress=None, command=""):
    """Write the lumen masks of every scan as a new session next to `session` (same format: frames.bin with
    255 = inside a detected lumen, 1 = rest of the image area, 0 = outside the image area (the black padding), so
    offline_view.py still finds the image area; scans.csv, session_info.ini, session.txt and the pose log are
    copied, so offline_view.py / live_view.py open it unchanged).
    progress(done, total) may return False to cancel (the partial folder is then removed). Returns the folder."""
    import pandas as pd
    session = os.path.abspath(os.path.expanduser(session))
    s = pd.read_csv(os.path.join(session, "scans.csv"))
    if (s.pixel_format != 1).any() or (s.size_bytes != s.width * s.height).any():
        raise ValueError("export needs Gray8 frames (pixel_format 1)")
    data = np.memmap(os.path.join(session, "frames.bin"), np.uint8, "r")
    c0, c1 = image_columns(data, s)
    out = unique_dir(session.rstrip("/\\") + (suffix if suffix is not None else cfg("output_suffix", "_OBRADA")))
    os.makedirs(out)
    n, hits = len(s), 0
    try:
        with open(os.path.join(out, "frames.bin"), "wb") as f:
            for i, r in enumerate(s.itertuples()):
                h, w, off = int(r.height), int(r.width), int(r.offset_bytes)
                img = np.asarray(data[off:off + h * w]).reshape(h, w)
                R = segment(img, float(r.res_y_mm_per_px), **params)
                hits += 1 if R.blobs else 0
                frame = np.zeros((h, w), np.uint8)
                frame[:, c0:c1 + 1] = 1                    # inside the image area: 1 (scanned, no lumen) ...
                frame[R.mask > 0] = 255                    # ... and 255 inside a detected lumen
                f.write(frame.tobytes())
                if progress and progress(i + 1, n) is False:
                    raise KeyboardInterrupt
    except BaseException:
        shutil.rmtree(out, ignore_errors=True)
        raise
    # frames.bin has the same size and layout as the original, so scans.csv (offsets) stays valid unchanged
    shutil.copy(os.path.join(session, "scans.csv"), out)
    for name in ["session_info.ini", "session.txt"] + [os.path.basename(p) for p in glob.glob(os.path.join(session, "pose_*.csv"))]:
        if os.path.isfile(os.path.join(session, name)):
            shutil.copy(os.path.join(session, name), out)
    with open(os.path.join(out, "segmentation_params.txt"), "w") as f:
        f.write("Lumen masks made by segment.py on %s\nsource session: %s\nscans: %d, with a detected lumen: %d\n"
                "frames.bin: 255 = inside a detected lumen, 1 = rest of the image area (columns %d..%d), 0 = black padding\n"
                "(same size and layout as the source)\n\n"
                % (datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"), session, n, hits, c0, c1))
        if command:
            f.write("command:\n  %s\n\n" % command)
        f.write("parameters:\n" + "".join("  %s = %s\n" % (k, v) for k, v in params.items()))
    return out


def overlay(img, mask):
    rgb = np.stack([img] * 3, -1).copy()
    edge = mask > 0
    edge &= ~ndi.binary_erosion(edge)
    rgb[edge] = (255, 40, 40)
    return rgb


# ----------------------------------------------------------------------------- worker for frame_receiver

REQ = struct.Struct("<4sqIIf")        # 'FRM1', frame, width, height, res_y (mm/px), then width*height bytes
REP = struct.Struct("<4sqIIf")        # 'MSK1', frame, width, height, ms (-1 = error), then width*height bytes


def _read_exact(f, n):
    """n bytes from a pipe (reads can be short); None at end of input."""
    buf = bytearray()
    while len(buf) < n:
        chunk = f.read(n - len(buf))
        if not chunk:
            return None
        buf += chunk
    return bytes(buf)


def worker():
    import traceback
    try:
        os.nice(10)                                        # the receiver's timing matters more than the preview
    except (AttributeError, OSError):
        pass
    params = config_params()
    segment(np.random.RandomState(0).randint(30, 200, (128, 128)).astype(np.uint8), 0.14, **params)   # warm-up
    inp, out = sys.stdin.buffer, sys.stdout.buffer
    print("READY " + " ".join("%s=%s" % kv for kv in params.items()), file=sys.stderr, flush=True)
    while True:
        head = _read_exact(inp, REQ.size)
        if head is None:
            return
        magic, frame, w, h, res = REQ.unpack(head)
        if magic != b"FRM1" or not (0 < w <= 16384 and 0 < h <= 16384):
            print("ERROR bad request header", file=sys.stderr, flush=True)
            sys.exit(2)
        buf = _read_exact(inp, w * h)
        if buf is None:
            return
        t0 = time.perf_counter()
        try:
            mask = segment(np.frombuffer(buf, np.uint8).reshape(h, w), float(res), **params).mask
            ms = (time.perf_counter() - t0) * 1000.0
        except Exception:
            traceback.print_exc(file=sys.stderr)
            sys.stderr.flush()
            mask, ms = np.zeros((h, w), np.uint8), -1.0
        out.write(REP.pack(b"MSK1", frame, w, h, ms))
        out.write(mask.tobytes())
        out.flush()


# ----------------------------------------------------------------------------- command line

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("session", nargs="?")
    ap.add_argument("--frames", type=int, nargs="*")
    ap.add_argument("--out", default=None)
    P = config_params()
    ap.add_argument("--depth-mm", type=float, default=P["depth_mm"])
    ap.add_argument("--passes", type=int, default=P["passes"])
    ap.add_argument("--sigma", type=float, default=P["sigma"])
    ap.add_argument("--depth-comp", type=float, default=P["depth_comp"])
    ap.add_argument("--ratio-hi", type=float, default=P["ratio_hi"])
    ap.add_argument("--min-area-mm2", type=float, default=P["min_area_mm2"])
    ap.add_argument("--min-ring", type=float, default=P["min_ring"], help="okruženost tkivom, 0 = isključeno")
    ap.add_argument("--contour-smooth", type=float, default=P["contour_smooth"])
    ap.add_argument("--export", action="store_true",
                    help="zapiši maske svih skenova kao novu sesiju pokraj SESIJE (naziv + output_suffix iz config.ini)")
    ap.add_argument("--worker", action="store_true", help="za frame_receiver: slike sa stdin, maske na stdout")
    a = ap.parse_args()
    if a.worker:
        worker()
        return
    if not a.session:
        ap.error("nedostaje SESIJA")
    params = dict(depth_mm=a.depth_mm, passes=a.passes, sigma=a.sigma, depth_comp=a.depth_comp, ratio_hi=a.ratio_hi,
                  min_area_mm2=a.min_area_mm2, min_ring=a.min_ring, contour_smooth=a.contour_smooth)
    if a.export:
        last = [-1]

        def prog(i, n):
            if i * 10 // n != last[0]:
                last[0] = i * 10 // n
                print("  %d / %d skenova (%d %%)" % (i, n, i * 100 // n), flush=True)
        print("maske zapisane u", export_session(a.session, params, progress=prog, command=" ".join(sys.argv)))
        return
    from PIL import Image
    s, d = load(os.path.expanduser(a.session))
    out = a.out or os.path.join(a.session, "segmentation")
    os.makedirs(out, exist_ok=True)
    for i in (a.frames if a.frames else range(len(s))):
        r = s.iloc[i]
        img = d[int(r.offset_bytes):int(r.offset_bytes) + int(r.size_bytes)].reshape(int(r.height), int(r.width))
        R = segment(img, float(r.res_y_mm_per_px), **params)
        Image.fromarray(R.mask).save(os.path.join(out, "mask_%d.png" % i))
        Image.fromarray(overlay(img, R.mask)).save(os.path.join(out, "overlay_%d.png" % i))
        print("slika %d: %d lumen(a): " % (i, len(R.blobs)) +
              "; ".join("d=%.1f mm, redak %.0f, stupac %.0f" % (b[1], b[2][0], b[2][1]) for b in R.blobs))


if __name__ == "__main__":
    main()
