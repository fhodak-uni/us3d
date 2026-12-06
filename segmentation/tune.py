#!/usr/bin/env python3
"""Interaktivni prozor za podešavanje segment.py (standardni koraci iz literature + vlastito pravilo okruženosti tkivom): pomiči klizače i gledaj kako se kontura mijenja na slici.

    python3 tune.py [MAPA_SESIJE] [--frame N]

Paneli (slijeva nadesno, odozgo prema dolje): slika korak po korak (originalna slika, odbačen vodeni sloj, Gaussov filtar,
izravnavanje po dubini, razina tkiva, mjera tamnoće), zatim maska nakon svakog koraka (plavo = zadržano, narančasto =
uklonjeno u tom koraku): prag, otvaranje, najmanja površina, okruženost tkivom, glađenje konture; zatim
rezultat (originalna slika s crvenom konturom) i konačna maska kao crno-bijela slika.
Strelice / klizač slike mijenjaju sliku; F11 = cijeli zaslon; 'Izvezi sesiju (maske)' upisuje maske svih skenova kao novu
sesiju; razmaknica ili gumb Reprodukcija prikazuje sesiju zadanom brzinom (FPS), po želji svaki N-ti sken, u petlji;
klizače je moguće micati i tijekom reprodukcije. 'Kopiraj naredbu' stavlja odgovarajuću naredbu segment.py u međuspremnik.
'Izvezi panele (PNG)' sprema svaki panel trenutne slike kao zasebni PNG (uz pregled prozora).
Treba PyQt5 (ili qtpy) + numpy + scipy. Ako ih ovaj Python nema, program se sam ponovno pokrene s 'python' iz config.ini
(npr. napari okruženje), pa ništa ne treba ručno aktivirati.
"""
import argparse, os, sys, time
import numpy as np
import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)


def read_config(path):
    kv = {}
    try:
        with open(path) as f:
            for ln in f:
                ln = ln.strip()
                if ln and ln[0] not in "#;[" and "=" in ln:
                    k, v = ln.split("=", 1)
                    kv[k.strip().lower()] = v.split(" #")[0].strip()
    except OSError:
        pass
    return kv


def resolve(p, base):
    p = os.path.expanduser(p)
    return p if os.path.isabs(p) else os.path.normpath(os.path.join(base, p))


def ensure_python(cfg):
    """Ponovno pokreni s 'python' iz config.ini ako ovaj nema scipy / Qt (bez ručne aktivacije okruženja)."""
    import importlib.util as u
    have = u.find_spec("scipy") and (u.find_spec("qtpy") or u.find_spec("PyQt5"))
    py = cfg.get("python", "")
    if have or os.environ.get("US3D_REEXEC") or not py:
        return
    py = resolve(py, HERE) if ("/" in py or py.startswith("~")) else py
    if os.path.isfile(py) and os.access(py, os.X_OK):
        print("scipy / Qt nisu pronađeni u ovom Pythonu; ponovno pokrećem s %s" % py, flush=True)
        os.environ["US3D_REEXEC"] = "1"
        os.execv(py, [py] + sys.argv)
    print("scipy / Qt nedostaju, a 'python' u config.ini (%s) ne postoji" % py)


CFG = read_config(os.path.join(HERE, "config.ini"))
if __name__ == "__main__":
    ensure_python(CFG)

from scipy import ndimage as ndi
from segment import overlay, cfg, unique_dir, segment, export_session                # isti algoritam i zadane vrijednosti (config.ini) kao alat za serijsku obradu, receiver i offline_view

try:
    from qtpy import QtCore, QtGui, QtWidgets
except ImportError:
    from PyQt5 import QtCore, QtGui, QtWidgets
Qt = QtCore.Qt

# name, label, min, max, step, default, decimals
PARAMS = [
    ("depth_mm", "Preskoči dubinu (mm)", 0, 60, 0.5, 27.0, 1, "Priprema (paneli 2-4)"),
    ("passes", "Broj prolaza glađenja", 0, 8, 1, 3, 0, None),
    ("sigma", "Sigma po prolazu (px)", 0.5, 8, 0.1, 2.0, 1, None),
    ("depth_comp", "Izravnavanje po dubini", 0, 1, 0.05, 1.0, 2, None),
    ("ratio_hi", "Prag (omjer tamnoće)", 1.05, 4.0, 0.05, 1.6, 2, "Prag (panel 6)"),
    (None, None, 0, 0, 0, 0, 0, "Otvaranje (bez postavki)"),
    ("min_area_mm2", "Najmanja površina (mm²)", 0, 60, 0.5, 4.0, 1, "Najmanja površina"),
    ("min_ring", "Najmanji udio tkiva", 0, 1, 0.05, 0.7, 2, "Okruženost tkivom (vlastito pravilo)"),
    ("contour_smooth", "Glađenje konture (px)", 0, 10, 0.5, 2.0, 1, "Glađenje konture"),
]
TIPS = {
    "depth_mm": "Sve iznad ove dubine (vodeni sloj) se preskače.",
    "passes": "Broj prolaza Gaussovog filtra prije detekcije.",
    "sigma": "Širina svakog prolaza Gaussovog filtra u pikselima.",
    "depth_comp": "0 = isključeno, 1 = potpuno: dijeli s tipičnom svjetlinom na svakoj dubini.",
    "ratio_hi": "Prag: pikseli koji su barem toliko puta tamniji od medijana slike pripadaju lumenu.",
    "min_area_mm2": "Područja manja od ovoga se uklanjaju.",
    "min_ring": "Najmanji udio okoline (prsten 0,6-2,5 mm) koji mora biti svijetlo tkivo. 0 = isključeno.",
    "contour_smooth": "Glađenje konačne konture u pikselima. 0 = isključeno.",
}


# the defaults come from config.ini (keys = parameter names), the numbers above are only the fallback
PARAMS = [(n, l, lo, hi, st, (cfg(n, d) if n else d), dec, g) for (n, l, lo, hi, st, d, dec, g) in PARAMS]


def thick_overlay(img, mask, width):
    """Originalna slika s crvenom konturom maske; width = debljina konture u pikselima slike (1, 3, 5, ...)."""
    rgb = np.stack([img] * 3, -1).copy()
    m = mask > 0
    edge = m & ~ndi.binary_erosion(m)
    n = max(0, (int(width) - 1) // 2)
    if n:
        edge = ndi.binary_dilation(edge, iterations=n)
    rgb[edge] = (255, 40, 40)
    return rgb


def image_area(img):
    """(prvi, zadnji + 1) stupac područja slike: najdulji niz stupaca koji nisu crni. Crna podloga i tamni rubni
    stupci se odrežu, pa prikazani i izvezeni paneli sadrže samo sliku."""
    ok = img.mean(axis=0) > 1.0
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
    return (best_start, best_start + best) if best >= 20 else (0, img.shape[1])


def qimage(rgb):
    rgb = np.ascontiguousarray(rgb, np.uint8)
    h, w = rgb.shape[:2]
    return QtGui.QImage(rgb.data, w, h, 3 * w, QtGui.QImage.Format_RGB888).copy()


class Tuner(QtWidgets.QWidget):
    def __init__(self, session, frame):
        super().__init__()
        self.setWindowTitle("Podešavanje segmentacije lumena - " + os.path.basename(os.path.normpath(session)))
        self.scans = pd.read_csv(os.path.join(session, "scans.csv"))
        self.data = np.memmap(os.path.join(session, "frames.bin"), np.uint8, "r")
        self.widgets = {}
        self.timer = QtCore.QTimer(singleShot=True, interval=40)
        self.timer.timeout.connect(self.update_view)

        titles = ["Početna slika",
                  "Odbacivanje površinskog sloja",
                  "Gaussov filtar",
                  "Izravnavanje po dubini",
                  "Mjera tamnoće",
                  "Prag",
                  "Morfološko otvaranje",
                  "Najmanja površina",
                  "Uvjet okruženosti tkivom",
                  "Glađenje konture",
                  "Rezultat: original + kontura",
                  "Maska"]
        self.titles = titles
        self.keys = ["01_originalna_slika", "02_odbacen_vodeni_sloj", "03_gaussov_filtar", "04_izravnavanje_po_dubini",
                     "05_mjera_tamnoce", "06_prag", "07_otvaranje", "08_najmanja_povrsina", "09_okruzenost_tkivom", "10_glatka_kontura", "11_rezultat", "12_maska"]
        self.tiles = []
        self.panels = []
        images = QtWidgets.QGridLayout()
        images.setSpacing(6)
        images.setContentsMargins(0, 0, 0, 0)
        for k, ttl in enumerate(titles):
            col = QtWidgets.QVBoxLayout()
            col.setSpacing(2)
            cap = QtWidgets.QLabel(ttl)
            cap.setAlignment(Qt.AlignCenter)
            cap.setWordWrap(True)
            cap.setFixedHeight(34)
            lab = QtWidgets.QLabel()
            lab.setAlignment(Qt.AlignCenter)
            lab.setMinimumSize(100, 150)
            lab.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Ignored)   # the picture must not size the label
            col.addWidget(cap)
            col.addWidget(lab, 1)
            images.addLayout(col, k // 4, k % 4)
            self.panels.append(lab)
        for c_ in range(4):
            images.setColumnStretch(c_, 1)
        for r_ in range(3):
            images.setRowStretch(r_, 1)
        self.images_widget = QtWidgets.QWidget()
        self.images_widget.setLayout(images)

        side = QtWidgets.QVBoxLayout()
        self.frame_spin = QtWidgets.QSpinBox(maximum=len(self.scans) - 1, value=min(frame, len(self.scans) - 1))
        self.frame_slider = QtWidgets.QSlider(Qt.Horizontal, maximum=len(self.scans) - 1, value=self.frame_spin.value())
        self.frame_spin.valueChanged.connect(self.frame_slider.setValue)
        self.frame_slider.valueChanged.connect(self.frame_spin.setValue)
        self.frame_slider.valueChanged.connect(self.schedule)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(QtWidgets.QLabel("Slika"))
        row.addWidget(self.frame_slider, 1)
        row.addWidget(self.frame_spin)
        side.addLayout(row)

        self.play_btn = QtWidgets.QPushButton("Reprodukcija")
        self.play_btn.setFocusPolicy(Qt.NoFocus)
        self.play_btn.clicked.connect(self.toggle_play)
        self.fps = QtWidgets.QSpinBox(minimum=1, maximum=500, value=16)
        self.fps.setSuffix(" FPS")
        self.fps.setToolTip("Broj prikazanih skenova u sekundi; sonda daje ~16 slika/s (16 = stvarno vrijeme)")
        self.step = QtWidgets.QSpinBox(minimum=1, maximum=1000, value=1)
        self.step.setPrefix("svaki ")
        self.step.setToolTip("Reprodukcija prikazuje svaki N-ti sken (sonda daje ~16 slika/s, pa je 16 FPS stvarno vrijeme)")
        self.loop = QtWidgets.QCheckBox("Petlja")
        self.loop.setChecked(True)
        pr = QtWidgets.QHBoxLayout()
        for w_ in (self.play_btn, self.fps, self.step, self.loop):
            pr.addWidget(w_)
        side.addLayout(pr)
        self.play_timer = QtCore.QTimer(interval=5)             # clock ticks; position is computed from real time
        self.play_timer.timeout.connect(self.advance)
        self.playing = False
        self.pos = 0.0
        self.last_tick = 0.0
        self.shown = []                                       # timestamps of drawn frames (achieved rate)

        grid = QtWidgets.QGridLayout()
        grid.setVerticalSpacing(2)
        grid.setColumnStretch(1, 1)
        row_i = 0
        for name, label, lo, hi, step, default, dec, group in PARAMS:
            if group:
                gl = QtWidgets.QLabel(group)
                gl.setStyleSheet("font-weight: bold; margin-top: 6px;")
                grid.addWidget(gl, row_i, 0, 1, 3)
                row_i += 1
            if name is None:
                continue
            nm = QtWidgets.QLabel(label)
            nm.setToolTip(TIPS.get(name, ""))
            sl = QtWidgets.QSlider(Qt.Horizontal)
            sc = 10 ** dec
            sl.setRange(int(round(lo * sc)), int(round(hi * sc)))
            sl.setSingleStep(max(1, int(round(step * sc))))
            sl.setValue(int(round(default * sc)))
            sl.setToolTip(TIPS.get(name, ""))
            val = QtWidgets.QLabel()
            val.setMinimumWidth(40)
            val.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            grid.addWidget(nm, row_i, 0)
            grid.addWidget(sl, row_i, 1)
            grid.addWidget(val, row_i, 2)
            row_i += 1
            self.widgets[name] = (sl, val, sc, dec)
            sl.valueChanged.connect(self.schedule)
        side.addLayout(grid)

        legend = QtWidgets.QLabel("Paneli prikazuju pripremljenu sliku. Plavo = zadržano, narančasto = uklonjeno u tom koraku.")
        legend.setWordWrap(True)
        side.addWidget(legend)
        self.info = QtWidgets.QLabel()
        self.info.setWordWrap(True)
        self.info.setMinimumHeight(70)
        self.info.setAlignment(Qt.AlignTop)
        side.addWidget(self.info)
        self.contour_w = QtWidgets.QSpinBox(minimum=1, maximum=9, value=3)
        self.contour_w.setPrefix("debljina crvene konture ")
        self.contour_w.setSuffix(" px")
        self.contour_w.setToolTip("Debljina crvene konture na panelu Rezultat (1, 3, 5, ... px; vrijedi i za izvoz panela)")
        self.contour_w.valueChanged.connect(self.schedule)
        side.addWidget(self.contour_w)
        reset = QtWidgets.QPushButton("Vrati na config.ini")
        reset.clicked.connect(self.reset)
        copy = QtWidgets.QPushButton("Kopiraj naredbu")
        copy.clicked.connect(self.copy_command)
        b = QtWidgets.QHBoxLayout()
        b.addWidget(reset)
        b.addWidget(copy)
        side.addLayout(b)
        export = QtWidgets.QPushButton("Izvezi sesiju (maske)")
        export.setToolTip("Primijeni trenutne postavke na SVE skenove i zapiši ih kao novu sesiju pokraj ove "
                          "(255 = lumen, 1 = ostatak slike, 0 = crna podloga), spremno za offline_view.py")
        export.clicked.connect(self.export_masks)
        side.addWidget(export)
        ep = QtWidgets.QPushButton("Izvezi panele (PNG)")
        ep.setToolTip("Spremi svaki panel trenutne slike kao zasebni PNG (puna razlučivost x faktor) u novu mapu "
                      "paneli_slika_NNNN unutar sesije, uz pregled.png (prozor kakav je) i parametri.txt")
        ep.clicked.connect(self.export_panels)
        self.export_scale = QtWidgets.QSpinBox(minimum=1, maximum=8, value=2)
        self.export_scale.setPrefix("x")
        self.export_scale.setToolTip("Povećanje izvezenih panela (glatko)")
        er = QtWidgets.QHBoxLayout()
        er.addWidget(ep, 1)
        er.addWidget(self.export_scale)
        side.addLayout(er)
        side.addStretch(1)
        self.session = session

        panel = QtWidgets.QWidget()
        panel.setLayout(side)
        scroll = QtWidgets.QScrollArea()                       # the sliders scroll, so the window can be any height
        scroll.setWidget(panel)
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        scroll.setFixedWidth(400)
        scroll.setFrameShape(QtWidgets.QFrame.NoFrame)
        top = QtWidgets.QHBoxLayout(self)
        top.addWidget(self.images_widget, 1)
        top.addWidget(scroll)
        scr = QtWidgets.QApplication.primaryScreen().availableGeometry()
        self.resize(min(1500, int(scr.width() * 0.95)), min(900, int(scr.height() * 0.9)))
        self.update_view()

    # -- helpers
    def value(self, name):
        sl, _, sc, dec = self.widgets[name]
        v = sl.value() / sc
        return int(round(v)) if dec == 0 else v

    def args(self):
        return dict(depth_mm=self.value("depth_mm"), passes=self.value("passes"), sigma=self.value("sigma"),
                    depth_comp=self.value("depth_comp"), ratio_hi=self.value("ratio_hi"),
                    min_area_mm2=self.value("min_area_mm2"), min_ring=self.value("min_ring"),
                    contour_smooth=self.value("contour_smooth"))

    def command(self):
        a = self.args()
        return ("python3 segment.py %s --depth-mm %g --passes %d --sigma %g --depth-comp %g "
                "--ratio-hi %g --min-area-mm2 %g --min-ring %g --contour-smooth %g"
                % (self.session, a["depth_mm"], a["passes"], a["sigma"], a["depth_comp"],
                   a["ratio_hi"], a["min_area_mm2"], a["min_ring"], a["contour_smooth"]))

    def copy_command(self):
        QtWidgets.QApplication.clipboard().setText(self.command())
        self.info.setText("Kopirano:\n" + self.command())

    def export_masks(self):
        if self.playing:
            self.toggle_play()
        n = len(self.scans)
        dlg = QtWidgets.QProgressDialog("Upisujem maske %d skenova ..." % n, "Odustani", 0, n, self)
        dlg.setWindowTitle("Izvoz sesije")
        dlg.setWindowModality(Qt.WindowModal)
        dlg.setMinimumDuration(0)

        def progress(i, total):
            dlg.setValue(i)
            QtWidgets.QApplication.processEvents()
            return not dlg.wasCanceled()
        try:
            out = export_session(self.session, self.args(), progress=progress, command=self.command())
        except KeyboardInterrupt:
            self.info.setText("Izvoz je otkazan; ništa nije zapisano.")
            return
        except Exception as e:                                  # e.g. RGB frames, disk full
            dlg.close()
            QtWidgets.QMessageBox.warning(self, "Izvoz nije uspio", str(e))
            return
        dlg.close()
        cmd = "python3 offline_view.py " + out
        QtWidgets.QApplication.clipboard().setText(cmd)
        self.info.setText("Maske zapisane u\n%s\n\nNaredba kopirana:\n%s" % (out, cmd))
        QtWidgets.QMessageBox.information(self, "Izvoz završen",
                                          "Maske %d skenova zapisane u\n%s\n\nPogledaj ih naredbom (kopirana u međuspremnik):\n%s"
                                          % (n, out, cmd))

    def overview(self, k):
        """Pregled svih panela u 4 stupca na prozirnoj pozadini, nazivi crnom bojom."""
        imgs = [qimage(rgb) for _, rgb in self.tiles]
        w, h = imgs[0].width() * k, imgs[0].height() * k
        gap = 10 * k
        fpx = max(12, int(w / 13))
        cap = int(fpx * 2.6)
        ncol = 4
        nrow = -(-len(imgs) // ncol)
        canvas = QtGui.QImage(ncol * w + (ncol - 1) * gap, nrow * (cap + h) + (nrow - 1) * gap, QtGui.QImage.Format_ARGB32)
        canvas.fill(Qt.transparent)
        p = QtGui.QPainter(canvas)
        p.setRenderHint(QtGui.QPainter.SmoothPixmapTransform)
        p.setRenderHint(QtGui.QPainter.TextAntialiasing)
        font = p.font()
        font.setPixelSize(fpx)
        p.setFont(font)
        p.setPen(QtGui.QColor(0, 0, 0))
        for i, (img, ttl) in enumerate(zip(imgs, self.titles)):
            x, y = (i % ncol) * (w + gap), (i // ncol) * (cap + h + gap)
            p.drawText(QtCore.QRectF(x, y, w, cap), int(Qt.AlignHCenter | Qt.AlignVCenter | Qt.TextWordWrap), ttl)
            p.drawImage(QtCore.QRect(x, y + cap, w, h), img)
        p.end()
        return canvas

    def export_panels(self):
        """Svaki panel trenutne slike kao zasebni PNG (sama slika, ne ona prilagođena zaslonu)."""
        if self.playing:
            self.toggle_play()
        if not self.tiles:
            return
        frame = self.frame_spin.value()
        out = unique_dir(os.path.join(self.session, "paneli_slika_%04d" % frame))
        os.makedirs(out)
        k = self.export_scale.value()
        for key, rgb in self.tiles:
            img = qimage(rgb)
            if k > 1:
                img = img.scaled(img.width() * k, img.height() * k, Qt.IgnoreAspectRatio, Qt.SmoothTransformation)
            img.save(os.path.join(out, key + ".png"))
        self.overview(k).save(os.path.join(out, "pregled.png"))
        with open(os.path.join(out, "parametri.txt"), "w") as f:
            f.write("sesija: %s\nslika: %d\npovećanje izvoza: x%d\n\n%s\n" % (self.session, frame, k, self.command()))
        QtWidgets.QApplication.clipboard().setText(out)
        self.info.setText("%d panela zapisano u\n%s\n(putanja kopirana)" % (len(self.tiles), out))

    def reset(self):
        for name, _, _, _, _, default, dec, _g in PARAMS:
            if name is None:
                continue
            sl, _, sc, _ = self.widgets[name]
            sl.setValue(int(round(default * sc)))

    def schedule(self, *_):
        self.timer.start()

    def toggle_play(self):
        self.playing = not self.playing
        self.play_btn.setText("Pause" if self.playing else "Play")
        self.timer.setInterval(0 if self.playing else 40)       # no extra delay while playing
        if self.playing:
            if self.frame_spin.value() >= self.frame_spin.maximum():
                self.frame_spin.setValue(0)
            self.pos = float(self.frame_spin.value())
            self.last_tick = time.perf_counter()
            self.shown = []
            self.play_timer.start()
        else:
            self.play_timer.stop()

    def advance(self):
        """Playback clock: moves FPS x step scans per second. If drawing is slower than that, frames are skipped,
        so the speed stays what the FPS box says."""
        now = time.perf_counter()
        self.pos += (now - self.last_tick) * self.fps.value() * self.step.value()
        self.last_tick = now
        last = self.frame_spin.maximum()
        if self.pos > last:
            if self.loop.isChecked():
                self.pos = self.pos % (last + 1)
            else:
                self.pos = float(last)
                self.frame_spin.setValue(last)
                self.toggle_play()
                return
        if int(self.pos) != self.frame_spin.value():
            self.frame_spin.setValue(int(self.pos))

    def keyPressEvent(self, ev):
        if ev.key() == Qt.Key_Space:
            self.toggle_play()
            return
        if ev.key() == Qt.Key_F11:                             # full screen on / off
            self.showNormal() if self.isFullScreen() else self.showFullScreen()
            return
        if ev.key() == Qt.Key_Escape and self.isFullScreen():
            self.showNormal()
            return
        if ev.key() in (Qt.Key_Right, Qt.Key_Down):
            self.frame_spin.setValue(self.frame_spin.value() + 1)
        elif ev.key() in (Qt.Key_Left, Qt.Key_Up):
            self.frame_spin.setValue(self.frame_spin.value() - 1)
        else:
            super().keyPressEvent(ev)

    def show_image(self, label, rgb, cols):
        img = qimage(rgb[:, cols[0]:cols[1]])
        pm = QtGui.QPixmap.fromImage(img).scaled(label.width(), label.height(), Qt.KeepAspectRatio, Qt.SmoothTransformation)
        label.setPixmap(pm)

    def resizeEvent(self, ev):
        super().resizeEvent(ev)
        self.schedule()

    # -- main update
    def update_view(self):
        for name, (sl, val, sc, dec) in self.widgets.items():
            v = sl.value() / sc
            val.setText(("%d" if dec == 0 else "%." + str(dec) + "f") % v)
        r = self.scans.iloc[self.frame_spin.value()]
        h, w = int(r.height), int(r.width)
        img = np.asarray(self.data[int(r.offset_bytes):int(r.offset_bytes) + int(r.size_bytes)]).reshape(h, w)
        res = float(r.res_y_mm_per_px)
        a = self.args()
        t0 = time.perf_counter()
        R = segment(img, res, **a)
        ms = (time.perf_counter() - t0) * 1000
        c = image_area(img)                                     # displayed / exported columns: the image only
        shown = np.where(R.active, R.smooth, 0)                   # izglađena slika; odbačeno područje crno (kao na panelima 2-5)
        base = np.stack([np.clip(shown, 0, 255).astype(np.uint8)] * 3, -1)

        def gray(x):
            return np.stack([np.clip(x, 0, 255).astype(np.uint8)] * 3, -1)
        act = R.active
        score_img = (R.score - 0.5) / 2.5 * 255                         # score 0.5 .. 3.0 -> 0 .. 255
        tiles = [gray(img), gray(np.where(act, img, 0)), gray(np.where(act, R.g_gauss, 0)),
                 gray(np.where(act, R.smooth, 0)), gray(np.where(act, score_img, 0))]
        # R.stages = prag, otvaranje, najmanja površina, okruženost tkivom, izglađena kontura.
        # Prikazano: (korak, prethodni korak; narančasto = uklonjeno u tom koraku).
        for st_i, pv in [(0, None), (1, 0), (2, 1), (3, 2), (4, 3)]:
            st = R.stages[st_i]
            rgb = (0.6 * base).astype(np.uint8)
            if pv is not None:
                gone = R.stages[pv] & ~st
                rgb[gone] = (0.4 * base[gone] + 0.6 * np.array([255, 150, 30])).astype(np.uint8)
            rgb[st] = (0.4 * base[st] + 0.6 * np.array([60, 120, 255])).astype(np.uint8)
            tiles.append(rgb)
        tiles.append(thick_overlay(img, R.mask, self.contour_w.value()))   # rezultat: crvena kontura na originalu
        tiles.append(gray(R.mask))                                       # maska kako se izvozi: bijelo = lumen
        # širina područja s panelima prilagođena omjeru slike, da paneli budu blizu jedan drugome
        asp = (c[1] - c[0]) / float(h)
        ph = (self.images_widget.height() - 3 * 36 - 2 * 6) / 3.0
        self.images_widget.setMaximumWidth(max(300, int(4 * ph * asp + 3 * 6 + 2)))
        self.tiles = []
        for lab, key, rgb in zip(self.panels, self.keys, tiles):
            self.tiles.append((key, np.ascontiguousarray(rgb[:, c[0]:c[1]])))
            self.show_image(lab, rgb, c)
        txt = "Lumena: %d" % len(R.blobs)
        txt += "".join("\n  d = %.1f mm (površina %.1f mm²) u retku %d, stupcu %d" % (b[1], b[0], b[2][0], b[2][1]) for b in R.blobs)
        txt += "\nobrada %.0f ms/sliku" % ms
        if self.playing:
            now = time.perf_counter()
            self.shown = [s for s in self.shown if now - s < 1.0] + [now]
            txt += "; prikaz %d slika/s" % len(self.shown)
            if ms > 1000.0 / self.fps.value():
                txt += " (slike se preskaču da brzina ostane ista)"
        self.info.setText(txt)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("session", nargs="?", help="mapa sesije (zadano: najnovija u sessions_dir iz config.ini)")
    ap.add_argument("--frame", type=int, default=0)
    a = ap.parse_args()
    session = a.session
    if not session:
        root = resolve(CFG.get("sessions_dir", "../data/sessions"), HERE)
        found = [os.path.join(root, d) for d in sorted(os.listdir(root))
                 if os.path.isfile(os.path.join(root, d, "frames.bin"))] if os.path.isdir(root) else []
        if not found:
            sys.exit("nije zadana sesija i nijedna nije pronađena u " + root)
        session = found[-1]
        print("sesija:", session)
    app = QtWidgets.QApplication(sys.argv)
    win = Tuner(os.path.expanduser(session), a.frame)
    win.show()
    sys.exit(app.exec_() if hasattr(app, "exec_") else app.exec())


if __name__ == "__main__":
    main()
