// receiverwindow.cpp

#include "receiverwindow.h"
#include "frame_protocol.h"
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QWidget>
#include <QPixmap>
#include <QDateTime>
#include <QDir>
#include <QSettings>
#include <QStorageInfo>
#include <QFileInfo>
#include <QFile>
#include <QFont>
#include <QProcess>
#include <QRegularExpression>
#include <QCheckBox>
#include <QLineEdit>
#include <QToolButton>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <chrono>
#include <vector>

// Orientation correction for the image as delivered by the SDK: rotate 180
// degrees (flips both depth and left/right). Applied once, in the row-copy loop
// of tryParseBuffer(), so the display, the screenshots, the overlays and the
// scanReady() image all share the same orientation. Set to false to
// show the image exactly as received.
static constexpr bool kRotate180 = true;

// Overlay appearance.
static constexpr uchar kCrossR = 255, kCrossG = 0,   kCrossB = 0;   // crosshair, circle, X ring: pure red
static constexpr uchar kCalR   = 255, kCalG   = 100, kCalB   = 100; // calibration ticks: lighter red
static constexpr uchar kAxisZR = 40,  kAxisZG = 120, kAxisZB = 255; // Z axis: blue
static constexpr uchar kAxisYR = 0,   kAxisYG = 255, kAxisYB = 0;   // Y axis: green
static constexpr int    kTickLenPx  = 50;  // length of each calibration tick
static constexpr double kTickStepMm = 5.0; // spacing of the calibration ticks
static constexpr double kCircleRadiusPx = 3.0;    // circle diameter 6 px
static constexpr double kRingOuterRadiusPx = 8.0; // X ring: outer diameter 16 px ...
static constexpr double kRingThicknessPx = 2.0;   // ... and 2 px thick
static constexpr int    kAxisLenPx = 100;  // origin -> arrow tip
static constexpr int    kArrowHeadLenPx = 14;
static constexpr double kArrowHeadHalfWidthPx = 7.0;

// Timing statistics.
static constexpr size_t kDeltaHistory = 1000; // TCP/IP delay statistics cover the last N measurements
static constexpr size_t kFpsWindow = 10;      // dynamic fps = last N scan arrivals
static constexpr int kPanelWidthPx = 420;      // fixed width of the right-hand panels: the numbers must not move the layout

// Same elapsed-time verbose logging style used on the Windows sender side,
// so logs from both machines read consistently if you're tailing both.
static auto g_t0 = std::chrono::steady_clock::now();
static double elapsed_ms() {
    return std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - g_t0).count();
}
// LOG: diagnostics, only with --verbose (or verbose = 1 in config.ini).
// LOGI: always: start/stop of recordings, connections, errors.
static bool g_verbose = false;
#define LOGI(fmt, ...) do { \
    fprintf(stderr, "[%9.2f ms] " fmt "\n", elapsed_ms(), ##__VA_ARGS__); \
    fflush(stderr); \
} while (0)
#define LOG(fmt, ...) do { if (g_verbose) LOGI(fmt, ##__VA_ARGS__); } while (0)

void ReceiverWindow::setVerbose(bool on) { g_verbose = on; }

// Sets one pixel of an RGB888 image, ignoring coordinates outside the image.
static void setPixel(QImage& img, int x, int y, uchar r, uchar g, uchar b) {
    if (x < 0 || y < 0 || x >= img.width() || y >= img.height()) return;
    uchar* p = img.scanLine(y) + x * 3;
    p[0] = r;
    p[1] = g;
    p[2] = b;
}

// Fills the inclusive rectangle [x0..x1] x [y0..y1] of an RGB888 image with
// one color, clipped to the image.
static void fillRect(QImage& img, int x0, int y0, int x1, int y1,
                     uchar r, uchar g, uchar b) {
    x0 = std::max(x0, 0);
    y0 = std::max(y0, 0);
    x1 = std::min(x1, img.width() - 1);
    y1 = std::min(y1, img.height() - 1);
    for (int y = y0; y <= y1; ++y) {
        uchar* row = img.scanLine(y);
        for (int x = x0; x <= x1; ++x) {
            row[x * 3 + 0] = r;
            row[x * 3 + 1] = g;
            row[x * 3 + 2] = b;
        }
    }
}

// Host-side stamp: both clocks are read back-to-back so they refer to the
// same instant to within about a microsecond. The steady clock is for
// intervals and for matching with the robot poses; the wall clock only for
// logs (host UTC of the last arrival, session folder names).
ReceiverWindow::Stamp ReceiverWindow::nowStamp() {
    Stamp s;
    s.steadyNs = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    s.utcUs = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    return s;
}

bool ReceiverWindow::validRes(double mmPerPx) {
    return std::isfinite(mmPerPx) && mmPerPx > 0.0;
}

ReceiverWindow::ReceiverWindow(const ReceiverConfig& cfg, QWidget* parent)
    : QMainWindow(parent), m_cfg(cfg)
{
    const quint16 port = cfg.port;
    LOG("ReceiverWindow starting, requested port=%u", (unsigned)port);

    auto* central = new QWidget(this);
    auto* rootLayout = new QHBoxLayout(central);
    auto* layout = new QVBoxLayout(); // left column: image, buttons, readouts
    rootLayout->addLayout(layout);

    m_imageLabel = new QLabel("Waiting for connection...", central);
    m_imageLabel->setObjectName("imageLabel");
    m_imageLabel->setAlignment(Qt::AlignCenter);
    m_imageLabel->setMinimumSize(512, 512);
    m_imageLabel->setStyleSheet("background-color: black; color: white;");

    // Row 1: acquisition control.
    auto* buttonRow = new QWidget(central);
    auto* buttonLayout = new QHBoxLayout(buttonRow);
    buttonLayout->setContentsMargins(0, 0, 0, 0);
    m_runButton = new QPushButton("Run", buttonRow);
    m_freezeButton = new QPushButton("Freeze", buttonRow);
    m_stopButton = new QPushButton("Stop", buttonRow);
    m_screenshotButton = new QPushButton("Screenshot", buttonRow);
    m_quitButton = new QPushButton("Quit", buttonRow);
    m_quitButton->setStyleSheet("color: darkred;");
    buttonLayout->addWidget(m_runButton);
    buttonLayout->addWidget(m_freezeButton);
    buttonLayout->addWidget(m_stopButton);
    buttonLayout->addWidget(m_screenshotButton);
    m_segCheck = new QCheckBox("Segmentation", buttonRow);
    m_segCheck->setToolTip("Shows the segmented image (white = lumen) next to the live image.\n"
                           "Runs segmentation/segment.py as a helper process with the parameters of segmentation/config.ini\n"
                           "(read when you tick this; tick it again after editing the file). Scans it has no time for are skipped.\n"
                           "With 'Build .nrrd' the mask volume volume_mask.nrrd is built too.\n"
                           "Can be changed before Record; greyed while recording.");
    buttonLayout->addWidget(m_segCheck);
    buttonLayout->addWidget(m_quitButton);

    // Row 2: recording.
    auto* recordRow = new QWidget(central);
    auto* recordLayout = new QHBoxLayout(recordRow);
    recordLayout->setContentsMargins(0, 0, 0, 0);
    m_recordButton = new QPushButton("Record", recordRow);
    m_recordButton->setCheckable(true);
    m_recordButton->setToolTip("Starts a recording into a new session folder <data_dir>/<UTC time>[_label]/.\n"
                               "Tick what to record first: 'Robot pose' (franka_logger, poses at 1 kHz) and/or\n"
                               "'Ultrasound frames' (every received scan: pixels + timing).");
    m_robotCheck = new QCheckBox("Robot pose", recordRow);
    m_robotCheck->setToolTip("Record the robot poses (starts franka_logger; needs the robot on FCI).");
    m_framesCheck = new QCheckBox("Ultrasound frames", recordRow);
    m_framesCheck->setToolTip("Record the ultrasound scans (frames.bin + scans.csv).");
    m_nrrdCheck = new QCheckBox("Build .nrrd", recordRow);
    m_nrrdCheck->setToolTip("When the recording stops, build volume.nrrd (3D reconstruction, for other 3D programs) in\n"
                            "<session>/reconstruction/ in the background (offline_view.py). With 'Segmentation' ticked also\n"
                            "volume_mask.nrrd (1 = lumen). Needs both 'Ultrasound frames' and 'Robot pose' ticked.\n"
                            "Record is blocked until the build is finished; progress and errors: nrrd_build.log in the session.");
    m_labelEdit = new QLineEdit(recordRow);
    m_labelEdit->setPlaceholderText("label (optional)");
    m_labelEdit->setMaxLength(40);
    m_labelEdit->setFixedWidth(150);
    m_labelEdit->setToolTip("Appended to the session folder name, e.g. 20261113_101500_phantom1");
    m_view3dButton = new QPushButton("3D view", recordRow);
    m_view3dButton->setToolTip("Opens live_view.py (napari) for the running recording.\n"
                               "Needs both 'Robot pose' and 'Ultrasound frames' ticked.");
    recordLayout->addWidget(m_recordButton);
    recordLayout->addWidget(m_robotCheck);
    recordLayout->addWidget(m_framesCheck);
    recordLayout->addWidget(m_nrrdCheck);
    recordLayout->addWidget(m_labelEdit);
    recordLayout->addStretch(1);
    recordLayout->addWidget(m_view3dButton);

    // Row 3: calibration tools (overlays are toggles), hidden until opened.
    m_calibToggle = new QToolButton(central);
    m_calibToggle->setCheckable(true);
    m_calibToggle->setAutoRaise(true);
    m_calibToggle->setToolButtonStyle(Qt::ToolButtonTextOnly);
    m_calibBox = new QWidget(central);
    auto* calibLayout = new QVBoxLayout(m_calibBox);
    calibLayout->setContentsMargins(0, 0, 0, 0);
    auto* viewRow = new QWidget(m_calibBox);
    auto* viewLayout = new QHBoxLayout(viewRow);
    viewLayout->setContentsMargins(0, 0, 0, 0);
    m_crosshairButton = new QPushButton("Kalibracijski križ", viewRow);
    m_crosshairButton->setCheckable(true);
    m_zCalButton = new QPushButton("Z Kalibracija", viewRow);
    m_zCalButton->setCheckable(true);
    m_yCalButton = new QPushButton("Y Kalibracija", viewRow);
    m_yCalButton->setCheckable(true);
    m_circleButton = new QPushButton("Krug", viewRow);
    m_circleButton->setCheckable(true);
    m_axesButton = new QPushButton("Koordinatne osi", viewRow);
    m_axesButton->setCheckable(true);
    viewLayout->addWidget(m_crosshairButton);
    viewLayout->addWidget(m_zCalButton);
    viewLayout->addWidget(m_yCalButton);
    viewLayout->addWidget(m_circleButton);
    viewLayout->addWidget(m_axesButton);

    // Crosshair (TCP) position. The scale (mm/px) always comes from the SDK.
    auto* settingsRow = new QWidget(m_calibBox);
    auto* settingsLayout = new QHBoxLayout(settingsRow);
    settingsLayout->setContentsMargins(0, 0, 0, 0);
    m_posSpin = new QDoubleSpinBox(settingsRow);
    m_posSpin->setObjectName("posSpin");
    m_posSpin->setRange(0.0, 500.0);
    m_posSpin->setDecimals(2);
    m_posSpin->setSingleStep(0.5);
    m_posSpin->setSuffix(" mm");
    m_posSpin->setToolTip("Depth of the crosshair's horizontal line (the TCP), measured from the top "
                          "of the image. Also the origin of the calibration ticks, circle and axes.");
    settingsLayout->addWidget(new QLabel("Crosshair at:", settingsRow));
    settingsLayout->addWidget(m_posSpin);
    settingsLayout->addStretch(1);

    // Restore the last used position (before connecting the signals below, so
    // loading does not trigger the change handler).
    QSettings settings("frame_receiver", "frame_receiver");
    m_posSpin->setValue(settings.value("crosshair_pos_mm", 10.0).toDouble());
    calibLayout->addWidget(viewRow);
    calibLayout->addWidget(settingsRow);

    m_infoLabel = new QLabel(central);
    m_infoLabel->setObjectName("infoLabel");
    m_infoLabel->setWordWrap(true);
    m_infoLabel->setTextInteractionFlags(Qt::TextSelectableByMouse);
    m_infoLabel->setFixedWidth(kPanelWidthPx);

    m_statusLabel = new QLabel(QString("Listening on port %1").arg(port), central);
    m_statusLabel->setWordWrap(true);            // a long message must not widen the window
    m_statusLabel->setMinimumWidth(100);
    m_statusLabel->setTextInteractionFlags(Qt::TextSelectableByMouse);

    m_maskLabel = new QLabel(central);
    m_maskLabel->setAlignment(Qt::AlignCenter);
    m_maskLabel->setMinimumSize(512, 512);
    m_maskLabel->setStyleSheet("background-color: black; color: white;");
    m_maskInfo = new QLabel(central);
    m_maskInfo->setWordWrap(true);
    m_maskInfo->setMinimumWidth(100);
    m_maskPanel = new QWidget(central);
    auto* maskLayout = new QVBoxLayout(m_maskPanel);
    maskLayout->setContentsMargins(0, 0, 0, 0);
    maskLayout->addWidget(m_maskLabel, 1);
    maskLayout->addWidget(m_maskInfo);
    m_maskPanel->setVisible(false);
    auto* imagesRow = new QHBoxLayout();
    imagesRow->addWidget(m_imageLabel);
    imagesRow->addWidget(m_maskPanel);
    layout->addLayout(imagesRow);
    layout->addWidget(buttonRow);
    layout->addWidget(recordRow);
    layout->addWidget(m_calibToggle, 0, Qt::AlignLeft);
    layout->addWidget(m_calibBox);
    layout->addWidget(m_statusLabel);

    // Right column: timing readout.
    auto* timingLayout = new QVBoxLayout();
    m_timingLabel = new QLabel(central);
    m_timingLabel->setObjectName("timingLabel");
    m_timingLabel->setTextFormat(Qt::RichText);
    m_timingLabel->setTextInteractionFlags(Qt::TextSelectableByMouse);
    m_timingLabel->setFixedWidth(kPanelWidthPx);
    m_resetStatsButton = new QPushButton("Reset stats", central);
    m_resetStatsButton->setToolTip("Clears the TCP/IP delay statistics and the dropped-scan counter.");
    timingLayout->addWidget(m_timingLabel, 0, Qt::AlignTop);
    timingLayout->addWidget(m_infoLabel);
    timingLayout->addWidget(m_resetStatsButton);
    timingLayout->addStretch(1);
    rootLayout->addLayout(timingLayout);

    setCentralWidget(central);
    setWindowTitle("MicrUs PRO - Remote Live View");

    connect(m_runButton, &QPushButton::clicked, this, &ReceiverWindow::onRunClicked);
    connect(m_freezeButton, &QPushButton::clicked, this, &ReceiverWindow::onFreezeClicked);
    connect(m_stopButton, &QPushButton::clicked, this, &ReceiverWindow::onStopClicked);
    connect(m_recordButton, &QPushButton::toggled, this, &ReceiverWindow::onRecordToggled);
    connect(m_view3dButton, &QPushButton::clicked, this, &ReceiverWindow::onView3dClicked);
    connect(m_segCheck, &QCheckBox::toggled, this, &ReceiverWindow::onSegToggled);
    m_nrrdTimer = new QTimer(this);
    connect(m_nrrdTimer, &QTimer::timeout, this, &ReceiverWindow::updateNrrdStatus);
    connect(m_calibToggle, &QToolButton::toggled, this, &ReceiverWindow::onCalibToggled);
    // Both check boxes start empty (not remembered); Record is enabled only when one of them is ticked.
    connect(m_robotCheck, &QCheckBox::toggled, this, [this](bool) { updateRecordUi(); });
    connect(m_framesCheck, &QCheckBox::toggled, this, [this](bool) { updateRecordUi(); });
    connect(m_posSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
            [this](double) { onCalibToggled(m_calibToggle->isChecked()); });
    m_connectTimer = new QTimer(this);
    m_connectTimer->setSingleShot(true);
    connect(m_connectTimer, &QTimer::timeout, this, &ReceiverWindow::onConnectTimeout);
    connect(m_quitButton, &QPushButton::clicked, this, &ReceiverWindow::onQuitClicked);
    connect(m_crosshairButton, &QPushButton::toggled, this, &ReceiverWindow::onCrosshairToggled);
    connect(m_zCalButton, &QPushButton::toggled, this, &ReceiverWindow::onZCalToggled);
    connect(m_yCalButton, &QPushButton::toggled, this, &ReceiverWindow::onYCalToggled);
    connect(m_circleButton, &QPushButton::toggled, this, &ReceiverWindow::onCircleToggled);
    connect(m_axesButton, &QPushButton::toggled, this, &ReceiverWindow::onAxesToggled);
    connect(m_screenshotButton, &QPushButton::clicked, this, &ReceiverWindow::onScreenshotClicked);
    connect(m_resetStatsButton, &QPushButton::clicked, this, &ReceiverWindow::onResetStatsClicked);
    connect(m_posSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, &ReceiverWindow::onCrosshairPosChanged);

    // The timing panel is also refreshed on a timer so the fps falls to 0 when
    // the scans stop (Freeze), not only when a scan arrives.
    m_timingTimer = new QTimer(this);
    connect(m_timingTimer, &QTimer::timeout, this, &ReceiverWindow::updateTimingLabel);
    m_timingTimer->start(500);

    LOG("UI constructed");
    {   // restore the open/closed state of the calibration tools (also sets the toggle text)
        const bool open = QSettings("frame_receiver", "frame_receiver").value("calib_open", false).toBool();
        m_calibToggle->setChecked(open);
        onCalibToggled(open);
    }
    updateRecordUi();
    updateInfoLabel();
    updateTimingLabel();

    m_server = new QTcpServer(this);
    connect(m_server, &QTcpServer::newConnection, this, &ReceiverWindow::onNewConnection);

    // Listen on all interfaces so it's reachable from the VM regardless of
    // which local address virbr0 assigns.
    if (!m_server->listen(QHostAddress::Any, port)) {
        QString msg = QString("Failed to listen on port %1: %2")
                          .arg(port).arg(m_server->errorString());
        LOGI("LISTEN FAILED: %s", qUtf8Printable(msg));
        m_statusLabel->setText(msg);
        return;
    }
    LOGI("listening on 0.0.0.0:%u", (unsigned)port);
    m_lastReportNs = nowStamp().steadyNs;
}

ReceiverWindow::~ReceiverWindow() {
    // Closing the window with a client still connected: the socket is destroyed
    // together with the window's children and would fire disconnected() into
    // onClientDisconnected(), which touches labels that are already gone.
    if (m_clientSocket) m_clientSocket->disconnect(this);
    if (m_nrrd) {                                  // closing the window ends a running .nrrd build
        m_nrrd->disconnect(this);
        m_nrrd->kill();
        m_nrrd->waitForFinished(2000);
    }
    stopSegWorker();
    if (m_recActive || m_logger) endSession("window closed");
}

void ReceiverWindow::sendCommand(uint8_t commandId, const char* label) {
    if (!m_clientSocket || m_clientSocket->state() != QAbstractSocket::ConnectedState) {
        LOG("[ctrl] cannot send %s -- no client connected", label);
        m_statusLabel->setText(QString("Cannot send %1: no sender connected").arg(label));
        return;
    }

    QByteArray packet;
    uint32_t totalLen = (uint32_t)COMMAND_HEADER_SIZE;
    packet.append(reinterpret_cast<const char*>(&totalLen), 4);
    packet.append(reinterpret_cast<const char*>(&COMMAND_MAGIC), 4);
    packet.append(reinterpret_cast<const char*>(&commandId), 1);

    qint64 written = m_clientSocket->write(packet);
    m_clientSocket->flush(); // push it out now instead of waiting for the next loop iteration
    LOG("[ctrl] button pressed: %s -> sent %lld/%lld bytes (commandId=%u)",
        label, (long long)written, (long long)packet.size(), (unsigned)commandId);
}

void ReceiverWindow::onRunClicked()    { sendCommand((uint8_t)CommandId::Run, "Run"); }
void ReceiverWindow::onFreezeClicked() { sendCommand((uint8_t)CommandId::Freeze, "Freeze"); }
void ReceiverWindow::onStopClicked()   { sendCommand((uint8_t)CommandId::Stop, "Stop"); }

void ReceiverWindow::onQuitClicked() {
    if (m_recFrames || m_recIndex || m_logger) endSession("quit");
    sendCommand((uint8_t)CommandId::Shutdown, "Shutdown");
    m_statusLabel->setText("Sent Shutdown command to sender -- releasing probe...");
    LOGI("[ctrl] Shutdown requested by user -- expecting sender to release probe and exit");
}

// ---- overlays / scale / screenshot ----------------------------------------

double ReceiverWindow::mmPerPxY() const {
    return validRes(m_resY) ? (double)m_resY : 0.0;
}

double ReceiverWindow::mmPerPxX() const {
    return validRes(m_resX) ? (double)m_resX : 0.0;
}

void ReceiverWindow::drawCrosshair(QImage& img, int boundaryRow) {
    if (img.isNull() || img.format() != QImage::Format_RGB888) return;
    const int w = img.width();
    const int h = img.height();

    // Vertical line: odd width -> one center column; even width -> the center
    // lies between two columns, so both are used (2 px, exactly centered).
    const int x1 = w / 2;
    const int x0 = (w % 2 == 0) ? x1 - 1 : x1;

    // Horizontal line: 2 px, rows boundaryRow-1 and boundaryRow, i.e. centered
    // on the boundary between them. fillRect() clips it to the image.
    fillRect(img, 0, boundaryRow - 1, w - 1, boundaryRow, kCrossR, kCrossG, kCrossB);
    fillRect(img, x0, 0, x1, h - 1, kCrossR, kCrossG, kCrossB);
}

void ReceiverWindow::drawZCalibration(QImage& img, double originMm, double mmPerPxY) {
    if (img.isNull() || img.format() != QImage::Format_RGB888 || !(mmPerPxY > 0.0)) return;
    const int w = img.width();
    const int h = img.height();
    const double depthMm = h * mmPerPxY;

    // 50 px wide, centered on the vertical axis (boundary between columns
    // w/2-1 and w/2 for an even width; the image is always 512 wide).
    const int xa = w / 2 - kTickLenPx / 2;
    const int xb = xa + kTickLenPx - 1;

    // Every tick at originMm + k*5 mm. k covers the whole image depth.
    const int kMin = (int)std::floor(-originMm / kTickStepMm) - 1;
    const int kMax = (int)std::ceil((depthMm - originMm) / kTickStepMm) + 1;
    for (int k = kMin; k <= kMax; ++k) {
        const double depth = originMm + k * kTickStepMm;
        // Boundary between rows b-1 and b -- the same formula as the crosshair,
        // so the k = 0 tick lands exactly on the crosshair's horizontal line.
        const int b = qRound(depth / mmPerPxY);
        if (b <= 0 || b >= h) continue; // on (or beyond) the top/bottom edge: skip
        fillRect(img, xa, b - 1, xb, b, kCalR, kCalG, kCalB);
    }
}

void ReceiverWindow::drawYCalibration(QImage& img, double originMm, double mmPerPxX, double mmPerPxY) {
    if (img.isNull() || img.format() != QImage::Format_RGB888 ||
        !(mmPerPxX > 0.0) || !(mmPerPxY > 0.0)) return;
    const int w = img.width();

    // 50 px tall, centered on the horizontal crosshair line at originMm
    // (boundary between rows b0-1 and b0). May extend past the image: clipped.
    const int b0 = qRound(originMm / mmPerPxY);
    const int ya = b0 - kTickLenPx / 2;
    const int yb = ya + kTickLenPx - 1;

    // Ticks every 5 mm left and right of the image center (boundary between
    // columns w/2-1 and w/2), k = 0 coinciding with the crosshair's vertical line.
    const int cx = w / 2;
    const double halfWidthMm = (w / 2.0) * mmPerPxX;
    const int kMax = (int)std::ceil(halfWidthMm / kTickStepMm) + 1;
    for (int k = -kMax; k <= kMax; ++k) {
        const int c = cx + qRound(k * kTickStepMm / mmPerPxX);
        if (c <= 0 || c >= w) continue; // on (or beyond) the left/right edge: skip
        fillRect(img, c - 1, ya, c, yb, kCalR, kCalG, kCalB);
    }
}

void ReceiverWindow::drawCircle(QImage& img, int boundaryRow) {
    if (img.isNull() || img.format() != QImage::Format_RGB888) return;
    const int w = img.width();

    // Center = the crosshair's center: horizontally between the two center
    // columns (even width) or on the center column (odd width), vertically on
    // the boundary between rows boundaryRow-1 and boundaryRow. A pixel belongs
    // to the circle if its center lies within the radius: for d = 6 px that is
    // a 6x6 block without its four corner pixels (32 px).
    const double cx = (w % 2 == 0) ? w / 2.0 : w / 2 + 0.5;
    const double cy = boundaryRow;
    const int r = (int)std::ceil(kCircleRadiusPx);
    for (int y = boundaryRow - r; y <= boundaryRow + r; ++y) {
        for (int x = (int)std::floor(cx) - r; x <= (int)std::floor(cx) + r; ++x) {
            const double dx = x + 0.5 - cx;
            const double dy = y + 0.5 - cy;
            if (dx * dx + dy * dy <= kCircleRadiusPx * kCircleRadiusPx) {
                setPixel(img, x, y, kCrossR, kCrossG, kCrossB);
            }
        }
    }
}

void ReceiverWindow::drawRing(QImage& img, int boundaryRow) {
    if (img.isNull() || img.format() != QImage::Format_RGB888) return;
    const int w = img.width();

    // Same center as the circle. A pixel belongs to the ring if its center lies
    // in (outer - thickness, outer]: outer diameter 16 px, 2 px thick.
    const double cx = (w % 2 == 0) ? w / 2.0 : w / 2 + 0.5;
    const double cy = boundaryRow;
    const double rOut = kRingOuterRadiusPx;
    const double rIn = kRingOuterRadiusPx - kRingThicknessPx;
    const int r = (int)std::ceil(rOut);
    for (int y = boundaryRow - r; y <= boundaryRow + r; ++y) {
        for (int x = (int)std::floor(cx) - r; x <= (int)std::floor(cx) + r; ++x) {
            const double dx = x + 0.5 - cx;
            const double dy = y + 0.5 - cy;
            const double d = std::sqrt(dx * dx + dy * dy);
            if (d <= rOut && d > rIn) setPixel(img, x, y, kCrossR, kCrossG, kCrossB);
        }
    }
}

void ReceiverWindow::drawAxes(QImage& img, int boundaryRow) {
    if (img.isNull() || img.format() != QImage::Format_RGB888) return;
    const int w = img.width();
    const int cx = w / 2;          // image center column
    const int b = boundaryRow;     // image row of the origin
    const int L = kArrowHeadLenPx;
    const int A = kAxisLenPx;

    // The origin is the crosshair center, which lies on a pixel boundary, while
    // a 3 px shaft needs a center pixel. The shafts therefore cover the
    // crosshair's 2 px band plus one extra pixel to the right / below
    // (columns cx-1..cx+1, rows b-1..b+1): a constant 0.5 px offset.

    // ---- Z axis (blue), pointing down: tip at row boundary b + A ----
    const double xc = cx + 0.5; // center line of the Z shaft
    fillRect(img, cx - 1, b - 1, cx + 1, b + A - L - 1, kAxisZR, kAxisZG, kAxisZB);
    for (int y = b + A - L; y < b + A; ++y) {
        const double dist = (b + A) - (y + 0.5);              // distance to the tip
        const double half = kArrowHeadHalfWidthPx * dist / L; // head widens towards its base
        for (int x = (int)std::floor(xc - half) - 1; x <= (int)std::ceil(xc + half) + 1; ++x) {
            if (std::fabs(x + 0.5 - xc) <= half) setPixel(img, x, y, kAxisZR, kAxisZG, kAxisZB);
        }
    }

    // ---- Y axis (green), pointing left: tip at column boundary cx - A ----
    const double yc = b + 0.5; // center line of the Y shaft
    fillRect(img, cx - A + L, b - 1, cx + 1, b + 1, kAxisYR, kAxisYG, kAxisYB);
    for (int x = cx - A; x < cx - A + L; ++x) {
        const double dist = (x + 0.5) - (cx - A);
        const double half = kArrowHeadHalfWidthPx * dist / L;
        for (int y = (int)std::floor(yc - half) - 1; y <= (int)std::ceil(yc + half) + 1; ++y) {
            if (std::fabs(y + 0.5 - yc) <= half) setPixel(img, x, y, kAxisYR, kAxisYG, kAxisYB);
        }
    }

    // ---- X axis (red), pointing out of the screen: ring with a centre dot ----
    drawRing(img, boundaryRow);
    drawCircle(img, boundaryRow);
}

QImage ReceiverWindow::renderDisplayImage() const {
    // Copy so the overlays only exist in what is shown/saved, never in
    // m_lastImage (or in the image handed out through scanReady).
    QImage shown = m_lastImage;
    if (shown.isNull()) return shown;

    const bool z = m_zCalButton->isChecked();
    const bool y = m_yCalButton->isChecked();
    const bool c = m_crosshairButton->isChecked();
    const bool circ = m_circleButton->isChecked();
    const bool ax = m_axesButton->isChecked();
    if (!z && !y && !c && !circ && !ax) return shown;

    // Everything is positioned in mm, so without a valid SDK scale there is
    // nothing to draw (the readout says so).
    const double mmY = mmPerPxY();
    if (!(mmY > 0.0)) return shown;
    const double mmX = mmPerPxX();
    const double pos = m_posSpin->value();
    const int b = qRound(pos / mmY); // crosshair row boundary

    // Back to front: calibration ticks, crosshair, axes, circle on top.
    if (z) drawZCalibration(shown, pos, mmY);
    if (y && mmX > 0.0) drawYCalibration(shown, pos, mmX, mmY);
    if (c) drawCrosshair(shown, b);
    if (ax) drawAxes(shown, b);
    if (circ) drawCircle(shown, b);
    return shown;
}

void ReceiverWindow::refreshDisplay() {
    if (!m_lastImage.isNull()) {
        m_imageLabel->setPixmap(QPixmap::fromImage(renderDisplayImage()));
    }
    updateInfoLabel();
}

void ReceiverWindow::updateInfoLabel() {
    const int h = m_lastImage.isNull() ? 512 : m_lastImage.height();
    const double mmY = mmPerPxY();

    QString sdk;
    if (mmY > 0.0) {
        const QString xs = mmPerPxX() > 0.0 ? QString::number(m_resX, 'f', 5) : QString("n/a");
        sdk = QString("SDK: %1 x %2 mm/px (X x Y)  ->  image depth %3 mm")
                  .arg(xs).arg(m_resY, 0, 'f', 5).arg(m_resY * h, 0, 'f', 2);
        if (mmPerPxX() <= 0.0) sdk += "  (no valid X resolution: Y Kalibracija disabled)";
    } else {
        sdk = "SDK: no valid resolution received -- overlays disabled";
    }

    QString cross;
    if (mmY > 0.0) {
        const int b = qRound(m_posSpin->value() / mmY);
        if (b >= 0 && b - 1 <= h - 1) {
            cross = QString("Crosshair: line center at %1 mm (rows %2-%3)")
                        .arg(b * mmY, 0, 'f', 2)
                        .arg(std::max(0, b - 1)).arg(std::min(h - 1, b));
        } else {
            cross = "Crosshair: horizontal line is outside the image";
        }
    } else {
        cross = "Crosshair: unavailable (no SDK resolution)";
    }

    m_infoLabel->setText(sdk + "\n" + cross);
}

void ReceiverWindow::onCrosshairToggled(bool on) {
    LOG("[ui] crosshair %s", on ? "ON" : "OFF");
    // Redraw immediately -- also works while frozen / no new frames arriving.
    refreshDisplay();
}

void ReceiverWindow::onZCalToggled(bool on) {
    LOG("[ui] Z calibration %s", on ? "ON" : "OFF");
    refreshDisplay();
}

void ReceiverWindow::onYCalToggled(bool on) {
    LOG("[ui] Y calibration %s", on ? "ON" : "OFF");
    refreshDisplay();
}

void ReceiverWindow::onCircleToggled(bool on) {
    LOG("[ui] circle %s", on ? "ON" : "OFF");
    refreshDisplay();
}

void ReceiverWindow::onAxesToggled(bool on) {
    LOG("[ui] axes %s", on ? "ON" : "OFF");
    refreshDisplay();
}

void ReceiverWindow::onCrosshairPosChanged() {
    QSettings settings("frame_receiver", "frame_receiver");
    settings.setValue("crosshair_pos_mm", m_posSpin->value());
    refreshDisplay();
}

void ReceiverWindow::onScreenshotClicked() {
    if (m_lastImage.isNull()) {
        LOG("[shot] no frame received yet, nothing to save");
        m_statusLabel->setText("Screenshot: no frame received yet");
        return;
    }

    const QString dirPath = QDir::homePath() + "/ultrasound_screenshots";
    if (!QDir().mkpath(dirPath)) {
        LOG("[shot] could not create %s", qUtf8Printable(dirPath));
        m_statusLabel->setText("Screenshot: could not create " + dirPath);
        return;
    }

    // Named by the time on this (host) computer when the button was pressed (local time) and the frame
    // number of the frame shown, plus a suffix for every overlay that is on.
    const QDateTime t = QDateTime::currentDateTime();
    QString suffix;
    if (m_crosshairButton->isChecked()) suffix += "_crosshair";
    if (m_zCalButton->isChecked())      suffix += "_zcal";
    if (m_yCalButton->isChecked())      suffix += "_ycal";
    if (m_circleButton->isChecked())    suffix += "_circle";
    if (m_axesButton->isChecked())      suffix += "_axes";
    const QString name = QString("us_%1_frame%2%3.png")
                             .arg(t.toString("yyyyMMdd_HHmmss_zzz"))
                             .arg(m_lastFrameNumber, 6, 10, QChar('0'))
                             .arg(suffix);
    const QString path = dirPath + "/" + name;

    // Exactly what is on screen: overlays included if they are toggled on.
    // PNG is lossless, so the pixels are exact (e.g. for counting padding).
    if (renderDisplayImage().save(path, "PNG")) {
        LOG("[shot] saved %s", qUtf8Printable(path));
        QString text = "Screenshot saved: " + path;
        if (m_segCheck->isChecked() && !m_mask.isNull()) {             // the segmented image next to it
            const QString maskPath = dirPath + "/" + QString("us_%1_frame%2_mask.png")
                                         .arg(t.toString("yyyyMMdd_HHmmss_zzz")).arg(m_maskFrame, 6, 10, QChar('0'));
            text += m_mask.save(maskPath, "PNG") ? "\n+ " + maskPath : "\nMask NOT saved: " + maskPath;
        }
        m_statusLabel->setText(text);
    } else {
        LOG("[shot] FAILED to save %s", qUtf8Printable(path));
        m_statusLabel->setText("Screenshot FAILED: " + path);
    }
}

// ---- recordings --------------------------------------------------------------

static const char* kTimingColumns =
    "frame,t2_steady_ns,t2_utc_us,poll_window_us,dll_call_us,"
    "prev_delta_frame,prev_delta_us,delta_used_us,est_scan_steady_ns,"
    "poll_set_hz,poll_achieved_hz,dropped_total,res_x_mm_per_px,res_y_mm_per_px";

static void uncheck(QPushButton* b) {
    b->blockSignals(true);
    b->setChecked(false);
    b->blockSignals(false);
}

void ReceiverWindow::updateRecordUi() {
    const bool rec = m_recActive;
    const bool busy = rec || m_connecting;
    const bool anyTicked = m_robotCheck->isChecked() || m_framesCheck->isChecked();
    const bool building = m_nrrd != nullptr;                           // no new recording while a .nrrd is being built
    m_recordButton->setEnabled(!building && (rec || (!m_connecting && anyTicked)));   // greyed out until something is ticked
    m_recordButton->setStyleSheet(rec ? "color: red; font-weight: bold;" : "");
    m_recordButton->setText(rec ? "Recording..." : m_connecting ? "Connecting to robot..." :
                            building ? "Building .nrrd..." : "Record");
    m_robotCheck->setEnabled(!busy);
    m_framesCheck->setEnabled(!busy);
    m_segCheck->setEnabled(!busy);
    const bool bothTicked = m_robotCheck->isChecked() && m_framesCheck->isChecked();
    if (!busy && !bothTicked && m_nrrdCheck->isChecked()) m_nrrdCheck->setChecked(false);   // needs both
    m_nrrdCheck->setEnabled(!busy && bothTicked);
    m_labelEdit->setEnabled(!busy);
    m_view3dButton->setEnabled(m_robotCheck->isChecked() && m_framesCheck->isChecked());   // needs both
}

void ReceiverWindow::onCalibToggled(bool open) {
    m_calibBox->setVisible(open);
    m_calibToggle->setText(QString("%1 Calibration tools  (crosshair at %2 mm)")
                               .arg(open ? QString::fromUtf8("▾") : QString::fromUtf8("▸"))
                               .arg(m_posSpin->value(), 0, 'f', 2));
    QSettings("frame_receiver", "frame_receiver").setValue("calib_open", open);
}

// ---- "Record": session folder (+ franka_logger) ----

void ReceiverWindow::onRecordToggled(bool on) {
    if (on) beginSession();
    else endSession("stopped by user");
}

void ReceiverWindow::beginSession() {
    m_statusLabel->setStyleSheet("");
    QString label = m_labelEdit->text().trimmed();
    label.replace(QRegularExpression("[^A-Za-z0-9_-]+"), "_");
    QString name = QDateTime::currentDateTimeUtc().toString("yyyyMMdd_HHmmss");
    if (!label.isEmpty()) name += "_" + label;
    const QString dir = m_cfg.dataDir + "/" + name;
    if (!QDir().mkpath(dir)) {
        LOGI("[rec] could not create %s", qUtf8Printable(dir));
        m_statusLabel->setText("Record: could not create " + dir);
        uncheck(m_recordButton);
        return;
    }
    m_recDir = dir;
    m_recWithRobot = m_robotCheck->isChecked();
    m_recWithFrames = m_framesCheck->isChecked();
    m_recSegment = m_segCheck->isChecked();
    m_recNrrd = m_nrrdCheck->isChecked() && m_recWithRobot && m_recWithFrames;
    m_loggerLost = false;
    m_robotText.clear();
    m_loggerLastLines.clear();
    m_loggerPartial.clear();

    if (!m_recWithRobot) {
        openSessionFiles();
        return;
    }
    if (!QFileInfo(m_cfg.loggerPath).isExecutable()) {
        abortStart(QString("franka_logger not found: %1\n(set logger_path in receiver/config.ini, or untick 'Robot pose')")
                       .arg(m_cfg.loggerPath));
        return;
    }
    m_logger = new QProcess(this);
    m_logger->setProcessChannelMode(QProcess::MergedChannels);
    connect(m_logger, &QProcess::readyRead, this, &ReceiverWindow::onLoggerOutput);
    connect(m_logger, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished), this,
            &ReceiverWindow::onLoggerFinished);
    connect(m_logger, &QProcess::errorOccurred, this, &ReceiverWindow::onLoggerError);
    QStringList args;
    args << "--out" << dir;
    if (!m_cfg.loggerConfig.isEmpty()) args << "--config" << m_cfg.loggerConfig;
    m_connecting = true;
    updateRecordUi();
    m_statusLabel->setText("Connecting to the robot ...");
    LOGI("[rec] starting %s %s", qUtf8Printable(m_cfg.loggerPath), qUtf8Printable(args.join(' ')));
    m_connectTimer->start(kConnectTimeoutMs);
    m_logger->start(m_cfg.loggerPath, args);
}

void ReceiverWindow::onLoggerOutput() {
    if (!m_logger) return;
    m_loggerPartial += QString::fromLocal8Bit(m_logger->readAll());
    int nl;
    while ((nl = m_loggerPartial.indexOf('\n')) >= 0) {
        const QString line = m_loggerPartial.left(nl).trimmed();
        m_loggerPartial.remove(0, nl + 1);
        if (line.isEmpty()) continue;
        LOG("%s", qUtf8Printable(line));
        m_loggerLastLines += line + "\n";
        if (m_loggerLastLines.size() > 800) m_loggerLastLines.remove(0, m_loggerLastLines.size() - 800);

        if (m_connecting && line.contains("connected to")) {
            m_connecting = false;
            m_connectTimer->stop();
            openSessionFiles();                  // may call abortStart() and delete the logger
            if (!m_logger) return;
            continue;
        }
        static const QRegularExpression rx("\\|\\s*(\\d+) Hz \\| max gap ([0-9.]+) ms \\| lost (\\d+)");
        const QRegularExpressionMatch m = rx.match(line);
        if (m.hasMatch())
            m_robotText = QString("%1 Hz, max gap %2 ms, lost %3").arg(m.captured(1), m.captured(2), m.captured(3));
        if (line.contains("WARNING")) {
            m_robotText = "WARNING: " + line;
            m_statusLabel->setStyleSheet("color: red;");
            m_statusLabel->setText(line);
        }
    }
}

void ReceiverWindow::onLoggerFinished(int exitCode, QProcess::ExitStatus status) {
    if (!m_logger || m_stoppingLogger) return;
    onLoggerOutput();
    if (m_connecting) {
        abortStart(QString("the robot logger exited (code %1) before it connected:\n%2")
                       .arg(exitCode).arg(m_loggerLastLines.trimmed()));
    } else if (m_recActive) {
        m_loggerLost = true;
        m_robotText = QString("LOGGER STOPPED (%1) - NO MORE POSES").arg(status == QProcess::CrashExit ? "crashed" : QString("exit code %1").arg(exitCode));
        LOGI("[rec] robot logger stopped during the recording (exit code %d)", exitCode);
        const QString lines = m_loggerLastLines.trimmed();
        if (!m_recWithFrames) endSession("robot logger stopped");      // poses were the only thing recorded
        m_statusLabel->setStyleSheet("color: red;");
        m_statusLabel->setText("Robot logger stopped during the recording! Poses are missing from now on.\n" + lines);
    }
}

void ReceiverWindow::onLoggerError(QProcess::ProcessError err) {
    if (err == QProcess::FailedToStart && m_connecting)
        abortStart("could not start " + m_cfg.loggerPath);
}

void ReceiverWindow::onConnectTimeout() {
    if (!m_connecting) return;
    abortStart(QString("the robot did not answer within %1 s (FCI active? IP in logger/config.ini?)\n%2")
                   .arg(kConnectTimeoutMs / 1000).arg(m_loggerLastLines.trimmed()));
}

// The logger did not connect (or could not be started): nothing is recorded.
void ReceiverWindow::abortStart(const QString& why) {
    m_connectTimer->stop();
    m_connecting = false;
    if (m_logger) {
        m_logger->disconnect(this);
        if (m_logger->state() != QProcess::NotRunning) {
            m_logger->kill();
            m_logger->waitForFinished(2000);
        }
        m_logger->deleteLater();
        m_logger = nullptr;
    }
    if (!m_recDir.isEmpty()) QDir(m_recDir).removeRecursively();   // a fresh folder: nothing worth keeping
    m_recDir.clear();
    m_recNrrd = false;
    uncheck(m_recordButton);
    updateRecordUi();
    LOGI("[rec] NOT started: %s", qUtf8Printable(why));
    m_statusLabel->setStyleSheet("color: red;");
    m_statusLabel->setText("NOT RECORDING: " + why);
}

// Opens the session files in m_recDir and starts the recording. frames.bin + scans.csv only with
// 'Ultrasound frames'; the pose file is written by franka_logger, which is already running with 'Robot pose'.
void ReceiverWindow::openSessionFiles() {
    const QString dir = m_recDir;
    const qint64 freeBytes = QStorageInfo(dir).bytesAvailable();
    if (m_recWithFrames) {
        m_recFrames = fopen(qUtf8Printable(dir + "/frames.bin"), "wb");
        m_recIndex = fopen(qUtf8Printable(dir + "/scans.csv"), "w");
        if (!m_recFrames || !m_recIndex) {
            if (m_recFrames) fclose(m_recFrames);
            if (m_recIndex) fclose(m_recIndex);
            m_recFrames = m_recIndex = nullptr;
            abortStart("could not open the files in " + dir);
            return;
        }
        fprintf(m_recIndex, "%s,width,height,pixel_format,offset_bytes,size_bytes\n", kTimingColumns);
        fflush(m_recIndex);
    }

    const char* what = m_recWithFrames && m_recWithRobot ? "ultrasound frames + robot poses"
                     : m_recWithFrames                   ? "ultrasound frames only"
                                                         : "robot poses only";
    FILE* info = fopen(qUtf8Printable(dir + "/session.txt"), "w");
    if (info) {
        fprintf(info, "Recorded by frame_receiver (UTC %s).\nContents: %s.\n\n",
                QDateTime::currentDateTimeUtc().toString("yyyy-MM-dd HH:mm:ss").toUtf8().constData(), what);
        if (m_recWithFrames) {
            fprintf(info,
                "frames.bin : pixels of all scans, one after another. Orientation as shown on\n"
                "             screen (rotated 180 degrees relative to the SDK), no overlays.\n"
                "             Row-major, no padding. pixel_format 1 = Gray8 (1 byte/px),\n"
                "             3 = RGB888 (R,G,B per pixel). Scan k starts at offset_bytes\n"
                "             and is size_bytes long.\n"
                "scans.csv  : one row per scan. For the 3D reconstruction only these matter:\n"
                "             est_scan_steady_ns (scan time on the host steady clock), t2_steady_ns,\n"
                "             res_x/res_y_mm_per_px, width, height, pixel_format, offset_bytes, size_bytes.\n"
                "             The rest is diagnostics (how est_scan_steady_ns was obtained, polling):\n"
                "             t2_steady_ns        host steady clock (CLOCK_MONOTONIC) at arrival, ns\n"
                "             t2_utc_us           host UTC at arrival, us since the Unix epoch\n"
                "             poll_window_us      poll window of the scan on the sender\n"
                "             dll_call_us         duration of the return_pixel_values call\n"
                "             prev_delta_frame    scan that prev_delta_us belongs to\n"
                "             prev_delta_us       TCP/IP delay of that scan, us\n"
                "             delta_used_us       TCP/IP delay that was subtracted\n"
                "             est_scan_steady_ns  estimated time of the scan = t2 - delta - window/2,\n"
                "                                 on the same steady clock (matches the robot logs)\n"
                "             poll_set_hz / poll_achieved_hz  poll rate asked for / achieved\n"
                "             dropped_total       scans dropped so far (gaps in the scan numbers)\n"
                "             res_*_mm_per_px     pixel size from the SDK\n");
        }
        if (m_recWithRobot)
            fprintf(info, "pose_*.csv : robot poses (franka_logger), same steady clock.\n");
        fprintf(info, "session_info.ini : values for the later programs (crosshair / TCP depth in the image).\n");
        fclose(info);
    }
    FILE* ini = fopen(qUtf8Printable(dir + "/session_info.ini"), "w");
    if (ini) {
        fprintf(ini, "# written by frame_receiver when the recording started\n"
                     "tcp_depth_mm = %.2f\n"
                     "frames = %d\n"
                     "robot_pose = %d\n"
                     "receiver_port = %u\n"
                     "segmentation = %d\n"
                     "build_nrrd = %d\n",
                m_posSpin->value(), m_recWithFrames ? 1 : 0, m_recWithRobot ? 1 : 0, (unsigned)m_cfg.port,
                m_recSegment ? 1 : 0, m_recNrrd ? 1 : 0);
        if (m_recSegment && !m_segParams.isEmpty())
            fprintf(ini, "segmentation_params = %s\n", m_segParams.toUtf8().constData());
        fclose(ini);
    }

    m_recBytes = 0;
    m_recScans = 0;
    m_recActive = true;
    if (m_logger) m_robotText = "connected";
    updateRecordUi();
    LOGI("[rec] recording to %s (%s; free space %.1f GB)", qUtf8Printable(dir), what, freeBytes / 1e9);
    m_statusLabel->setStyleSheet("");
    m_statusLabel->setText(QString("Recording to %1 (%2)").arg(dir, what));
}

void ReceiverWindow::endSession(const QString& reason) {
    if (m_connecting) {
        abortStart("cancelled");
        return;
    }
    stopRecording(reason);
    const QString robot = stopLogger();
    if (!robot.isEmpty()) m_statusLabel->setText(m_statusLabel->text() + "\n" + robot);
    uncheck(m_recordButton);
    updateRecordUi();
    if (reason != "quit" && reason != "window closed") maybeBuildNrrd();
}

// Stops franka_logger like Ctrl+C would (it finishes the pose file) and returns a one-line summary.
QString ReceiverWindow::stopLogger() {
    if (!m_logger) return QString();
    m_stoppingLogger = true;
    QProcess* p = m_logger;
    if (p->state() != QProcess::NotRunning) {
        p->terminate();                                   // SIGTERM: the logger handles it like SIGINT
        if (!p->waitForFinished(5000)) {
            p->kill();
            p->waitForFinished(2000);
        }
    }
    onLoggerOutput();                                     // the last lines ("N samples ...")
    QString summary;
    static const QRegularExpression rx("(\\d+) samples over");
    const QRegularExpressionMatch m = rx.match(m_loggerLastLines);
    if (m_loggerLost) summary = "Robot logger had STOPPED during the recording - the pose file is incomplete.";
    else if (m.hasMatch()) summary = QString("Robot poses: %1 samples").arg(m.captured(1));
    else summary = "Robot logger: no summary (see " + m_recDir + ")";
    LOGI("[rec] %s", qUtf8Printable(summary));
    p->disconnect(this);
    p->deleteLater();
    m_logger = nullptr;
    m_stoppingLogger = false;
    m_robotText.clear();
    return summary;
}

void ReceiverWindow::stopRecording(const QString& reason) {
    if (!m_recActive) return;
    if (m_recFrames) fclose(m_recFrames);
    if (m_recIndex) fclose(m_recIndex);
    m_recFrames = m_recIndex = nullptr;
    m_recActive = false;
    if (m_recWithFrames) {
        LOGI("[rec] recording ended (%s): %ld scans, %.1f MB in %s", qUtf8Printable(reason), m_recScans,
            m_recBytes / 1e6, qUtf8Printable(m_recDir));
        m_statusLabel->setText(QString("Recording ended (%1): %2 scans, %3 MB -> %4")
                                   .arg(reason).arg(m_recScans).arg(m_recBytes / 1e6, 0, 'f', 1).arg(m_recDir));
    } else {
        LOGI("[rec] recording ended (%s) in %s", qUtf8Printable(reason), qUtf8Printable(m_recDir));
        m_statusLabel->setText(QString("Recording ended (%1) -> %2").arg(reason, m_recDir));
    }
    updateRecordUi();
}

void ReceiverWindow::onView3dClicked() {
    if (!QFileInfo(m_cfg.liveView).isFile()) {
        m_statusLabel->setStyleSheet("color: red;");
        m_statusLabel->setText("3D view: live_view.py not found: " + m_cfg.liveView + " (live_view in receiver/config.ini)");
        return;
    }
    // While recording: that very session. Otherwise the viewer waits for a session that is being recorded.
    const QString session = (m_recActive && m_recWithFrames && !m_recDir.isEmpty()) ? m_recDir : m_cfg.dataDir;
    QStringList args;
    args << m_cfg.liveView << "--session" << session;
    const bool ok = QProcess::startDetached(m_cfg.python, args, QFileInfo(m_cfg.liveView).absolutePath());
    m_statusLabel->setStyleSheet(ok ? "" : "color: red;");
    m_statusLabel->setText(ok ? "3D view started (" + m_cfg.python + ")"
                              : "3D view: could not start " + m_cfg.python + " (python in receiver/config.ini)");
}

// ---- segmentation preview ('Segmentation' tick) -------------------------------------
//
// segment.py --worker is a child process (so the numpy/scipy work cannot slow down receiving or the time stamps;
// it lowers its own priority). Request: 24-byte header 'FRM1', frame (int64), width, height (uint32), resolution y
// (float, mm/px) + width*height Gray8 bytes. Answer: 24-byte header 'MSK1', frame, width, height, milliseconds (float,
// -1 = error) + width*height bytes (255 = lumen). One scan at a time: scans that arrive meanwhile are skipped.

static constexpr int kSegHeader = 24;

void ReceiverWindow::onSegToggled(bool on) {
    m_maskPanel->setVisible(on);
    if (on) startSegWorker();
    else stopSegWorker();
}

void ReceiverWindow::failSeg(const QString& why) {
    stopSegWorker();
    m_segCheck->blockSignals(true);
    m_segCheck->setChecked(false);
    m_segCheck->blockSignals(false);
    m_maskPanel->setVisible(false);
    LOGI("[seg] %s", qUtf8Printable(why));
    m_statusLabel->setStyleSheet("color: red;");
    m_statusLabel->setText("Segmentation: " + why);
}

void ReceiverWindow::startSegWorker() {
    stopSegWorker();
    if (!QFileInfo(m_cfg.segmentScript).isFile()) {
        failSeg("segment.py not found: " + m_cfg.segmentScript + " (segment_script in receiver/config.ini)");
        return;
    }
    m_segBuf.clear();
    m_segErrPartial.clear();
    m_segLastLines.clear();
    m_segParams.clear();
    m_segReady = m_segBusy = false;
    m_segDone = m_segArrived = m_segErrors = 0;
    m_mask = QImage();
    m_maskLabel->setPixmap(QPixmap());
    m_maskLabel->setText("Segmentation: starting ...");
    m_maskInfo->clear();
    m_statusLabel->setStyleSheet("");

    m_seg = new QProcess(this);
    m_seg->setProcessChannelMode(QProcess::SeparateChannels);       // stdout = binary answers, stderr = text
    connect(m_seg, &QProcess::readyReadStandardOutput, this, &ReceiverWindow::onSegOutput);
    connect(m_seg, &QProcess::readyReadStandardError, this, &ReceiverWindow::onSegStderr);
    connect(m_seg, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished), this, &ReceiverWindow::onSegFinished);
    connect(m_seg, &QProcess::errorOccurred, this, [this](QProcess::ProcessError e) {
        if (e == QProcess::FailedToStart)
            failSeg("could not start " + m_cfg.python + " (python in receiver/config.ini)");
    });
    m_seg->setWorkingDirectory(QFileInfo(m_cfg.segmentScript).absolutePath());
    LOGI("[seg] starting %s %s --worker", qUtf8Printable(m_cfg.python), qUtf8Printable(m_cfg.segmentScript));
    m_seg->start(m_cfg.python, QStringList() << m_cfg.segmentScript << "--worker");
}

void ReceiverWindow::stopSegWorker() {
    if (!m_seg) return;
    QProcess* p = m_seg;
    m_seg = nullptr;
    p->disconnect(this);
    p->closeWriteChannel();                                   // the worker ends when its input ends
    if (p->state() != QProcess::NotRunning && !p->waitForFinished(1500)) {
        p->kill();
        p->waitForFinished(1000);
    }
    p->deleteLater();
    m_segReady = m_segBusy = false;
    m_segBuf.clear();
}

void ReceiverWindow::onSegStderr() {
    if (!m_seg) return;
    m_segErrPartial += QString::fromLocal8Bit(m_seg->readAllStandardError());
    int nl;
    while ((nl = m_segErrPartial.indexOf('\n')) >= 0) {
        const QString line = m_segErrPartial.left(nl).trimmed();
        m_segErrPartial.remove(0, nl + 1);
        if (line.isEmpty()) continue;
        LOG("[seg] %s", qUtf8Printable(line));
        m_segLastLines += line + "\n";
        if (m_segLastLines.size() > 1200) m_segLastLines.remove(0, m_segLastLines.size() - 1200);
        if (line.startsWith("READY")) {
            m_segReady = true;
            m_segParams = line.mid(5).trimmed();
            m_maskLabel->setText("Segmentation: waiting for a scan ...");
            m_statusLabel->setText("Segmentation ready: " + m_segParams);
            LOGI("[seg] ready: %s", qUtf8Printable(m_segParams));
        }
    }
}

void ReceiverWindow::onSegFinished(int exitCode, QProcess::ExitStatus status) {
    if (!m_seg) return;
    onSegStderr();
    failSeg(QString("the helper process stopped (%1)\n%2")
                .arg(status == QProcess::CrashExit ? QString("crashed") : QString("exit code %1").arg(exitCode),
                     m_segLastLines.trimmed()));
}

void ReceiverWindow::onSegOutput() {
    if (!m_seg) return;
    m_segBuf.append(m_seg->readAllStandardOutput());
    while (m_segBuf.size() >= kSegHeader) {
        const char* d = m_segBuf.constData();
        if (std::memcmp(d, "MSK1", 4) != 0) {
            failSeg("unexpected answer from the helper process\n" + m_segLastLines.trimmed());
            return;
        }
        int64_t frame;  uint32_t w, h;  float ms;
        std::memcpy(&frame, d + 4, 8);
        std::memcpy(&w, d + 12, 4);
        std::memcpy(&h, d + 16, 4);
        std::memcpy(&ms, d + 20, 4);
        if (w == 0 || h == 0 || w > 16384 || h > 16384) {
            failSeg("corrupt answer from the helper process");
            return;
        }
        const qint64 need = kSegHeader + (qint64)w * (qint64)h;
        if (m_segBuf.size() < need) break;                    // the rest of the mask is still on its way
        if (ms < 0.0f) {
            ++m_segErrors;                                    // the worker could not segment this scan (see stderr / -v)
        } else {
            m_mask = QImage(reinterpret_cast<const uchar*>(d + kSegHeader), (int)w, (int)h, (int)w,
                            QImage::Format_Grayscale8).copy();
            m_maskFrame = frame;
            m_segMs = ms;
            ++m_segDone;
            showMask();
        }
        m_segBuf.remove(0, (int)need);
        m_segBusy = false;
    }
}

void ReceiverWindow::showMask() {
    m_maskLabel->setPixmap(QPixmap::fromImage(m_mask));
    QString t = QString("mask of scan %1 | %2 ms | %3 of %4 scans segmented")
                    .arg(m_maskFrame).arg(m_segMs, 0, 'f', 0).arg(m_segDone).arg(m_segArrived);
    if (m_segErrors > 0) t += QString(" | %1 FAILED").arg(m_segErrors);
    m_maskInfo->setText(t);
}

// Called after the display was updated (the time-critical work for this scan is long done).
void ReceiverWindow::submitToSegmenter() {
    if (!m_seg || !m_segReady || m_lastImage.isNull()) return;
    ++m_segArrived;
    if (m_segBusy) return;                                    // still busy with an older scan: skip this one
    if (m_pixelFormat != PIXEL_FORMAT_GRAY8) {
        m_maskInfo->setText("Segmentation needs Gray8 scans");
        return;
    }
    if (!(mmPerPxY() > 0.0)) {
        m_maskInfo->setText("Segmentation: no valid resolution received");
        return;
    }
    const int w = m_lastImage.width(), h = m_lastImage.height();
    QByteArray msg;
    msg.resize(kSegHeader + w * h);
    char* d = msg.data();
    const int64_t frame = m_lastFrameNumber;
    const uint32_t uw = (uint32_t)w, uh = (uint32_t)h;
    const float res = (float)mmPerPxY();
    std::memcpy(d, "FRM1", 4);
    std::memcpy(d + 4, &frame, 8);
    std::memcpy(d + 12, &uw, 4);
    std::memcpy(d + 16, &uh, 4);
    std::memcpy(d + 20, &res, 4);
    uchar* px = reinterpret_cast<uchar*>(d) + kSegHeader;
    for (int y = 0; y < h; ++y) {                             // the grey value is in every colour channel
        const uchar* src = m_lastImage.constScanLine(y);
        for (int x = 0; x < w; ++x) px[(size_t)y * w + x] = src[x * 3];
    }
    m_seg->write(msg);
    m_segBusy = true;
}

// ---- 'Build .nrrd' ---------------------------------------------------------------------

void ReceiverWindow::maybeBuildNrrd() {
    if (!m_recNrrd) return;
    m_recNrrd = false;
    if (m_recDir.isEmpty() || m_recScans == 0) {
        m_statusLabel->setStyleSheet("color: red;");
        m_statusLabel->setText(m_statusLabel->text() + "\nBuild .nrrd: no scans were recorded, nothing to build");
        return;
    }
    if (!QFileInfo(m_cfg.offlineView).isFile()) {
        m_statusLabel->setStyleSheet("color: red;");
        m_statusLabel->setText(m_statusLabel->text() + "\nBuild .nrrd: offline_view.py not found: " + m_cfg.offlineView +
                               " (offline_view in receiver/config.ini)");
        return;
    }
    m_nrrdDir = m_recDir;
    m_nrrdWithMask = m_recSegment;
    m_nrrdPrefix = m_statusLabel->text();
    m_nrrd = new QProcess(this);
    m_nrrd->setProcessChannelMode(QProcess::MergedChannels);
    m_nrrd->setStandardOutputFile(m_nrrdDir + "/nrrd_build.log");
    m_nrrd->setWorkingDirectory(QFileInfo(m_cfg.offlineView).absolutePath());
    connect(m_nrrd, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished), this, &ReceiverWindow::onNrrdFinished);
    connect(m_nrrd, &QProcess::errorOccurred, this, [this](QProcess::ProcessError e) {
        if (e != QProcess::FailedToStart) return;
        m_nrrdTimer->stop();
        m_nrrd->deleteLater();
        m_nrrd = nullptr;
        m_statusLabel->setStyleSheet("color: red;");
        m_statusLabel->setText(m_nrrdPrefix + "\nBuild .nrrd: could not start " + m_cfg.python + " (python in receiver/config.ini)");
        updateRecordUi();
    });
    QStringList args;
    args << m_cfg.offlineView << m_nrrdDir << "--no-view" << "--no-figures" << "--nice" << "10";
    if (m_nrrdWithMask) args << "--segment";
    m_nrrdStartNs = nowStamp().steadyNs;
    LOGI("[nrrd] %s %s", qUtf8Printable(m_cfg.python), qUtf8Printable(args.join(' ')));
    m_nrrd->start(m_cfg.python, args);
    m_nrrdTimer->start(1000);
    updateNrrdStatus();
    updateRecordUi();
}

void ReceiverWindow::updateNrrdStatus() {
    if (!m_nrrd) return;
    const double s = (double)(nowStamp().steadyNs - m_nrrdStartNs) / 1e9;
    m_statusLabel->setStyleSheet("");
    m_statusLabel->setText(m_nrrdPrefix + QString("\nBuilding .nrrd%1 ... %2 s (Record is blocked until it is done)")
                                              .arg(m_nrrdWithMask ? " + mask" : "").arg(s, 0, 'f', 0));
}

void ReceiverWindow::onNrrdFinished(int exitCode, QProcess::ExitStatus status) {
    m_nrrdTimer->stop();
    const double s = (double)(nowStamp().steadyNs - m_nrrdStartNs) / 1e9;
    QProcess* p = m_nrrd;
    m_nrrd = nullptr;
    if (p) p->deleteLater();
    const QString rec = m_nrrdDir + "/reconstruction";
    const bool ok = status == QProcess::NormalExit && exitCode == 0 && QFileInfo(rec + "/volume.nrrd").isFile() &&
                    (!m_nrrdWithMask || QFileInfo(rec + "/volume_mask.nrrd").isFile());
    if (ok) {
        m_statusLabel->setStyleSheet("");
        m_statusLabel->setText(m_nrrdPrefix + QString("\nNRRD ready (%1 s): %2/volume.nrrd%3")
                                                  .arg(s, 0, 'f', 0).arg(rec, m_nrrdWithMask ? QString(" + volume_mask.nrrd") : QString()));
        LOGI("[nrrd] ready in %.0f s: %s", s, qUtf8Printable(rec));
    } else {
        QString tail;                                          // last lines of the log say what went wrong
        QFile log(m_nrrdDir + "/nrrd_build.log");
        if (log.open(QIODevice::ReadOnly)) {
            const QStringList lines = QString::fromLocal8Bit(log.readAll()).trimmed().split('\n');
            tail = lines.mid(std::max(0, (int)lines.size() - 3)).join('\n');
        }
        m_statusLabel->setStyleSheet("color: red;");
        m_statusLabel->setText(m_nrrdPrefix + QString("\nBuild .nrrd FAILED (%1): see %2/nrrd_build.log\n%3")
                                                  .arg(status == QProcess::CrashExit ? QString("crashed") : QString("exit code %1").arg(exitCode),
                                                       m_nrrdDir, tail));
        LOGI("[nrrd] FAILED (exit code %d)", exitCode);
    }
    updateRecordUi();
}

// Called for every received scan; writes to whichever recording is on.
void ReceiverWindow::logScan(const ScanInfo& i, const QImage& img) {
    auto timingRow = [&](FILE* f) {
        fprintf(f, "%lld,%lld,%lld,%u,%u,%lld,%d,%.1f,%lld,%.1f,%.1f,%ld,%.6f,%.6f",
                (long long)i.frameNumber, (long long)i.t2SteadyNs, (long long)i.t2UtcUs,
                i.pollWindowUs, i.dllCallUs,
                (long long)i.prevDeltaFrame, i.prevDeltaUs, i.deltaUsedUs,
                (long long)i.estScanSteadyNs, (double)i.pollSetHz, (double)i.pollAchHz, m_scansDropped,
                (double)i.resX, (double)i.resY);
    };

    if (!m_recFrames || !m_recIndex) return;

    // Stop before the disk is full (checked every 50 scans).
    if (m_recScans % 50 == 0 && QStorageInfo(m_recDir).bytesAvailable() < 300LL * 1000 * 1000) {
        endSession("disk almost full");
        return;
    }

    const int w = img.width();
    const int h = img.height();
    const qint64 offsetBytes = m_recBytes;
    qint64 size = 0;
    bool ok = true;
    if (i.pixelFormat == PIXEL_FORMAT_GRAY8) {
        std::vector<uchar> row((size_t)w);
        for (int y = 0; y < h && ok; ++y) {
            const uchar* src = img.constScanLine(y);
            for (int x = 0; x < w; ++x) row[(size_t)x] = src[x * 3];
            ok = fwrite(row.data(), 1, (size_t)w, m_recFrames) == (size_t)w;
            size += w;
        }
    } else {
        for (int y = 0; y < h && ok; ++y) {
            ok = fwrite(img.constScanLine(y), 1, (size_t)w * 3, m_recFrames) == (size_t)w * 3;
            size += (qint64)w * 3;
        }
    }
    fflush(m_recFrames);
    if (!ok) {
        endSession("write error");
        return;
    }
    m_recBytes += size;
    ++m_recScans;
    timingRow(m_recIndex);
    fprintf(m_recIndex, ",%d,%d,%u,%lld,%lld\n", w, h, i.pixelFormat, (long long)offsetBytes, (long long)size);
    fflush(m_recIndex);
}

// ---- timing statistics ------------------------------------------------------


void ReceiverWindow::recordDelta(double deltaUs) {
    m_deltaNowUs = deltaUs;
    m_deltaHist.push_back(deltaUs);
    while (m_deltaHist.size() > kDeltaHistory) m_deltaHist.pop_front();
}

double ReceiverWindow::medianDeltaUs() const {
    if (m_deltaHist.empty()) return 0.0;
    std::vector<double> v(m_deltaHist.begin(), m_deltaHist.end());
    const size_t mid = v.size() / 2;
    std::nth_element(v.begin(), v.begin() + mid, v.end());
    double med = v[mid];
    if (v.size() % 2 == 0) {
        const double lower = *std::max_element(v.begin(), v.begin() + mid);
        med = (med + lower) / 2.0;
    }
    return med;
}

void ReceiverWindow::onResetStatsClicked() {
    LOG("[ui] statistics reset");
    m_deltaHist.clear();
    m_dllHist.clear();
    m_deltaNowUs = 0.0;
    m_scansDropped = 0;
    updateTimingLabel();
}

// Min / max / average of a history (empty -> all zero).
static void histStats(const std::deque<double>& h, double& mn, double& mx, double& avg) {
    mn = mx = avg = 0.0;
    if (h.empty()) return;
    mn = mx = h.front();
    double sum = 0.0;
    for (double d : h) {
        mn = std::min(mn, d);
        mx = std::max(mx, d);
        sum += d;
    }
    avg = sum / (double)h.size();
}

void ReceiverWindow::updateTimingLabel() {
    const qint64 nowNs = nowStamp().steadyNs;

    // The panel is an HTML table (label left, value right) as wide as its (fixed-width) label,
    // so the right edge of the values stays where it is when the numbers change.
    QString t = "<table width='100%' cellspacing='0' cellpadding='1'>";
    auto head = [&](const QString& name) {
        t += QString("<tr><td colspan='2' style='padding-top:8px'><b>%1</b></td></tr>").arg(name);
    };
    auto row = [&](const QString& label, const QString& value) {
        t += QString("<tr><td>&nbsp;&nbsp;%1</td><td align='right'>&nbsp;&nbsp;&nbsp;%2</td></tr>")
                 .arg(label, value);
    };
    auto f3 = [](double us) { return QString::number(us / 1000.0, 'f', 3); };

    // ---- scans ----
    QString rate = "&ndash;";
    if (m_arrivals.size() >= 2 && nowNs - m_arrivals.back() < 2000000000LL) {
        const double span = (m_arrivals.back() - m_arrivals.front()) / 1e9;
        if (span > 0.0) rate = QString::number((double)(m_arrivals.size() - 1) / span, 'f', 2) + " /s";
    }
    const char* fmtName = m_pixelFormat == PIXEL_FORMAT_GRAY8  ? "Gray8"
                        : m_pixelFormat == PIXEL_FORMAT_RGB888 ? "RGB888" : "-";
    head("SCANS");
    row(QString("rate (last %1)").arg(kFpsWindow), rate);
    row("frame / dropped", QString("%1 / %2").arg(m_lastFrameNumber).arg(m_scansDropped));
    row("pixel format", fmtName);
    row("last arrival (host UTC)", m_arrivalUtcText);

    // ---- polling on the Windows side ----
    head("POLLING (Windows)");
    const double pollHz = m_pollAchievedHz > 0.0f ? (double)m_pollAchievedHz : (double)m_pollSetHz;
    if (pollHz > 0.0) {
        row("set / achieved", QString("%1 / %2 Hz").arg((double)m_pollSetHz, 0, 'f', 0)
                                                    .arg((double)m_pollAchievedHz, 0, 'f', 1));
        row("delay avg / max", QString("%1 / %2 ms").arg(500.0 / pollHz, 0, 'f', 2).arg(1000.0 / pollHz, 0, 'f', 2));
        row("last scan window", f3(m_pollWindowUs) + " ms");
        double mn, mx, avg;
        histStats(m_dllHist, mn, mx, avg);
        row("DLL call current", f3(m_dllNowUs) + " ms");
        row("DLL call avg / max", QString("%1 / %2 ms").arg(f3(avg), f3(mx)));
    } else {
        row("", "waiting for scans");
    }

    // ---- TCP/IP delay ----
    head(QString("TCP/IP DELAY (last %1, n=%2)").arg(kDeltaHistory).arg(m_deltaHist.size()));
    if (!m_deltaHist.empty()) {
        double mn, mx, avg;
        histStats(m_deltaHist, mn, mx, avg);
        row("current", f3(m_deltaNowUs) + " ms");
        row("min / max", QString("%1 / %2 ms").arg(f3(mn), f3(mx)));
        row("avg / median", QString("%1 / %2 ms").arg(f3(avg), f3(medianDeltaUs())));
    } else {
        row("", "no measurement yet");
    }

    // ---- scan time estimate ----
    head("SCAN TIME = arrival - delay - window/2");
    const char* src = m_deltaSource == 1 ? "previous scan" : m_deltaSource == 2 ? "median" : "none yet";
    row("delay used", QString("%1 ms (%2)").arg(f3(m_deltaUsedUs), src));
    if (m_recActive) {
        head("RECORDING");
        if (m_recWithFrames)
            row("scans / size", QString("%1 / %2 MB").arg(m_recScans).arg(m_recBytes / 1e6, 0, 'f', 1));
        else
            row("frames", "not recorded");
        row("folder", QDir(m_recDir).dirName());
        if (!m_robotText.isEmpty()) row("robot", m_robotText);
    } else if (m_connecting) {
        head("RECORDING");
        row("", "waiting for the robot ...");
    }
    t += "</table>";

    m_timingLabel->setText(t);
}

// ---- networking -----------------------------------------------------------

void ReceiverWindow::onNewConnection() {
    QTcpSocket* incoming = m_server->nextPendingConnection();

    if (m_clientSocket) {
        LOGI("[net] new connection arrived while one already active; closing previous one");
        // Detach our slots first: otherwise the old socket's disconnected()
        // signal would run onClientDisconnected() and tear down the NEW socket.
        m_clientSocket->disconnect(this);
        m_clientSocket->disconnectFromHost();
        m_clientSocket->deleteLater();
    }

    m_clientSocket = incoming;
    m_recvBuffer.clear();
    m_prevFrameNumber = 0;      // a new connection is not a gap in the scan numbers
    m_lastDeltaFrameSeen = 0;
    m_arrivals.clear();

    // TCP_NODELAY: don't let Nagle hold back small writes (the ACKs, the commands).
    m_clientSocket->setSocketOption(QAbstractSocket::LowDelayOption, 1);

    connect(m_clientSocket, &QTcpSocket::readyRead, this, &ReceiverWindow::onReadyRead);
    connect(m_clientSocket, &QTcpSocket::disconnected, this, &ReceiverWindow::onClientDisconnected);

    QString peer = QString("%1:%2").arg(m_clientSocket->peerAddress().toString())
                                    .arg(m_clientSocket->peerPort());
    LOGI("[net] client connected: %s (TCP_NODELAY=%d)", qUtf8Printable(peer),
        m_clientSocket->socketOption(QAbstractSocket::LowDelayOption).toInt());
    m_statusLabel->setText(QString("Connected: %1").arg(peer));
}

void ReceiverWindow::onClientDisconnected() {
    LOGI("[net] client disconnected");
    m_statusLabel->setText("Disconnected. Waiting for connection...");
    if (m_clientSocket) {
        m_clientSocket->deleteLater();
        m_clientSocket = nullptr;
    }
    m_recvBuffer.clear();
}

void ReceiverWindow::onReadyRead() {
    // t2: the very first thing we do. Nothing slow (parsing, image copies,
    // painting) may run before this line.
    const Stamp arrival = nowStamp();

    if (!m_clientSocket) return;
    m_recvBuffer.append(m_clientSocket->readAll());
    tryParseBuffer(arrival);
}

void ReceiverWindow::sendAck(int64_t frameNumber, const Stamp& arrival) {
    if (!m_clientSocket || m_clientSocket->state() != QAbstractSocket::ConnectedState) return;

    const Stamp t3 = nowStamp(); // as late as possible: right before the write
    const int64_t holdUs = (t3.steadyNs - arrival.steadyNs) / 1000; // t3 - t2

    char buf[4 + ACK_HEADER_SIZE];
    const uint32_t totalLen = (uint32_t)ACK_HEADER_SIZE;
    std::memcpy(buf + 0, &totalLen, 4);
    std::memcpy(buf + 4, &ACK_MAGIC, 4);
    std::memcpy(buf + 8, &frameNumber, 8);
    std::memcpy(buf + 16, &holdUs, 8);
    m_clientSocket->write(buf, (qint64)sizeof(buf));
    m_clientSocket->flush(); // on the wire now, not at the next event-loop pass
}

void ReceiverWindow::tryParseBuffer(const Stamp& arrival) {
    // Sanity limit against a corrupted stream running away with memory.
    const uint32_t MAX_REASONABLE = 64u * 1024 * 1024;

    // Pass 1: parse every complete scan in the buffer. Every scan completed
    // by this read gets this read's arrival stamp (t2). Painting is
    // deliberately NOT done in here -- only after the loop, and only for the
    // newest scan.
    const char* base = m_recvBuffer.constData();
    const qint64 bufSize = m_recvBuffer.size();
    qint64 offset = 0;

    bool corrupt = false;
    QImage lastImg;
    qint64 lastFrameNumber = 0;
    float lastResX = 0.0f, lastResY = 0.0f;
    int framesInThisRead = 0;

    while (bufSize - offset >= 4) {
        uint32_t totalLen;
        std::memcpy(&totalLen, base + offset, 4);

        if (totalLen > MAX_REASONABLE || totalLen < (uint32_t)FRAME_HEADER_SIZE) {
            LOGI("[net] totalLen=%u looks corrupt", totalLen);
            corrupt = true;
            break;
        }
        if (bufSize - offset < 4 + (qint64)totalLen) break; // wait for more data

        const char* p = base + offset + 4;

        uint32_t magic;
        std::memcpy(&magic, p, 4); p += 4;
        if (magic != FRAME_MAGIC) {
            LOGI("[net] bad magic 0x%08x", magic);
            corrupt = true;
            break;
        }

        int64_t frameNumber;    std::memcpy(&frameNumber, p, 8);    p += 8;
        int32_t width;          std::memcpy(&width, p, 4);          p += 4;
        int32_t height;         std::memcpy(&height, p, 4);         p += 4;
        uint32_t pixelFormat;   std::memcpy(&pixelFormat, p, 4);    p += 4;
        uint32_t payloadSize;   std::memcpy(&payloadSize, p, 4);    p += 4;
        float resX;             std::memcpy(&resX, p, 4);           p += 4;
        float resY;             std::memcpy(&resY, p, 4);           p += 4;
        uint32_t pollWindowUs;  std::memcpy(&pollWindowUs, p, 4);   p += 4;
        uint32_t dllCallUs;     std::memcpy(&dllCallUs, p, 4);      p += 4;
        float pollSetHz;        std::memcpy(&pollSetHz, p, 4);      p += 4;
        float pollAchHz;        std::memcpy(&pollAchHz, p, 4);      p += 4;
        int64_t prevDeltaFrame; std::memcpy(&prevDeltaFrame, p, 8); p += 8;
        int32_t prevDeltaUs;    std::memcpy(&prevDeltaUs, p, 4);    p += 4;

        const bool formatOk = pixelFormat == PIXEL_FORMAT_GRAY8 || pixelFormat == PIXEL_FORMAT_RGB888;
        const qint64 expectedPayload = formatOk ? (qint64)width * (qint64)height * (qint64)pixelFormat : -1;
        if (!formatOk || width <= 0 || height <= 0 || width > 16384 || height > 16384 ||
            expectedPayload != (qint64)payloadSize ||
            (qint64)totalLen != (qint64)FRAME_HEADER_SIZE + (qint64)payloadSize) {
            LOGI("[net] header mismatch (w=%d h=%d fmt=%u payload=%u expected=%lld totalLen=%u)",
                width, height, pixelFormat, payloadSize, (long long)expectedPayload, totalLen);
            corrupt = true;
            break;
        }

        // 1) Answer right away (t3), before any of the slow work below.
        sendAck(frameNumber, arrival);

        // 2) Image. p now points at the pixels, tightly packed (1 or 3 bytes per
        //    pixel). Row-copy loop; also where the orientation correction happens.
        //    Gray pixels are expanded to RGB so the overlays can use colour.
        QImage img(width, height, QImage::Format_RGB888);
        const uchar* src = reinterpret_cast<const uchar*>(p);
        for (int y = 0; y < height; ++y) {
            const int sy = kRotate180 ? height - 1 - y : y;
            uchar* dst = img.scanLine(y);
            if (pixelFormat == PIXEL_FORMAT_GRAY8) {
                const uchar* srow = src + (size_t)sy * width;
                for (int x = 0; x < width; ++x) {
                    const uchar v = srow[kRotate180 ? width - 1 - x : x];
                    dst[x * 3 + 0] = v;
                    dst[x * 3 + 1] = v;
                    dst[x * 3 + 2] = v;
                }
            } else {
                const uchar* srow = src + (size_t)sy * width * 3;
                for (int x = 0; x < width; ++x) {
                    const uchar* s = srow + (size_t)(kRotate180 ? width - 1 - x : x) * 3;
                    dst[x * 3 + 0] = s[0];
                    dst[x * 3 + 1] = s[1];
                    dst[x * 3 + 2] = s[2];
                }
            }
        }

        // 3) Timing bookkeeping.
        if (m_prevFrameNumber > 0 && frameNumber > m_prevFrameNumber + 1) {
            m_scansDropped += (long)(frameNumber - m_prevFrameNumber - 1);
        }
        m_prevFrameNumber = frameNumber;

        m_arrivals.push_back(arrival.steadyNs);
        while (m_arrivals.size() > kFpsWindow) m_arrivals.pop_front();

        // The sender reports the TCP/IP delay it measured on an EARLIER scan.
        // Take each measurement into the statistics once.
        if (prevDeltaFrame > 0 && prevDeltaFrame != m_lastDeltaFrameSeen) {
            m_lastDeltaFrameSeen = prevDeltaFrame;
            recordDelta((double)prevDeltaUs);
        }

        // Delay to subtract: the previous scan's measurement; if there is none,
        // the median of what we have; otherwise nothing.
        double deltaUsed = 0.0;
        int deltaSource = 0;
        if (prevDeltaFrame > 0) {
            deltaUsed = (double)prevDeltaUs;
            deltaSource = 1;
        } else if (!m_deltaHist.empty()) {
            deltaUsed = medianDeltaUs();
            deltaSource = 2;
        }
        // Estimated moment the probe produced this scan, on the host steady clock:
        // the scan appeared somewhere inside the poll window; use its middle.
        const qint64 scanTimeSteadyNs = arrival.steadyNs
                                      - (qint64)std::llround(deltaUsed * 1000.0)
                                      - (qint64)pollWindowUs * 500;

        m_deltaUsedUs = deltaUsed;
        m_deltaSource = deltaSource;
        m_pixelFormat = pixelFormat;
        m_pollWindowUs = pollWindowUs;
        m_dllNowUs = (double)dllCallUs;
        m_dllHist.push_back(m_dllNowUs);
        while (m_dllHist.size() > kDeltaHistory) m_dllHist.pop_front();
        m_pollSetHz = pollSetHz;
        m_pollAchievedHz = pollAchHz;

        // 4) Hand the scan (with its host-side time) to whoever needs it, e.g.
        //    the future pose-matching code; log it.
        emit scanReady(frameNumber, scanTimeSteadyNs, arrival.steadyNs, arrival.utcUs,
                       deltaUsed, resX, resY, img);

        LOG("scan #%lld  %s %dx%d", (long long)frameNumber,
            pixelFormat == PIXEL_FORMAT_GRAY8 ? "Gray8" : "RGB888", width, height);
        LOG("  delay %.3f ms (%s) | poll window %.3f ms | scan time = t2 - %.3f ms",
            deltaUsed / 1000.0,
            deltaSource == 1 ? "previous scan" : deltaSource == 2 ? "median" : "none",
            pollWindowUs / 1000.0, (double)(arrival.steadyNs - scanTimeSteadyNs) / 1e6);

        ScanInfo info;
        info.frameNumber = frameNumber;
        info.t2SteadyNs = arrival.steadyNs;
        info.t2UtcUs = arrival.utcUs;
        info.estScanSteadyNs = scanTimeSteadyNs;
        info.pollWindowUs = pollWindowUs;
        info.dllCallUs = dllCallUs;
        info.prevDeltaFrame = prevDeltaFrame;
        info.prevDeltaUs = prevDeltaUs;
        info.deltaUsedUs = deltaUsed;
        info.pollSetHz = pollSetHz;
        info.pollAchHz = pollAchHz;
        info.resX = resX;
        info.resY = resY;
        info.pixelFormat = pixelFormat;
        logScan(info, img);

        lastImg = img;
        lastFrameNumber = frameNumber;
        lastResX = resX;
        lastResY = resY;
        framesInThisRead++;

        m_framesReceived++;
        m_bytesReceivedSinceReport += 4 + (qint64)totalLen;
        offset += 4 + (qint64)totalLen;
    }

    // Drop consumed bytes once per read instead of once per scan.
    if (corrupt) {
        LOGI("[net] dropping connection");
        if (m_clientSocket) m_clientSocket->disconnectFromHost();
        m_recvBuffer.clear();
    } else if (offset > 0) {
        m_recvBuffer.remove(0, (int)offset);
    }

    if (framesInThisRead == 0) return;
    if (framesInThisRead > 1) {
        LOG("  (%d scans completed in one read; displaying only the newest)", framesInThisRead);
    }

    // Pass 2: display (the slow part), after everything above is done.
    m_lastImage = lastImg;
    m_lastFrameNumber = lastFrameNumber;
    m_resX = lastResX;
    m_resY = lastResY;
    refreshDisplay();
    submitToSegmenter();

    // The HOST arrival time (the single source of truth), shown in the panel.
    m_arrivalUtcText = QDateTime::fromMSecsSinceEpoch(arrival.utcUs / 1000, Qt::UTC).toString("HH:mm:ss.zzz");

    updateTimingLabel();

    const qint64 dtNs = arrival.steadyNs - m_lastReportNs;
    if (dtNs >= 1000000000LL) {
        const double dtSec = dtNs / 1e9;
        const double fps = m_framesReceived / dtSec;
        const double mbps = (m_bytesReceivedSinceReport / 1024.0 / 1024.0) / dtSec;
        LOG("[recv] ---- 1 s summary: scan #%lld | %.2f scans/s | %.2f MB/s ----",
            (long long)lastFrameNumber, fps, mbps);
        m_lastReportNs = arrival.steadyNs;
        m_framesReceived = 0;
        m_bytesReceivedSinceReport = 0;
    }
}
