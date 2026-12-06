// receiverwindow.h

#pragma once

#include <QMainWindow>
#include <QLabel>
#include <QPushButton>
#include <QCheckBox>
#include <QLineEdit>
#include <QToolButton>
#include <QProcess>
#include <QString>
#include <QDoubleSpinBox>
#include <QTcpServer>
#include <QTcpSocket>
#include <QTimer>
#include <QByteArray>
#include <QImage>
#include <cstdint>
#include <cstdio>
#include <deque>

// Settings read from config.ini (main_receiver.cpp). Relative paths are already resolved.
struct ReceiverConfig {
    quint16 port = 5555;
    QString dataDir;        // sessions go to <dataDir>/<UTC time>[_label]/
    QString loggerPath;     // franka_logger executable
    QString loggerConfig;   // optional --config for it (empty = the logger finds its own)
    QString python;         // interpreter for the 3D view, the segmentation worker and the .nrrd build
    QString liveView;       // live_view.py
    QString segmentScript;  // segmentation/segment.py, started with --worker by the 'Segmentation' tick
    QString offlineView;    // visualizer/offline_view.py, run after a recording by the 'Build .nrrd' tick
};

class ReceiverWindow : public QMainWindow {
    Q_OBJECT
public:
    explicit ReceiverWindow(const ReceiverConfig& cfg, QWidget* parent = nullptr);
    static void setVerbose(bool on);
    ~ReceiverWindow() override;

signals:
    // Emitted once per received scan.
    //
    //  scanTimeSteadyNs : estimate of the moment the probe produced this scan,
    //                     on the HOST's std::chrono::steady_clock (CLOCK_MONOTONIC)
    //                     = arrival - TCP/IP delay - poll window / 2.
    //                     Use THIS to look up the robot pose (stamp the poses
    //                     with steady_clock on the same host). It does not yet
    //                     include the probe/SDK latency inside the device.
    //  arrivalSteadyNs  : t2, when the bytes of the scan were read (steady_clock)
    //  arrivalUtcUs     : the same instant on the host wall clock, microseconds
    //  deltaUsedUs      : the TCP/IP delay that was subtracted: the one measured
    //                     on the previous scan, else the median of the history,
    //                     else 0
    //  resX/resYmmPerPx : pixel size reported by the SDK for this scan (0 = unknown)
    //  image            : orientation-corrected (same as displayed), no overlays
    void scanReady(qint64 frameNumber, qint64 scanTimeSteadyNs, qint64 arrivalSteadyNs,
                   qint64 arrivalUtcUs, double deltaUsedUs,
                   float resXmmPerPx, float resYmmPerPx, const QImage& image);

private slots:
    void onNewConnection();
    void onReadyRead();
    void onClientDisconnected();
    void onRunClicked();
    void onFreezeClicked();
    void onStopClicked();
    void onRecordToggled(bool on);
    void onLoggerOutput();
    void onLoggerFinished(int exitCode, QProcess::ExitStatus status);
    void onLoggerError(QProcess::ProcessError err);
    void onConnectTimeout();
    void onView3dClicked();
    void onSegToggled(bool on);
    void onSegOutput();
    void onSegStderr();
    void onSegFinished(int exitCode, QProcess::ExitStatus status);
    void onNrrdFinished(int exitCode, QProcess::ExitStatus status);
    void updateNrrdStatus();
    void onCalibToggled(bool open);
    void onQuitClicked();
    void onCrosshairToggled(bool on);
    void onZCalToggled(bool on);
    void onYCalToggled(bool on);
    void onCircleToggled(bool on);
    void onAxesToggled(bool on);
    void onCrosshairPosChanged();
    void onScreenshotClicked();
    void onResetStatsClicked();
    void updateTimingLabel();

private:
    struct Stamp {
        qint64 steadyNs; // std::chrono::steady_clock
        qint64 utcUs;    // wall clock, microseconds since the Unix epoch
    };
    static Stamp nowStamp();
    static bool validRes(double mmPerPx);
    static constexpr int kConnectTimeoutMs = 8000;

    void tryParseBuffer(const Stamp& arrival);
    void sendCommand(uint8_t commandId, const char* label);
    // Answers a scan immediately: t3 = now, hold = t3 - t2.
    void sendAck(int64_t frameNumber, const Stamp& arrival);

    // ---- timing statistics ----
    void recordDelta(double deltaUs);
    double medianDeltaUs() const;

    // Everything known about one received scan, for the recordings.
    struct ScanInfo {
        qint64 frameNumber;
        qint64 t2SteadyNs, t2UtcUs;
        qint64 estScanSteadyNs;
        uint32_t pollWindowUs, dllCallUs;
        qint64 prevDeltaFrame;
        int32_t prevDeltaUs;
        double deltaUsedUs;
        float pollSetHz, pollAchHz;
        float resX, resY;
        uint32_t pixelFormat;
    };

    // ---- recording: nothing is written unless Record is on ----
    //
    // "Record" creates a session folder   <dataDir>/<UTC time>[_label]/
    //     frames.bin    pixels of all scans one after another, in the orientation shown
    //                   on screen (rotated as the display, no overlays), row-major,
    //                   1 byte/px (Gray8) or 3 bytes/px (RGB888)
    //     scans.csv     timing columns of every scan, plus width, height, pixel format and the
    //                   byte offset/size of the scan in frames.bin
    //     session.txt   a short description of the format
    //     session_info.ini  values the later programs need (crosshair/TCP depth, ...)
    //     pose_*.csv    robot poses, written by franka_logger if 'Robot pose' is ticked
    //
    // What is recorded is chosen with two check boxes, 'Robot pose' and 'Ultrasound frames' (both empty at
    // start; Record is greyed out until at least one is ticked; they are locked while recording):
    //   frames only : frames.bin, scans.csv, session.txt, session_info.ini
    //   poses only  : pose_*.csv (franka_logger), session.txt, session_info.ini; no sender needed
    //   both        : everything
    //
    // With 'Robot pose' ticked, franka_logger is started first (QProcess, --out <folder>) and the
    // scans are recorded only after it printed "connected to ..."; if it cannot connect within
    // kConnectTimeoutMs nothing is recorded and the reason is shown.
    void beginSession();
    void openSessionFiles();                     // frames.bin, scans.csv, ... ; starts the recording
    void abortStart(const QString& why);         // logger did not connect: remove the folder
    void endSession(const QString& reason);      // stops the recording and the logger
    void stopRecording(const QString& reason);   // closes the files
    QString stopLogger();                        // returns a one-line summary
    void logScan(const ScanInfo& info, const QImage& img);
    void updateRecordUi();

    // Segmentation preview ('Segmentation' tick): segmentation/segment.py --worker runs as a child process, gets
    // every scan it has time for and answers with the lumen mask, which is shown next to the live image.
    void startSegWorker();
    void stopSegWorker();
    void failSeg(const QString& why);        // stops the worker, unticks 'Segmentation', shows why (red)
    void submitToSegmenter();
    void showMask();
    // 'Build .nrrd': after a recording that had frames + poses, offline_view.py builds volume.nrrd in the background.
    void maybeBuildNrrd();

    // Pixel size of the newest frame as reported by the SDK (mm/px), or 0 if
    // none / invalid. Everything in mm is derived from these.
    double mmPerPxY() const;
    double mmPerPxX() const;
    // m_lastImage plus the overlays that are toggled on. This is what is shown
    // and what the Screenshot button saves.
    QImage renderDisplayImage() const;
    // Shows renderDisplayImage() in the label and refreshes the readout.
    void refreshDisplay();
    void updateInfoLabel();

    // ---- overlays, all drawn directly into the pixels of `img` (RGB888) ----
    // boundaryRow is the crosshair (TCP) position: the boundary between rows
    // boundaryRow-1 and boundaryRow.
    //
    // Crosshair: vertical line through the horizontal center (2 px if the
    // width is even, 1 px if odd, so it is exactly centered) and a horizontal
    // line 2 px thick centered on the boundary (clipped to the image).
    static void drawCrosshair(QImage& img, int boundaryRow);
    // Z calibration: horizontal ticks (2 px thick, 50 px long, centered on the
    // vertical axis) every 5 mm of depth, measured from originMm (the TCP
    // depth). Ticks that would fall on the top or bottom edge are skipped.
    static void drawZCalibration(QImage& img, double originMm, double mmPerPxY);
    // Y calibration: vertical ticks (2 px thick, 50 px long, centered on the
    // horizontal crosshair line at originMm) every 5 mm to the left/right of
    // the image center. Ticks on the left/right edge are skipped.
    static void drawYCalibration(QImage& img, double originMm, double mmPerPxX, double mmPerPxY);
    // Filled circle, d = 6 px, centered on the crosshair's center.
    static void drawCircle(QImage& img, int boundaryRow);
    // Red ring (outer diameter 16 px, 2 px thick), centered on the crosshair's
    // center: the X axis of the flange frame, pointing out of the screen.
    static void drawRing(QImage& img, int boundaryRow);
    // Flange coordinate axes with the crosshair's center as origin: Z (blue)
    // 100 px pointing down, Y (green) 100 px pointing left, both with 3 px
    // shafts and arrow heads; X (red) as ring with a centre dot.
    static void drawAxes(QImage& img, int boundaryRow);

    QTcpServer* m_server;
    QTcpSocket* m_clientSocket = nullptr;
    QByteArray m_recvBuffer;

    QLabel* m_imageLabel;
    QWidget* m_maskPanel;            // the segmented image, only visible with 'Segmentation' ticked
    QLabel* m_maskLabel;
    QLabel* m_maskInfo;
    QCheckBox* m_segCheck;           // live segmentation preview (can be changed before Record, greyed while recording)
    QCheckBox* m_nrrdCheck;          // build volume.nrrd (+ volume_mask.nrrd with segmentation) after Record
    QLabel* m_statusLabel;
    QLabel* m_infoLabel;
    QLabel* m_timingLabel;
    QPushButton* m_runButton;
    QPushButton* m_freezeButton;
    QPushButton* m_stopButton;
    QPushButton* m_recordButton;     // session recording (pixels + timing [+ robot poses])
    QCheckBox* m_robotCheck;         // record the robot poses (starts franka_logger)
    QCheckBox* m_framesCheck;        // record the ultrasound frames (frames.bin + scans.csv)
    QLineEdit* m_labelEdit;          // optional label appended to the session folder name
    QPushButton* m_view3dButton;     // opens live_view.py
    QToolButton* m_calibToggle;      // shows / hides the calibration tools
    QWidget* m_calibBox;
    QPushButton* m_quitButton;
    QPushButton* m_crosshairButton;
    QPushButton* m_zCalButton;
    QPushButton* m_yCalButton;
    QPushButton* m_circleButton;
    QPushButton* m_axesButton;
    QPushButton* m_screenshotButton;
    QPushButton* m_resetStatsButton;
    QDoubleSpinBox* m_posSpin; // crosshair (TCP) depth, mm from the top of the image
    QTimer* m_timingTimer;

    // Newest frame (orientation-corrected, no overlays) and its metadata.
    QImage m_lastImage;
    qint64 m_lastFrameNumber = 0;
    float m_resX = 0.0f; // SDK pixel size of the newest frame, mm/px (0 = unknown)
    float m_resY = 0.0f;

    // ---- per-connection / per-scan timing state ----
    qint64 m_prevFrameNumber = 0;     // for counting gaps (dropped scans)
    long m_scansDropped = 0;
    std::deque<qint64> m_arrivals;    // steady ns of the last few scans (dynamic fps)
    uint32_t m_pixelFormat = 0;
    uint32_t m_pollWindowUs = 0;
    std::deque<double> m_dllHist;     // DLL call durations (us), last kDeltaHistory scans
    double m_dllNowUs = 0.0;
    QString m_arrivalUtcText = "--:--:--.---";
    float m_pollSetHz = 0.0f;
    float m_pollAchievedHz = 0.0f;
    double m_deltaUsedUs = 0.0;
    int m_deltaSource = 0;            // 0 none, 1 previous scan, 2 median of history

    // TCP/IP delay history (last kDeltaHistory measurements).
    std::deque<double> m_deltaHist;
    qint64 m_lastDeltaFrameSeen = 0;
    double m_deltaNowUs = 0.0;

    ReceiverConfig m_cfg;
    QProcess* m_logger = nullptr;
    QTimer* m_connectTimer = nullptr;
    bool m_connecting = false;        // waiting for the logger to connect to the robot
    bool m_stoppingLogger = false;
    bool m_loggerLost = false;        // the logger died during the recording
    QString m_loggerLastLines;        // last output of the logger, for error messages
    QString m_loggerPartial;          // incomplete last line
    QString m_robotText;              // one-line robot status shown in the panel
    bool m_recActive = false;         // a recording is running (frames and/or poses)
    bool m_recWithFrames = false;     // what the running recording contains (set when it starts)
    bool m_recWithRobot = false;
    FILE* m_recFrames = nullptr;      // frames.bin of the running recording (only with frames)
    FILE* m_recIndex = nullptr;       // scans.csv of the running recording
    QString m_recDir;
    bool m_recSegment = false;        // 'Segmentation' was ticked when the recording started
    bool m_recNrrd = false;           // build the .nrrd when the recording ends

    QProcess* m_seg = nullptr;        // segment.py --worker
    QByteArray m_segBuf;              // answers of the worker (binary) not yet complete
    QString m_segErrPartial;          // incomplete last line of its stderr
    QString m_segLastLines;           // last stderr lines, for error messages
    QString m_segParams;              // parameters the worker reported with READY (also written to session_info.ini)
    bool m_segReady = false;
    bool m_segBusy = false;           // a scan is being segmented: newer scans are skipped until the answer arrives
    QImage m_mask;                    // newest mask (Gray8, 255 = lumen)
    qint64 m_maskFrame = 0;
    double m_segMs = 0.0;
    long m_segDone = 0, m_segArrived = 0, m_segErrors = 0;

    QProcess* m_nrrd = nullptr;       // offline_view.py while it builds; Record is blocked meanwhile
    QTimer* m_nrrdTimer = nullptr;
    qint64 m_nrrdStartNs = 0;
    QString m_nrrdDir, m_nrrdPrefix;
    bool m_nrrdWithMask = false;
    qint64 m_recBytes = 0;
    long m_recScans = 0;


    long m_framesReceived = 0;
    qint64 m_lastReportNs = 0; // steady clock
    qint64 m_bytesReceivedSinceReport = 0;
};
