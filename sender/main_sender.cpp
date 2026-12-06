// main_sender.cpp
//
// Runs in the Windows VM. A dedicated poll thread polls the SDK image buffer
// at a high, fixed rate (poll_rate_hz), detects NEW scans by comparing the
// buffer with the previous one, and hands every new scan to the Qt thread,
// which sends it to the Ubuntu host. The host answers every scan with a tiny
// ACK; from it the sender measures the TCP/IP delay and reports it in the
// header of the NEXT scan (see frame_protocol.h for the timing model).
//
// Threads:
//   poll thread : owns ALL SDK/DLL calls (init, return_pixel_values, resolution,
//                 Run/Freeze/Stop, shutdown), so the DLL is never touched from
//                 two threads. Spins on the monotonic clock between polls
//                 (uses one vCPU at 100%).
//   Qt thread   : socket I/O, ACK handling, commands (forwarded to the poll thread).
//
// Build (same folder as usgfw2capture.h/.cpp and frame_protocol.h; usgfw2wrapper.dll stays in the sender folder):
//   qmake frame_sender.pro
//   mingw32-make
//
// Run:
//   release/frame_sender.exe <host_ip> <port> [dll_path] [poll_rate_hz] [--verbose]
//   e.g. release/frame_sender.exe <host_ip> 5555 usgfw2wrapper.dll 200

#include <QCoreApplication>
#include <QTcpSocket>
#include <QTimer>
#include <QThread>
#include <QMutex>
#include <QMutexLocker>
#include <QDebug>
#include <QDir>
#include <QFileInfo>
#include <atomic>
#include <cstring>
#include <deque>
#include <functional>
#include <map>
#include <vector>
#include <windows.h>
#include "usgfw2capture.h"
#include "frame_protocol.h"

// --verbose: per-scan / per-second diagnostics on the console. Off by default: printing from the
// poll loop adds noise to exactly the timings that are being measured.
bool g_verbose = false;

// ---- clocks ---------------------------------------------------------------

// Monotonic clock in ns (QueryPerformanceCounter: ~100 ns resolution, never
// jumps). All intervals (t4 - t1, poll windows) are measured with this.
static int64_t monoNowNs() {
    static const int64_t freq = [] {
        LARGE_INTEGER f;
        QueryPerformanceFrequency(&f);
        return (int64_t)f.QuadPart;
    }();
    LARGE_INTEGER c;
    QueryPerformanceCounter(&c);
    const int64_t q = (int64_t)c.QuadPart / freq;
    const int64_t r = (int64_t)c.QuadPart % freq;
    return q * 1000000000LL + r * 1000000000LL / freq;
}

// ---- one detected scan, as handed from the poll thread to the Qt thread ----

struct Scan {
    int64_t  frameNumber = 0;
    int64_t  t1MonoNs = 0;     // detection time, VM monotonic clock
    uint32_t pollWindowUs = 0; // previous poll -> detecting poll
    uint32_t dllCallUs = 0;    // duration of return_pixel_values() in the detecting poll
    float    resX = 0.0f, resY = 0.0f;
    float    pollSetHz = 0.0f, pollAchievedHz = 0.0f;
    int32_t  width = 0, height = 0;
    uint32_t pixelFormat = PIXEL_FORMAT_GRAY8;
    QByteArray pixels;         // width*height*pixelFormat bytes
};

// Converts the SDK buffer (w*h*4 uint32, BGRA per pixel) to tightly packed
// bytes: 1 byte/px if every pixel is gray (R == G == B), otherwise RGB888.
static void packScan(const std::vector<uint32_t>& raw, int w, int h, Scan& s) {
    const size_t nPix = (size_t)w * h;
    const uint32_t* p = raw.data();

    bool gray = true;
    for (size_t i = 0; i < nPix; ++i) {
        const uint32_t b = p[4 * i + 0] & 0xFF;
        const uint32_t g = p[4 * i + 1] & 0xFF;
        const uint32_t r = p[4 * i + 2] & 0xFF;
        if (b != g || g != r) { gray = false; break; }
    }

    if (gray) {
        s.pixelFormat = PIXEL_FORMAT_GRAY8;
        s.pixels.resize((int)nPix);
        uchar* d = reinterpret_cast<uchar*>(s.pixels.data());
        for (size_t i = 0; i < nPix; ++i) d[i] = (uchar)(p[4 * i] & 0xFF);
    } else {
        s.pixelFormat = PIXEL_FORMAT_RGB888;
        s.pixels.resize((int)(nPix * 3));
        uchar* d = reinterpret_cast<uchar*>(s.pixels.data());
        for (size_t i = 0; i < nPix; ++i) {
            d[3 * i + 0] = (uchar)(p[4 * i + 2] & 0xFF); // R
            d[3 * i + 1] = (uchar)(p[4 * i + 1] & 0xFF); // G
            d[3 * i + 2] = (uchar)(p[4 * i + 0] & 0xFF); // B
        }
    }
}

// ---- poll thread -----------------------------------------------------------

class ScanPoller : public QThread {
public:
    ScanPoller(const QString& dllPath, int w, int h, int warmupMs, double pollHz,
               std::function<void()> onScan, std::function<void(QString)> onInitFailed)
        : m_dllPath(dllPath), m_w(w), m_h(h), m_warmupMs(warmupMs), m_pollHz(pollHz),
          m_onScan(std::move(onScan)), m_onInitFailed(std::move(onInitFailed)) {
        m_achievedHz = (float)pollHz;
    }
    ~ScanPoller() override { requestStop(); wait(); }

    void requestStop() { m_stop = true; }
    // True while a host is connected; scans are only built and queued then.
    void setSending(bool on) { m_sending = on; }
    // Run/Freeze/Stop are executed on the poll thread (it owns the DLL).
    void post(CommandId c) { QMutexLocker l(&m_mu); m_cmds.push_back(c); }
    std::deque<Scan> takeScans() {
        QMutexLocker l(&m_mu);
        std::deque<Scan> out;
        out.swap(m_scans);
        return out;
    }
    float setHz() const { return (float)m_pollHz; }

protected:
    void run() override {
        Usgfw2Capture capture; // created, used and destroyed on this thread only
        if (!capture.init(m_dllPath.toStdString(), m_w, m_h, m_warmupMs)) {
            m_onInitFailed(QString::fromStdString(capture.lastError()));
            return;
        }

        const size_t nVals = (size_t)m_w * m_h * 4;
        const size_t nBytes = nVals * sizeof(uint32_t);
        std::vector<uint32_t> prev(nVals, 0);

        const int64_t periodNs = (int64_t)(1e9 / m_pollHz);
        qInfo().noquote() << QString("[poll] polling at %1 Hz (period %2 us)")
                                 .arg(m_pollHz).arg(periodNs / 1000.0, 0, 'f', 1);

        int64_t lastPollNs = monoNowNs() - periodNs; // first window = one nominal period
        int64_t next = monoNowNs() + periodNs;
        int64_t frameNumber = 0;

        // statistics for the once-per-second log line
        int64_t statStartNs = monoNowNs();
        long polls = 0, scansInWindow = 0;
        double callSumMs = 0.0, maxIntervalMs = 0.0;

        while (!m_stop) {
            drainCommands(capture);

            // Wait for the next poll slot. Spinning (instead of sleeping) keeps
            // the poll spacing accurate regardless of the Windows timer tick.
            int64_t now = monoNowNs();
            while (now < next && !m_stop) {
                QThread::yieldCurrentThread();
                now = monoNowNs();
            }
            if (m_stop) break;
            next += periodNs;
            if (next <= now) next = now + periodNs; // fell behind: skip slots, no burst

            // ---- one poll ----
            const int64_t callStart = monoNowNs();
            if (!capture.readRaw()) continue;
            const int64_t t1Mono = monoNowNs();  // right after the DLL returned

            const std::vector<uint32_t>& raw = capture.raw();
            // memcmp stops at the first differing byte, so a changed buffer is
            // detected early; an unchanged one is compared completely.
            const bool changed = std::memcmp(raw.data(), prev.data(), nBytes) != 0;
            const int64_t windowNs = t1Mono - lastPollNs;
            lastPollNs = t1Mono;

            ++polls;
            callSumMs += (t1Mono - callStart) / 1e6;
            maxIntervalMs = std::max(maxIntervalMs, windowNs / 1e6);

            if (changed) {
                ++frameNumber;
                ++scansInWindow;
                uint32_t format = 0;
                if (m_sending) {
                    capture.refreshResolution(); // keep the scale in step with the scan settings
                    Scan s;
                    s.frameNumber = frameNumber;
                    s.t1MonoNs = t1Mono;
                    s.pollWindowUs = (uint32_t)std::min<int64_t>(windowNs / 1000, 0xFFFFFFFFLL);
                    s.resX = capture.resolutionXmmPerPixel();
                    s.resY = capture.resolutionYmmPerPixel();
                    s.dllCallUs = (uint32_t)std::min<int64_t>((t1Mono - callStart) / 1000, 0xFFFFFFFFLL);
                    s.pollSetHz = (float)m_pollHz;
                    s.pollAchievedHz = m_achievedHz;
                    s.width = m_w;
                    s.height = m_h;
                    packScan(raw, m_w, m_h, s);
                    format = s.pixelFormat;
                    {
                        QMutexLocker l(&m_mu);
                        m_scans.push_back(std::move(s));
                    }
                    m_onScan(); // wake the Qt thread
                }

                // Diagnostics (after the scan has been handed over, so they add
                // no delay): how much of the buffer changed. A small fraction
                // would mean we caught the SDK in the middle of an update.
                size_t diff = 0;
                if (g_verbose)      // the count only feeds the message below: skip the work when quiet
                    for (size_t i = 0; i < nVals; ++i) diff += (raw[i] != prev[i]);
                std::memcpy(prev.data(), raw.data(), nBytes);
                if (g_verbose)
                    qInfo().noquote() << QString("scan #%1  poll window %2 ms | DLL call %3 ms | %4 % of buffer changed | %5")
                                         .arg(frameNumber)
                                         .arg(windowNs / 1e6, 0, 'f', 2)
                                         .arg((t1Mono - callStart) / 1e6, 0, 'f', 3)
                                         .arg(100.0 * diff / (double)nVals, 0, 'f', 1)
                                         .arg(!m_sending ? "not sent (no host)"
                                              : format == PIXEL_FORMAT_GRAY8 ? "Gray8" : "RGB888");
            }

            if (t1Mono - statStartNs >= 1000000000LL) {
                const double secs = (t1Mono - statStartNs) / 1e9;
                m_achievedHz = (float)(polls / secs);
                if (g_verbose)
                qInfo().noquote() << QString("[poll] last second: %1 Hz achieved (set %2) | max interval %3 ms | "
                                             "mean DLL call %4 ms | scans %5")
                                         .arg(polls / secs, 0, 'f', 1).arg(m_pollHz)
                                         .arg(maxIntervalMs, 0, 'f', 2)
                                         .arg(polls ? callSumMs / polls : 0.0, 0, 'f', 3)
                                         .arg(scansInWindow);
                statStartNs = t1Mono;
                polls = 0;
                scansInWindow = 0;
                callSumMs = 0.0;
                maxIntervalMs = 0.0;
            }
        }

        capture.shutdown(); // Freeze/Stop/Close_and_release + FreeLibrary, on the owning thread
    }

private:
    void drainCommands(Usgfw2Capture& capture) {
        std::deque<CommandId> cmds;
        {
            QMutexLocker l(&m_mu);
            cmds.swap(m_cmds);
        }
        for (CommandId c : cmds) {
            switch (c) {
                case CommandId::Run:    capture.run();    break;
                case CommandId::Freeze: capture.freeze(); break;
                case CommandId::Stop:   capture.stop();   break;
                default: break;
            }
        }
    }

    QString m_dllPath;
    int m_w, m_h, m_warmupMs;
    double m_pollHz;
    std::function<void()> m_onScan;
    std::function<void(QString)> m_onInitFailed;

    std::atomic<bool> m_stop{false};
    std::atomic<bool> m_sending{false};
    std::atomic<float> m_achievedHz{0.0f};

    QMutex m_mu;
    std::deque<Scan> m_scans;
    std::deque<CommandId> m_cmds;
};

// ---- Qt thread: sockets, ACKs, commands --------------------------------------

class FrameSender : public QObject {
    Q_OBJECT
public:
    FrameSender(const QString& host, quint16 port, const QString& dllPath,
                double pollHz, QObject* parent = nullptr)
        : QObject(parent), m_host(host), m_port(port)
    {
        m_socket = new QTcpSocket(this);
        connect(m_socket, &QTcpSocket::connected, this, &FrameSender::onConnected);
        connect(m_socket, &QTcpSocket::disconnected, this, &FrameSender::onDisconnected);
        connect(m_socket, &QTcpSocket::errorOccurred, this, &FrameSender::onSocketError);
        connect(m_socket, &QTcpSocket::readyRead, this, &FrameSender::onSocketReadyRead);

        m_poller = new ScanPoller(
            dllPath, 512, 512, 800, pollHz,
            [this] { QMetaObject::invokeMethod(this, [this] { onScansAvailable(); }, Qt::QueuedConnection); },
            [this](QString msg) { QMetaObject::invokeMethod(this, [this, msg] { onCaptureInitFailed(msg); }, Qt::QueuedConnection); });

        m_reconnectTimer = new QTimer(this);
        connect(m_reconnectTimer, &QTimer::timeout, this, &FrameSender::tryConnect);
        m_reconnectTimer->start(2000);

        tryConnect();
    }

    ~FrameSender() override { delete m_poller; }

private slots:
    void tryConnect() {
        if (m_socket->state() == QAbstractSocket::UnconnectedState) {
            qInfo().noquote() << QString("[net] connecting to %1:%2 ...").arg(m_host).arg(m_port);
            m_socket->connectToHost(m_host, m_port);
        }
    }

    void onConnected() {
        // TCP_NODELAY: send segments immediately instead of letting Nagle's
        // algorithm hold back the tail of a write while waiting for ACKs.
        m_socket->setSocketOption(QAbstractSocket::LowDelayOption, 1);
        qInfo().noquote() << QString("[net] connected (TCP_NODELAY=%1). Polling starts.")
                                 .arg(m_socket->socketOption(QAbstractSocket::LowDelayOption).toInt());

        // Fresh connection: forget everything that belonged to the old one.
        m_ctrlBuffer.clear();
        m_inFlight.clear();
        m_lastDeltaFrame = 0;
        m_lastDeltaUs = 0;

        if (!m_pollerStarted) {
            m_poller->start(); // the poll thread initialises the DLL itself
            m_pollerStarted = true;
        }
        m_poller->setSending(true);
    }

    void onDisconnected() {
        qWarning().noquote() << "[net] disconnected. Will retry.";
        m_poller->setSending(false);
        m_inFlight.clear();
    }

    void onSocketError(QAbstractSocket::SocketError err) {
        qWarning().noquote() << QString("[net] socket error: %1 (%2)")
                                     .arg(m_socket->errorString()).arg((int)err);
    }

    void onCaptureInitFailed(QString msg) {
        qWarning().noquote() << QString("[capture] init FAILED: %1").arg(msg);
        QCoreApplication::exit(1);
    }

    // Sends every scan the poll thread has queued since the last call.
    void onScansAvailable() {
        std::deque<Scan> scans = m_poller->takeScans();
        for (const Scan& s : scans) sendScan(s);
    }

    void onSocketReadyRead() {
        // t4: the very first thing, before any parsing.
        const int64_t t4Mono = monoNowNs();

        m_ctrlBuffer.append(m_socket->readAll());

        while (true) {
            if (m_ctrlBuffer.size() < 4) return;

            uint32_t totalLen;
            std::memcpy(&totalLen, m_ctrlBuffer.constData(), 4);

            const uint32_t MAX_REASONABLE = 4096; // ACKs and commands are tiny
            if (totalLen > MAX_REASONABLE) {
                qWarning().noquote() << QString("[ctrl] totalLen=%1 looks corrupt, ignoring buffer")
                                             .arg(totalLen);
                m_ctrlBuffer.clear();
                return;
            }
            if ((uint32_t)m_ctrlBuffer.size() < 4 + totalLen) return; // wait for more

            const char* p = m_ctrlBuffer.constData() + 4;
            uint32_t magic = 0;
            if (totalLen >= 4) std::memcpy(&magic, p, 4);

            if (magic == ACK_MAGIC && totalLen == (uint32_t)ACK_HEADER_SIZE) {
                handleAck(p + 4, t4Mono);
            } else if (magic == COMMAND_MAGIC && totalLen == (uint32_t)COMMAND_HEADER_SIZE) {
                handleCommand((CommandId)(uint8_t)p[4]);
            } else {
                qWarning().noquote() << QString("[ctrl] unexpected message (magic=0x%1 len=%2), ignoring")
                                             .arg(magic, 0, 16).arg(totalLen);
            }

            m_ctrlBuffer.remove(0, 4 + (int)totalLen);
        }
    }

public slots:
    // Idempotent -- safe to call from Ctrl+C handler, remote Shutdown
    // command, or normal app teardown, in any order/combination.
    void gracefulShutdown() {
        if (m_shuttingDown) return;
        m_shuttingDown = true;

        qInfo().noquote() << "[shutdown] stopping polling and releasing probe...";
        m_reconnectTimer->stop();
        m_poller->setSending(false);
        m_poller->requestStop();
        if (m_pollerStarted) m_poller->wait(10000); // poll thread runs Freeze/Stop/Close_and_release

        if (m_socket->state() == QAbstractSocket::ConnectedState) {
            m_socket->flush();
            m_socket->disconnectFromHost();
        }

        qInfo().noquote() << "[shutdown] done, exiting.";
        QTimer::singleShot(150, qApp, &QCoreApplication::quit);
    }

private:
    void handleCommand(CommandId cmd) {
        qInfo().noquote() << QString("[ctrl] received command %1").arg((int)cmd);
        switch (cmd) {
            case CommandId::Run:
            case CommandId::Freeze:
            case CommandId::Stop:
                m_poller->post(cmd); // executed on the poll thread
                break;
            case CommandId::Shutdown:
                qInfo().noquote() << "[ctrl] Shutdown command received, closing down.";
                gracefulShutdown();
                break;
            default:
                qWarning().noquote() << QString("[ctrl] unknown commandId=%1").arg((int)cmd);
                break;
        }
    }

    // ACK layout (after the magic): frameNumber, hostHoldUs.
    void handleAck(const char* p, int64_t t4Mono) {
        int64_t frameNumber, hostHoldUs;
        std::memcpy(&frameNumber, p, 8);
        std::memcpy(&hostHoldUs, p + 8, 8);

        auto it = m_inFlight.find(frameNumber);
        if (it == m_inFlight.end()) {
            qWarning().noquote() << QString("[ack] ACK for unknown scan #%1, ignored").arg(frameNumber);
            return;
        }
        const int64_t t1Mono = it->second;
        m_inFlight.erase(m_inFlight.begin(), std::next(it)); // this scan and any older ones

        // delta = (t4 - t1) - (t3 - t2); every difference is on a single clock.
        const int64_t rttUs = (t4Mono - t1Mono) / 1000;
        const int64_t deltaUs = rttUs - hostHoldUs;

        m_lastDeltaFrame = frameNumber;
        m_lastDeltaUs = (int32_t)deltaUs;

        if (g_verbose)
            qInfo().noquote() << QString("ack  #%1  RTT %2 ms | host hold %3 ms | TCP/IP delay %4 ms")
                                 .arg(frameNumber)
                                 .arg(rttUs / 1000.0, 0, 'f', 3).arg(hostHoldUs / 1000.0, 0, 'f', 3)
                                 .arg(deltaUs / 1000.0, 0, 'f', 3);
    }

    void sendScan(const Scan& s) {
        if (m_socket->state() != QAbstractSocket::ConnectedState) return;

        // Drop (and count) a scan only if the write backlog has grown past a
        // few scans -- the network can't keep up. At ~7 scans/s this should
        // never happen.
        const qint64 oneScanBytes = 4 + FRAME_HEADER_SIZE + s.pixels.size();
        const qint64 BACKLOG_LIMIT_BYTES = 10 * oneScanBytes;
        if (m_socket->bytesToWrite() > BACKLOG_LIMIT_BYTES) {
            ++m_droppedBacklog;
            qWarning().noquote() << QString("[net] backlog %1 bytes, dropping scan #%2 (total dropped=%3)")
                                         .arg(m_socket->bytesToWrite()).arg(s.frameNumber).arg(m_droppedBacklog);
            return;
        }

        QByteArray packet;
        packet.reserve((int)oneScanBytes);
        auto put = [&packet](const void* p, int n) {
            packet.append(reinterpret_cast<const char*>(p), n);
        };

        const uint32_t payloadSize = (uint32_t)s.pixels.size();
        const uint32_t totalLen = (uint32_t)FRAME_HEADER_SIZE + payloadSize;
        const int64_t frameNumber = s.frameNumber;
        const int64_t prevDeltaFrame = m_lastDeltaFrame; // measured on an earlier scan
        const int32_t prevDeltaUs = m_lastDeltaUs;

        put(&totalLen, 4);
        put(&FRAME_MAGIC, 4);
        put(&frameNumber, 8);
        put(&s.width, 4);
        put(&s.height, 4);
        put(&s.pixelFormat, 4);
        put(&payloadSize, 4);
        put(&s.resX, 4);
        put(&s.resY, 4);
        put(&s.pollWindowUs, 4);
        put(&s.dllCallUs, 4);
        put(&s.pollSetHz, 4);
        put(&s.pollAchievedHz, 4);
        put(&prevDeltaFrame, 8);
        put(&prevDeltaUs, 4);
        packet.append(s.pixels);

        // Remember t1 until the ACK comes back (keep the map small if ACKs go missing).
        m_inFlight[s.frameNumber] = s.t1MonoNs;
        while (m_inFlight.size() > 64) m_inFlight.erase(m_inFlight.begin());

        const qint64 written = m_socket->write(packet);
        m_socket->flush(); // hand it to the OS now, don't wait for the next event-loop pass
        if (written != packet.size()) {
            qWarning().noquote() << QString("[net] short write: %1/%2 bytes").arg(written).arg(packet.size());
        }
    }

    QString m_host;
    quint16 m_port;

    QTcpSocket* m_socket;
    QTimer* m_reconnectTimer;
    ScanPoller* m_poller;
    bool m_pollerStarted = false;

    QByteArray m_ctrlBuffer;
    bool m_shuttingDown = false;

    std::map<int64_t, int64_t> m_inFlight; // frameNumber -> t1 (VM monotonic ns)
    int64_t m_lastDeltaFrame = 0;          // newest completed measurement, sent with the next scan
    int32_t m_lastDeltaUs = 0;

    long m_droppedBacklog = 0;
};

// Console Ctrl+C / window-close handling. This callback runs on a separate
// OS thread (per Windows docs), so we must NOT touch Qt objects directly
// from here -- QMetaObject::invokeMethod with QueuedConnection safely
// marshals the call onto the Qt event loop thread instead.
static FrameSender* g_senderInstance = nullptr;

static BOOL WINAPI consoleCtrlHandler(DWORD ctrlType) {
    switch (ctrlType) {
        case CTRL_C_EVENT:
        case CTRL_BREAK_EVENT:
        case CTRL_CLOSE_EVENT:
            if (g_senderInstance) {
                QMetaObject::invokeMethod(g_senderInstance, "gracefulShutdown", Qt::QueuedConnection);
            }
            // Give the event loop a moment to run gracefulShutdown() and
            // actually exit before Windows potentially force-kills us
            // (relevant especially for CTRL_CLOSE_EVENT).
            Sleep(1000);
            return TRUE;
        default:
            return FALSE;
    }
}

// Default DLL: usgfw2wrapper.dll in the folder of the exe or, going up from there, in the nearest parent folder that
// has it (so it can stay in the sender folder while the exe is in sender/build/ or sender/build/release/).
static QString findDefaultDll() {
    QDir d(QCoreApplication::applicationDirPath());
    for (int i = 0; i < 4; ++i) {
        const QString p = d.filePath("usgfw2wrapper.dll");
        if (QFileInfo::exists(p)) return QDir::toNativeSeparators(p);
        if (!d.cdUp()) break;
    }
    return "usgfw2wrapper.dll";      // not found: Windows searches its usual places
}

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);

    // --verbose / -v can stand anywhere; the rest are the positional arguments.
    std::vector<char*> pos;
    for (int i = 1; i < argc; ++i) {
        const QString a = argv[i];
        if (a == "--verbose" || a == "-v") g_verbose = true;
        else pos.push_back(argv[i]);
    }
    if (pos.size() < 2) {
        qWarning() << "Usage: frame_sender.exe <host_ip> <port> [dll_path] [poll_rate_hz] [--verbose]";
        return 1;
    }
    QString host = pos[0];
    quint16 port = (quint16)atoi(pos[1]);
    QString dllPath = (pos.size() > 2) ? pos[2] : findDefaultDll();
    double pollHz = (pos.size() > 3) ? atof(pos[3]) : 200.0;
    if (!(pollHz >= 1.0)) pollHz = 1.0;
    if (pollHz > 5000.0) pollHz = 5000.0;

    qInfo().noquote() << QString("[main] target host=%1 port=%2 dll=%3 poll rate=%4 Hz%5")
                              .arg(host).arg(port).arg(dllPath).arg(pollHz).arg(g_verbose ? " (verbose)" : "");

    FrameSender sender(host, port, dllPath, pollHz);
    g_senderInstance = &sender;
    SetConsoleCtrlHandler(consoleCtrlHandler, TRUE);

    return app.exec();
}

#include "main_sender.moc"
