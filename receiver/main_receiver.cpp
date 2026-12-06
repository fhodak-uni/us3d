// main_receiver.cpp
//
// Runs on the Ubuntu host. Listens for the Windows sender, displays the
// live ultrasound feed, records sessions (scans + robot poses) and sends
// Run/Freeze/Stop/Shutdown commands back to the sender.
//
// Build (see setup.txt):
//   mkdir -p build && cd build && qmake ../frame_receiver.pro && make
//
// Run:
//   ./build/frame_receiver [port] [--verbose] [--config FILE]
//
// Settings come from config.ini (default: ../config.ini next to the executable's folder, else
// config.ini next to the executable). A port given on the command line wins over the file.
// Relative paths in the file are relative to the file.

#include <QApplication>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QMap>
#include <QTextStream>
#include <clocale>
#include <cstdio>
#include <cstdlib>
#include "receiverwindow.h"

// key = value lines; '#' or ';' start a comment; [sections] are ignored; keys are lower-cased.
static QMap<QString, QString> readConfig(const QString& path) {
    QMap<QString, QString> kv;
    QFile f(path);
    if (!f.open(QIODevice::ReadOnly | QIODevice::Text)) return kv;
    QTextStream in(&f);
    while (!in.atEnd()) {
        QString line = in.readLine().trimmed();
        if (line.isEmpty() || line[0] == '#' || line[0] == ';' || line[0] == '[') continue;
        const int eq = line.indexOf('=');
        if (eq < 0) continue;
        QString v = line.mid(eq + 1).trimmed();
        const int c = v.indexOf(" #");                       // trailing comment
        if (c >= 0) v = v.left(c).trimmed();
        kv[line.left(eq).trimmed().toLower()] = v;
    }
    return kv;
}

// "~" = home; relative = relative to `base`; empty stays empty.
static QString resolvePath(const QString& p, const QString& base) {
    if (p.isEmpty()) return p;
    if (p == "~" || p.startsWith("~/")) return QDir::cleanPath(QDir::homePath() + p.mid(1));
    if (QDir::isAbsolutePath(p)) return QDir::cleanPath(p);
    return QDir::cleanPath(base + "/" + p);
}

int main(int argc, char** argv) {
    QApplication app(argc, argv);
    // Qt picks up the system locale (e.g. Croatian: decimal comma). printf-style
    // output must use a decimal point, otherwise the CSV log gets extra columns.
    std::setlocale(LC_NUMERIC, "C");

    bool portGiven = false, verboseGiven = false;
    quint16 portArg = 0;
    QString configPath;
    for (int i = 1; i < argc; ++i) {
        const QString a = argv[i];
        if (a == "--verbose" || a == "-v") verboseGiven = true;
        else if (a == "--config" && i + 1 < argc) configPath = argv[++i];
        else if (!a.startsWith("-")) { portArg = (quint16)a.toUInt(); portGiven = true; }
        else {
            fprintf(stderr, "Usage: %s [port] [--verbose] [--config FILE]\n", argv[0]);
            return 1;
        }
    }

    const QString exeDir = QCoreApplication::applicationDirPath();
    if (configPath.isEmpty()) {
        for (const QString& c : {QDir::cleanPath(exeDir + "/../config.ini"), exeDir + "/config.ini"})
            if (QFileInfo::exists(c)) { configPath = c; break; }
    } else if (!QFileInfo::exists(configPath)) {
        fprintf(stderr, "config file not found: %s\n", qUtf8Printable(configPath));
        return 1;
    }
    const QString base = configPath.isEmpty() ? exeDir : QFileInfo(configPath).absolutePath();
    const QMap<QString, QString> kv = configPath.isEmpty() ? QMap<QString, QString>() : readConfig(configPath);
    auto get = [&](const char* key, const QString& def) { return kv.contains(key) ? kv.value(key) : def; };

    ReceiverConfig cfg;
    cfg.port = portGiven ? portArg : (quint16)get("port", "5555").toUInt();
    cfg.dataDir = resolvePath(get("data_dir", ""), base);
    if (cfg.dataDir.isEmpty()) cfg.dataDir = QDir::homePath() + "/ultrasound_sessions";
    cfg.loggerPath = resolvePath(get("logger_path", "../logger/build/franka_logger"), base);
    cfg.loggerConfig = resolvePath(get("logger_config", ""), base);
    cfg.python = get("python", "python3");
    if (cfg.python.contains('/')) cfg.python = resolvePath(cfg.python, base);
    cfg.liveView = resolvePath(get("live_view", "../visualizer/live_view.py"), base);
    cfg.segmentScript = resolvePath(get("segment_script", "../segmentation/segment.py"), base);
    cfg.offlineView = resolvePath(get("offline_view", "../visualizer/offline_view.py"), base);
    const bool verbose = verboseGiven || get("verbose", "0").toInt() != 0;
    ReceiverWindow::setVerbose(verbose);

    fprintf(stderr, "[main] frame_receiver, port %u%s | config: %s\n[main] sessions go to %s\n",
            (unsigned)cfg.port, verbose ? " (verbose)" : "",
            configPath.isEmpty() ? "none (defaults)" : qUtf8Printable(configPath), qUtf8Printable(cfg.dataDir));
    fflush(stderr);

    ReceiverWindow window(cfg);
    window.show();

    return app.exec();
}
