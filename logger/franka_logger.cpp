// franka_logger.cpp
//
// Standalone logger for the robot pose, for the temporal calibration of the
// ultrasound probe (and later for the 3D reconstruction). It only READS the
// robot state over FCI; it never commands the robot, so it can run while the
// robot is guided by hand.
//
// Every robot state (1 kHz) is stamped with std::chrono::steady_clock
// (= CLOCK_MONOTONIC on Linux) the moment the callback runs. That is the same
// clock that frame_receiver uses (t2_steady_ns, est_scan_steady_ns), so the two
// logs can be joined directly, with no clock synchronisation.
//
// Usage:
//   franka_logger [robot_ip] [--out DIR] [--duration S] [--config FILE]
//     robot_ip   if omitted, 'robot_ip' from the config file is used
//     --out      output folder (default: 'out_dir' from the config file, else ./pose_logs)
//     --duration stop after this many seconds (0 or omitted = until Ctrl+C / SIGTERM)
//     --config   default: ../config.ini next to the executable's folder, else config.ini next to it
//   (the old positional form  franka_logger <ip> [duration_s] [output_dir]  still works)
//
// config.ini: lines  key = value  ('#' or ';' start a comment, [sections] are ignored)
//     robot_ip = <IP address of your robot>
//     out_dir  = ../data/pose_logs        (relative paths are relative to the config file)
//
// It is normally started by frame_receiver ("Record" with 'Robot pose' ticked), which passes
// --out <session folder>. The line "[logger] connected to ..." tells it the robot answered.
//
// Output: <output_dir>/pose_<UTC start>.csv
//   A plain table (opens cleanly in a spreadsheet): the header, then
//   one row per robot state (the file GROWS WHILE LOGGING, so a live viewer can follow it):
//     t_steady_ns   host steady clock when the state arrived (ns)
//     robot_time_ms robot's own time stamp (ms since the robot started)
//     x_m,y_m,z_m   position of the end effector in the base frame (metres)
//     O_T_EE_0..15  the measured pose matrix O_T_EE, as delivered by libfranka
//                   (4x4, column-major: elements 12,13,14 are x,y,z)
//   The 1 kHz callback only appends to a small in-memory queue; a separate writer
//   thread empties it into the file every 50 ms (and flushes), so the callback never
//   waits for the disk. Nothing is lost on SIGKILL except the last ~50 ms.
//
//   Next to it: pose_<UTC start>.stats.txt with the start time (UTC and host steady clock), the robot IP, the
//   end-effector transformation F_T_EE that was active (flange -> TCP, as read from the robot: metres,
//   column-major, and its translation in mm). It is written when the file is opened and written again
//   with the statistics (rate, gaps, lost states, F_T_EE_changed_during_log) when the logger stops.

#include <franka/exception.h>
#include <franka/robot.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cmath>
#include <condition_variable>
#include <cctype>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace {

std::atomic<bool> g_stop{false};
void onSignal(int) { g_stop = true; }

struct Sample {
    int64_t steadyNs;
    uint64_t robotMs;
    double T[16];
};

int64_t steadyNowNs() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::string utcStamp(std::time_t t) {
    char buf[32];
    std::tm tm{};
    gmtime_r(&t, &tm);
    std::strftime(buf, sizeof buf, "%Y%m%d_%H%M%S", &tm);
    return buf;
}

// Start information of a pose file, in key = value form (first part of pose_<UTC start>.stats.txt).
static void writeMeta(std::FILE* sf, std::time_t startUtc, long long startSteadyNs, const std::string& robotIp,
                      const std::array<double, 16>& F) {
    std::fprintf(sf, "start_utc=%s\n", utcStamp(startUtc).c_str());
    std::fprintf(sf, "start_steady_ns=%lld\n", startSteadyNs);
    std::fprintf(sf, "robot_ip=%s\n", robotIp.c_str());
    std::fprintf(sf, "F_T_EE_translation_mm=%.3f, %.3f, %.3f\n", F[12] * 1000.0, F[13] * 1000.0, F[14] * 1000.0);
    std::fprintf(sf, "F_T_EE_column_major_m=");
    for (int i = 0; i < 16; ++i) std::fprintf(sf, "%s%.9g", i ? ", " : "", F[i]);
    std::fprintf(sf, "\n");
}

std::string trim(const std::string& s) {
    const char* ws = " \t\r\n";
    const size_t a = s.find_first_not_of(ws);
    if (a == std::string::npos) return "";
    return s.substr(a, s.find_last_not_of(ws) - a + 1);
}

// key = value lines; comments '#' / ';'; [sections] ignored; keys lower-cased.
std::map<std::string, std::string> readConfig(const std::filesystem::path& p) {
    std::map<std::string, std::string> kv;
    std::ifstream in(p);
    std::string line;
    while (std::getline(in, line)) {
        line = trim(line);
        if (line.empty() || line[0] == '#' || line[0] == ';' || line[0] == '[') continue;
        const size_t eq = line.find('=');
        if (eq == std::string::npos) continue;
        std::string k = trim(line.substr(0, eq)), v = trim(line.substr(eq + 1));
        const size_t c = v.find(" #");                       // trailing comment
        if (c != std::string::npos) v = trim(v.substr(0, c));
        for (char& ch : k) ch = (char)std::tolower((unsigned char)ch);
        kv[k] = v;
    }
    return kv;
}

std::filesystem::path exeDir() {
    std::error_code ec;
    const auto p = std::filesystem::read_symlink("/proc/self/exe", ec);
    return ec ? std::filesystem::path(".") : p.parent_path();
}

}  // namespace

int main(int argc, char** argv) {
    std::string robotIp;
    double durationS = 0.0;
    std::filesystem::path outDir;
    std::filesystem::path configPath;
    bool outGiven = false;
    {
        int pos = 0;
        bool bad = false;
        for (int i = 1; i < argc; ++i) {
            const std::string a = argv[i];
            if ((a == "--out" || a == "--duration" || a == "--config") && i + 1 < argc) {
                const std::string v = argv[++i];
                if (a == "--out") { outDir = v; outGiven = true; }
                else if (a == "--config") configPath = v;
                else durationS = std::atof(v.c_str());
            } else if (a.rfind("--", 0) == 0) {
                std::fprintf(stderr, "Unknown option %s\n", a.c_str());
                bad = true;
                break;
            } else {                       // positional: ip, duration_s, output_dir
                if (pos == 0) robotIp = a;
                else if (pos == 1) durationS = std::atof(a.c_str());
                else if (pos == 2) { outDir = a; outGiven = true; }
                ++pos;
            }
        }
        if (bad) return 1;

        if (configPath.empty()) {
            const std::filesystem::path d = exeDir();
            for (const auto& c : {d.parent_path() / "config.ini", d / "config.ini"})
                if (std::filesystem::exists(c)) { configPath = c; break; }
        }
        if (!configPath.empty()) {
            if (!std::filesystem::exists(configPath)) {
                std::fprintf(stderr, "[logger] config file not found: %s\n", configPath.c_str());
                return 1;
            }
            const auto kv = readConfig(configPath);
            const std::filesystem::path base = std::filesystem::absolute(configPath).parent_path();
            auto it = kv.find("robot_ip");
            if (robotIp.empty() && it != kv.end()) robotIp = it->second;
            it = kv.find("out_dir");
            if (!outGiven && it != kv.end() && !it->second.empty()) {
                outDir = it->second;
                if (outDir.is_relative()) outDir = base / outDir;
            }
        }
        if (outDir.empty()) outDir = "pose_logs";
    }
    if (robotIp.empty()) {
        std::fprintf(stderr, "No robot IP: give it as an argument or set robot_ip in config.ini.\n"
                             "Usage: %s [robot_ip] [--out DIR] [--duration S] [--config FILE]\n", argv[0]);
        return 1;
    }

    std::setvbuf(stdout, nullptr, _IOLBF, 0);   // line-buffered also into a pipe (frame_receiver reads our output)
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    const std::time_t startUtc = std::time(nullptr);
    int64_t startSteadyNs = 0;
    std::array<double, 16> endEffector{};   // F_T_EE of the first state
    bool haveEndEffector = false, endEffectorChanged = false;

    // ---- shared with the writer thread ----
    std::mutex mtx;
    std::condition_variable cv;
    std::vector<Sample> pending;            // filled by the callback, emptied by the writer
    pending.reserve(4096);
    bool done = false, changedFinal = false, haveF = false;
    std::array<double, 16> sharedF{};
    int64_t sharedStart = 0;

    // ---- statistics (callback only; the samples themselves are not kept) ----
    size_t count = 0;
    int64_t firstNs = 0, lastNs = 0, maxGapNs = 0;
    size_t gaps5ms = 0;
    size_t lostTotal = 0;                   // states missing according to robot_time_ms
    std::atomic<bool> writeFailed{false};
    std::filesystem::path path;
    size_t written = 0;

    std::thread writer;
    auto writerLoop = [&]() {
        std::vector<Sample> local;
        local.reserve(4096);
        std::FILE* f = nullptr;
        bool openFailed = false;
        std::unique_lock<std::mutex> lk(mtx);
        for (;;) {
            cv.wait_for(lk, std::chrono::milliseconds(50), [&] { return done; });
            local.swap(pending);            // the callback now fills the (empty) old buffer
            const bool finished = done;
            const bool changed = changedFinal;
            const std::array<double, 16> F = sharedF;
            const bool haveFNow = haveF;
            const int64_t startNs = sharedStart;
            lk.unlock();

            if (!local.empty() && haveFNow && !f && !openFailed) {
                std::error_code ec;
                std::filesystem::create_directories(outDir, ec);
                path = outDir / ("pose_" + utcStamp(startUtc) + ".csv");
                f = std::fopen(path.c_str(), "w");
                if (!f) {
                    std::fprintf(stderr, "[logger] cannot open %s\n", path.c_str());
                    openFailed = true;
                    writeFailed = true;
                } else {
                    {   // the start information goes to pose_<UTC start>.stats.txt, so the csv stays a clean table
                        std::filesystem::path sp = path;
                        sp.replace_extension(".stats.txt");
                        if (std::FILE* sf = std::fopen(sp.c_str(), "w")) {
                            writeMeta(sf, startUtc, (long long)startNs, robotIp, F);
                            std::fclose(sf);
                        }
                    }
                    std::fprintf(f, "t_steady_ns,robot_time_ms,x_m,y_m,z_m");
                    for (int i = 0; i < 16; ++i) std::fprintf(f, ",O_T_EE_%d", i);
                    std::fprintf(f, "\n");
                    std::fflush(f);
                }
            }
            if (f && !local.empty()) {
                for (const Sample& s : local) {
                    std::fprintf(f, "%lld,%llu,%.6f,%.6f,%.6f", (long long)s.steadyNs, (unsigned long long)s.robotMs,
                                 s.T[12], s.T[13], s.T[14]);
                    for (int i = 0; i < 16; ++i) std::fprintf(f, ",%.9g", s.T[i]);
                    std::fprintf(f, "\n");
                }
                std::fflush(f);
                written += local.size();
            }
            local.clear();
            if (finished) {
                if (f) std::fclose(f);
                return;
            }
            lk.lock();
        }
    };

    try {
        franka::Robot robot(robotIp);
        std::printf("[logger] connected to %s. Logging. Ctrl+C to stop.\n", robotIp.c_str());
        if (durationS > 0) std::printf("[logger] duration limit %.1f s\n", durationS);

        startSteadyNs = steadyNowNs();
        {
            std::lock_guard<std::mutex> g(mtx);
            sharedStart = startSteadyNs;
        }
        writer = std::thread(writerLoop);
        int64_t lastReportNs = startSteadyNs;
        size_t lastReportCount = 0;
        int64_t secMaxGapNs = 0;    // longest gap between two states in the current second
        size_t secLost = 0;         // states missing in the current second (jump of robot_time_ms)
        bool haveLastRobotMs = false;
        uint64_t lastRobotMs = 0;

        robot.read([&](const franka::RobotState& s) {
            const int64_t now = steadyNowNs(); // first thing: the time stamp

            Sample smp;
            smp.steadyNs = now;
            smp.robotMs = s.time.toMSec();
            for (int i = 0; i < 16; ++i) smp.T[i] = s.O_T_EE[i];

            if (!haveEndEffector) {
                endEffector = s.F_T_EE;
                haveEndEffector = true;
                std::printf("[logger] F_T_EE (flange -> end effector) translation: %.2f, %.2f, %.2f mm\n",
                            endEffector[12] * 1000.0, endEffector[13] * 1000.0, endEffector[14] * 1000.0);
                std::fflush(stdout);
                std::lock_guard<std::mutex> g(mtx);   // F first, then the sample, so the header is always complete
                sharedF = endEffector;
                haveF = true;
                pending.push_back(smp);
            } else {
                if (!endEffectorChanged) {
                    for (int i = 0; i < 16; ++i)
                        if (std::abs(s.F_T_EE[i] - endEffector[i]) > 1e-9) {
                            endEffectorChanged = true;
                            std::printf("[logger] WARNING: F_T_EE changed while logging.\n");
                            break;
                        }
                }
                std::lock_guard<std::mutex> g(mtx);
                pending.push_back(smp);
            }

            if (count == 0) firstNs = now;
            else {
                const int64_t g = now - lastNs;
                maxGapNs = std::max(maxGapNs, g);
                secMaxGapNs = std::max(secMaxGapNs, g);
                if (g > 5000000) ++gaps5ms;
            }
            lastNs = now;
            ++count;

            // The robot's own clock ticks 1 ms per state: a jump of more than 1 ms means states were lost.
            if (haveLastRobotMs && smp.robotMs > lastRobotMs + 1) {
                const size_t missed = (size_t)(smp.robotMs - lastRobotMs - 1);
                secLost += missed;
                lostTotal += missed;
            }
            lastRobotMs = smp.robotMs;
            haveLastRobotMs = true;

            if (now - lastReportNs >= 1000000000LL) {
                const double secs = (now - lastReportNs) / 1e9;
                std::printf("[logger] t=%6.1f s | %.0f Hz | max gap %.2f ms | lost %zu\n",
                            (now - startSteadyNs) / 1e9, (count - lastReportCount) / secs,
                            secMaxGapNs / 1e6, secLost);
                std::fflush(stdout);
                lastReportNs = now;
                lastReportCount = count;
                secMaxGapNs = 0;
                secLost = 0;
            }

            if (g_stop) return false;
            if (durationS > 0 && (now - startSteadyNs) / 1e9 >= durationS) return false;
            return true;
        });
    } catch (const franka::Exception& e) {
        std::fprintf(stderr, "[logger] robot connection error: %s\n", e.what());
        if (count == 0) std::fprintf(stderr, "[logger] no samples were collected.\n");
        else std::fprintf(stderr, "[logger] the %zu samples collected so far are saved.\n", count);
    }

    {   // tell the writer to finish and wait for it
        std::lock_guard<std::mutex> g(mtx);
        done = true;
        changedFinal = endEffectorChanged;
    }
    cv.notify_all();
    if (writer.joinable()) writer.join();

    if (count == 0) {
        std::fprintf(stderr, "[logger] no samples received, nothing written.\n");
        return 2;
    }
    if (writeFailed) return 3;

    const double span = (lastNs - firstNs) / 1e9;
    std::printf("[logger] %zu samples over %.1f s (%.1f Hz), longest gap %.2f ms, gaps > 5 ms: %zu, lost states: %zu\n",
                count, span, span > 0 ? (count - 1) / span : 0.0, maxGapNs / 1e6, gaps5ms, lostTotal);
    if (endEffectorChanged)
        std::printf("[logger] WARNING: F_T_EE changed while logging; the poses are not all in the same end-effector frame.\n");
    std::printf("[logger] saved %s\n", path.c_str());

    // Statistics file next to the pose file: pose_<UTC start>.stats.txt (does not match pose_*.csv).
    {
        std::filesystem::path sp = path;
        sp.replace_extension(".stats.txt");
        if (std::FILE* sf = std::fopen(sp.c_str(), "w")) {
            const double expected = span * 1000.0 + 1.0;   // states a lossless 1 kHz stream would deliver
            writeMeta(sf, startUtc, (long long)sharedStart, robotIp, endEffector);
            std::fprintf(sf, "duration_s=%.3f\n", span);
            std::fprintf(sf, "samples=%zu\n", count);
            std::fprintf(sf, "rate_hz=%.2f\n", span > 0 ? (count - 1) / span : 0.0);
            std::fprintf(sf, "longest_gap_ms=%.3f\n", maxGapNs / 1e6);
            std::fprintf(sf, "gaps_over_5ms=%zu\n", gaps5ms);
            std::fprintf(sf, "lost_states=%zu\n", lostTotal);
            std::fprintf(sf, "lost_percent=%.3f\n", count + lostTotal > 0 ? 100.0 * lostTotal / (double)(count + lostTotal) : 0.0);
            std::fprintf(sf, "expected_samples_at_1khz=%.0f\n", expected);
            std::fprintf(sf, "F_T_EE_changed_during_log=%d\n", endEffectorChanged ? 1 : 0);
            std::fclose(sf);
            std::printf("[logger] saved %s\n", sp.c_str());
        } else {
            std::fprintf(stderr, "[logger] cannot write %s\n", sp.c_str());
        }
    }
    return 0;
}
