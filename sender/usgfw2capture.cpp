// usgfw2capture.cpp

#include "usgfw2capture.h"
#include <cstdio>
#include <cstdarg>
#include <chrono>

extern bool g_verbose;   // main_sender.cpp (--verbose)
static auto g_t0 = std::chrono::steady_clock::now();
static double elapsed_ms() {
    return std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - g_t0).count();
}

void Usgfw2Capture::logStep(const char* fmt, ...) {
    if (!g_verbose) return;
    fprintf(stderr, "[%9.2f ms] ", elapsed_ms());
    va_list args;
    va_start(args, fmt);
    vfprintf(stderr, fmt, args);
    va_end(args);
    fprintf(stderr, "\n");
    fflush(stderr);
}

template <typename FnPtr>
static FnPtr resolve(HMODULE mod, const char* name, Usgfw2Capture* self,
                      void (Usgfw2Capture::*log)(const char*, ...)) {
    (void)self; (void)log; // logging done by caller for simplicity
    return reinterpret_cast<FnPtr>(GetProcAddress(mod, name));
}

bool Usgfw2Capture::resolveAll() {
    struct Entry { const char* name; void** slot; };
    Entry entries[] = {
        {"on_init", (void**)&p_on_init},
        {"init_ultrasound_usgfw2", (void**)&p_init_ultrasound_usgfw2},
        {"find_connected_probe", (void**)&p_find_connected_probe},
        {"data_view_function", (void**)&p_data_view_function},
        {"mixer_control_function", (void**)&p_mixer_control_function},
        {"get_resolution", (void**)&p_get_resolution},
        {"return_pixel_values", (void**)&p_return_pixel_values},
        {"Run_ultrasound_scanning", (void**)&p_Run_ultrasound_scanning},
        {"Freeze_ultrasound_scanning", (void**)&p_Freeze_ultrasound_scanning},
        {"Stop_ultrasound_scanning", (void**)&p_Stop_ultrasound_scanning},
        {"Close_and_release", (void**)&p_Close_and_release},
    };
    bool allOk = true;
    for (auto& e : entries) {
        FARPROC addr = GetProcAddress(m_handle, e.name);
        *e.slot = (void*)addr;
        if (!addr) {
            logStep("  FAILED to resolve \"%s\"", e.name);
            allOk = false;
        } else {
            logStep("  OK resolved \"%s\" -> %p", e.name, (void*)addr);
        }
    }
    return allOk;
}

bool Usgfw2Capture::init(const std::string& dllPath, int width, int height, int warmupMs) {
    m_w = width;
    m_h = height;
    m_rawBuf.assign((size_t)m_w * m_h * 4, 0);

    logStep("Usgfw2Capture::init loading \"%s\" (%dx%d)", dllPath.c_str(), m_w, m_h);
    m_handle = LoadLibraryA(dllPath.c_str());
    if (!m_handle) {
        m_lastError = "LoadLibraryA failed for " + dllPath;
        logStep("  %s (GetLastError=%lu)", m_lastError.c_str(), GetLastError());
        return false;
    }
    logStep("  DLL loaded, handle=%p", (void*)m_handle);

    if (!resolveAll()) {
        m_lastError = "one or more DLL exports failed to resolve";
        return false;
    }

    p_on_init();
    logStep("  on_init() done");

    int32_t r1 = p_init_ultrasound_usgfw2();
    logStep("  init_ultrasound_usgfw2() = %d (expect 3)", r1);

    int32_t r2 = p_find_connected_probe();
    logStep("  find_connected_probe() = %d (expect 101)", r2);
    if (r2 != 101) {
        m_lastError = "probe not detected";
        return false;
    }

    int32_t r3 = p_data_view_function();
    logStep("  data_view_function() = %d (expect 100, fail if <0)", r3);
    if (r3 < 0) {
        m_lastError = "data_view_function failed";
        return false;
    }

    int32_t r4 = p_mixer_control_function(0, 0, m_w, m_h, 0, 0, 0);
    logStep("  mixer_control_function(...) = %d (expect 89, fail if <0)", r4);
    if (r4 < 0) {
        m_lastError = "mixer_control_function failed";
        return false;
    }

    p_get_resolution(&m_resX, &m_resY);
    logStep("  resolution X=%.5f mm/px Y=%.5f mm/px", m_resX, m_resY);

    p_Run_ultrasound_scanning();
    logStep("  Run_ultrasound_scanning() started, warmup %d ms", warmupMs);
    Sleep(warmupMs);

    m_ready = true;
    m_state = State::Running;
    m_frameCounter = 0;
    logStep("  init complete, ready for grabFrame()");
    return true;
}

void Usgfw2Capture::run() {
    if (!m_handle || !p_Run_ultrasound_scanning) return;
    logStep("run() requested (prev state=%d)", (int)m_state);
    p_Run_ultrasound_scanning();
    m_state = State::Running;
    logStep("  now Running");
}

void Usgfw2Capture::freeze() {
    if (!m_handle || !p_Freeze_ultrasound_scanning) return;
    logStep("freeze() requested (prev state=%d)", (int)m_state);
    p_Freeze_ultrasound_scanning();
    m_state = State::Frozen;
    logStep("  now Frozen");
}

void Usgfw2Capture::stop() {
    if (!m_handle || !p_Stop_ultrasound_scanning) return;
    logStep("stop() requested (prev state=%d)", (int)m_state);
    p_Stop_ultrasound_scanning();
    m_state = State::Stopped;
    logStep("  now Stopped");
}

bool Usgfw2Capture::readRaw() {
    if (!m_ready || !p_return_pixel_values) return false;
    p_return_pixel_values(m_rawBuf.data());
    return true;
}

void Usgfw2Capture::refreshResolution() {
    if (p_get_resolution) p_get_resolution(&m_resX, &m_resY);
}

Usgfw2Capture::Frame Usgfw2Capture::grabFrame() {
    Frame f;
    if (!m_ready) {
        m_lastError = "grabFrame called before successful init()";
        return f;
    }

    p_return_pixel_values(m_rawBuf.data());
    qint64 ts = QDateTime::currentMSecsSinceEpoch();

    // Re-read the resolution for every frame so it always matches the current
    // scan settings (depth etc.). Done right after the timestamp so it does not
    // delay it. If this call ever turns out to be slow, query it less often.
    if (p_get_resolution) p_get_resolution(&m_resX, &m_resY);

    QImage img(m_w, m_h, QImage::Format_RGB888);
    for (int y = 0; y < m_h; ++y) {
        uchar* row = img.scanLine(y);
        for (int x = 0; x < m_w; ++x) {
            size_t idx = (size_t)(y * m_w + x) * 4;
            uint32_t b = m_rawBuf[idx + 0];
            uint32_t g = m_rawBuf[idx + 1];
            uint32_t r = m_rawBuf[idx + 2];
            row[x * 3 + 0] = (uchar)(r & 0xFF);
            row[x * 3 + 1] = (uchar)(g & 0xFF);
            row[x * 3 + 2] = (uchar)(b & 0xFF);
        }
    }

    m_frameCounter++;
    f.image = std::move(img);
    f.timestamp_ms = ts;
    f.frame_number = m_frameCounter;
    f.res_x_mm_per_px = m_resX;
    f.res_y_mm_per_px = m_resY;
    f.valid = true;
    return f;
}

void Usgfw2Capture::shutdown() {
    if (!m_handle) return;
    logStep("Usgfw2Capture::shutdown");
    if (p_Freeze_ultrasound_scanning) p_Freeze_ultrasound_scanning();
    if (p_Stop_ultrasound_scanning) p_Stop_ultrasound_scanning();
    if (p_Close_and_release) p_Close_and_release();
    FreeLibrary(m_handle);
    m_handle = nullptr;
    m_ready = false;
    logStep("  shutdown complete");
}
