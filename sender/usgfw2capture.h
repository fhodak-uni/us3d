// usgfw2capture.h
//
// Reusable, UI-agnostic wrapper around usgfw2wrapper.dll. Deliberately has
// no Qt widget/painting code in it -- it just hands back timestamped frames.
// This is so the *next* step (timestamp + send over TCP to the Ubuntu host)
// can reuse this class exactly as-is, with the Qt display being just one
// consumer of grabFrame() among others.

#pragma once

#include <windows.h>
#include <cstdint>
#include <string>
#include <vector>
#include <QImage>
#include <QDateTime>

class Usgfw2Capture {
public:
    struct Frame {
        QImage image;        // Format_RGB888, width x height
        qint64 timestamp_ms; // QDateTime::currentMSecsSinceEpoch() at grab time
        long   frame_number; // monotonically increasing, starts at 1
        bool   valid = false;
        // Pixel size reported by the SDK for this frame (mm/px); 0 = unknown.
        float  res_x_mm_per_px = 0.0f;
        float  res_y_mm_per_px = 0.0f;
    };

    Usgfw2Capture() = default;
    ~Usgfw2Capture() { shutdown(); }

    // Loads the DLL, resolves exports, runs the init sequence (on_init ->
    // init_ultrasound_usgfw2 -> find_connected_probe -> data_view_function ->
    // mixer_control_function -> get_resolution -> Run_ultrasound_scanning),
    // and does the startup warmup sleep. Returns false on any hard failure;
    // check lastError() for details. Also logs verbosely to stderr.
    bool init(const std::string& dllPath, int width = 512, int height = 512,
              int warmupMs = 800);

    // Grabs one frame. Safe to call repeatedly (e.g. from a QTimer).
    // Returns a Frame with valid=false if init() wasn't called/succeeded.
    Frame grabFrame();

    // ---- low-level access for the polling sender ----
    // Calls return_pixel_values() into the internal raw buffer (w*h*4 uint32,
    // BGRA per pixel). Returns false if init() hasn't succeeded.
    bool readRaw();
    const std::vector<uint32_t>& raw() const { return m_rawBuf; }
    // Re-reads the pixel size from the SDK (get_resolution).
    void refreshResolution();

    // Freeze/Stop/Close_and_release + FreeLibrary. Safe to call multiple
    // times / even if init() was never called or failed partway.
    void shutdown();

    // ---- scanning state controls (Run/Freeze/Stop buttons) ----
    enum class State { Uninitialized, Running, Frozen, Stopped };

    void run();    // resumes/starts scanning (Run_ultrasound_scanning)
    void freeze(); // freezes current frame (Freeze_ultrasound_scanning)
    void stop();   // stops scanning entirely (Stop_ultrasound_scanning)
    State state() const { return m_state; }

    float resolutionXmmPerPixel() const { return m_resX; }
    float resolutionYmmPerPixel() const { return m_resY; }
    int width() const { return m_w; }
    int height() const { return m_h; }
    bool isReady() const { return m_ready; }
    const std::string& lastError() const { return m_lastError; }

private:
    // ---- DLL export typedefs (confirmed working __cdecl against real hw) ----
    typedef void    (__cdecl *T_on_init)();
    typedef int32_t (__cdecl *T_init_ultrasound_usgfw2)();
    typedef int32_t (__cdecl *T_find_connected_probe)();
    typedef int32_t (__cdecl *T_data_view_function)();
    typedef int32_t (__cdecl *T_mixer_control_function)(int32_t, int32_t, int32_t, int32_t,
                                                          int32_t, int32_t, int32_t);
    typedef void    (__cdecl *T_get_resolution)(float*, float*);
    typedef void    (__cdecl *T_return_pixel_values)(uint32_t*);
    typedef void    (__cdecl *T_Run_ultrasound_scanning)();
    typedef void    (__cdecl *T_Freeze_ultrasound_scanning)();
    typedef void    (__cdecl *T_Stop_ultrasound_scanning)();
    typedef void    (__cdecl *T_Close_and_release)();

    HMODULE m_handle = nullptr;
    T_on_init                    p_on_init = nullptr;
    T_init_ultrasound_usgfw2     p_init_ultrasound_usgfw2 = nullptr;
    T_find_connected_probe       p_find_connected_probe = nullptr;
    T_data_view_function         p_data_view_function = nullptr;
    T_mixer_control_function     p_mixer_control_function = nullptr;
    T_get_resolution             p_get_resolution = nullptr;
    T_return_pixel_values        p_return_pixel_values = nullptr;
    T_Run_ultrasound_scanning    p_Run_ultrasound_scanning = nullptr;
    T_Freeze_ultrasound_scanning p_Freeze_ultrasound_scanning = nullptr;
    T_Stop_ultrasound_scanning   p_Stop_ultrasound_scanning = nullptr;
    T_Close_and_release          p_Close_and_release = nullptr;

    int m_w = 0, m_h = 0;
    float m_resX = 0.0f, m_resY = 0.0f;
    bool m_ready = false;
    State m_state = State::Uninitialized;
    long m_frameCounter = 0;
    std::vector<uint32_t> m_rawBuf; // w*h*4 uint32, BGRA-per-channel per manual
    std::string m_lastError;

    bool resolveAll();
    void logStep(const char* fmt, ...);
};
