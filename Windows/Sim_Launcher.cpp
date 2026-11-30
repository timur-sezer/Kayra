#include "Sim_Launcher.h"

#include "backend.h"

#include <chrono>
#include <cstdio>
#include <string>
#include <vector>

#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#else
#include <csignal>
#include <spawn.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>
extern char** environ;
#endif

namespace SimLauncher {
    namespace {
        // A port away from PX4's 14540 / QGC's 14550, so a real vehicle setup isn't disturbed.
        constexpr int kPort = 14580;
        constexpr double kStepTimeoutS = 20.0;

        Phase g_phase = Phase::Idle;
        std::string g_status;
        std::function<bool()> g_upload;
        std::chrono::steady_clock::time_point g_phase_start;
        bool g_step_sent = false;

#if defined(_WIN32)
        PROCESS_INFORMATION g_proc{};
        bool g_have_proc = false;
#else
        pid_t g_pid = -1;
#endif

        std::string SimPath()
        {
#ifdef KAYRA_SIM_PATH
            return KAYRA_SIM_PATH;
#else
            return {};
#endif
        }

        void SetPhase(Phase p, const std::string& status)
        {
            g_phase = p;
            g_status = status;
            g_phase_start = std::chrono::steady_clock::now();
            g_step_sent = false;
            std::printf("[simulate] %s\n", status.c_str());
            std::fflush(stdout);
        }

        double PhaseSeconds()
        {
            return std::chrono::duration<double>(std::chrono::steady_clock::now() - g_phase_start).count();
        }

        bool SpawnSim(double lat, double lon)
        {
            const std::string path = SimPath();
            const std::string url = "udpout://127.0.0.1:" + std::to_string(kPort);
            char lat_s[32], lon_s[32];
            std::snprintf(lat_s, sizeof(lat_s), "%.7f", lat);
            std::snprintf(lon_s, sizeof(lon_s), "%.7f", lon);
#if defined(_WIN32)
            std::string cmd = "\"" + path + "\" --manual --no-demo --exit-with-parent " + url + " " + lat_s + " " + lon_s;
            STARTUPINFOA si{};
            si.cb = sizeof(si);
            g_have_proc = CreateProcessA(nullptr, cmd.data(), nullptr, nullptr, TRUE, CREATE_NO_WINDOW,
                                         nullptr, nullptr, &si, &g_proc) != 0;
            return g_have_proc;
#else
            // The simulator inherits stdout/stderr, so its log appears in KAYRA's Terminal.
            std::vector<std::string> args = {path, "--manual", "--no-demo", "--exit-with-parent", url, lat_s, lon_s};
            std::vector<char*> argv;
            for (auto& a : args) argv.push_back(a.data());
            argv.push_back(nullptr);
            return posix_spawn(&g_pid, path.c_str(), nullptr, nullptr, argv.data(), environ) == 0;
#endif
        }

        bool SimAlive()
        {
#if defined(_WIN32)
            return g_have_proc && WaitForSingleObject(g_proc.hProcess, 0) == WAIT_TIMEOUT;
#else
            if (g_pid <= 0) return false;
            int st = 0;
            if (waitpid(g_pid, &st, WNOHANG) == g_pid) { g_pid = -1; return false; }
            return true;
#endif
        }

        void KillSim()
        {
#if defined(_WIN32)
            if (g_have_proc) {
                TerminateProcess(g_proc.hProcess, 0);
                WaitForSingleObject(g_proc.hProcess, 2000);
                CloseHandle(g_proc.hProcess);
                CloseHandle(g_proc.hThread);
                g_have_proc = false;
            }
#else
            if (g_pid > 0) {
                kill(g_pid, SIGTERM);
                int st = 0;
                for (int i = 0; i < 40 && waitpid(g_pid, &st, WNOHANG) == 0; ++i) usleep(50000);  // up to 2 s
                if (waitpid(g_pid, &st, WNOHANG) == 0) { kill(g_pid, SIGKILL); waitpid(g_pid, &st, 0); }
                g_pid = -1;
            }
#endif
        }

        // Stops the simulator when KAYRA exits while it is running.
        struct ExitGuard { ~ExitGuard() { KillSim(); } } g_exit_guard;

        void Fail(const std::string& why)
        {
            SetPhase(Phase::Failed, why);
        }
    }

    bool Available()
    {
        if (!backend::has_mavsdk()) return false;
        const std::string path = SimPath();
        if (path.empty()) return false;
#if defined(_WIN32)
        return GetFileAttributesA(path.c_str()) != INVALID_FILE_ATTRIBUTES;
#else
        struct stat st{};
        return stat(path.c_str(), &st) == 0;
#endif
    }

    bool Running() { return g_phase != Phase::Idle && g_phase != Phase::Failed; }
    Phase CurrentPhase() { return g_phase; }
    std::string Status() { return g_status; }

    bool Start(double home_lat, double home_lon, std::function<bool()> upload)
    {
        if (Running()) return false;
        if (!Available()) { Fail("kayra-sim is not available (build it with MAVSDK installed)"); return false; }
        if (backend::connection_state != backend::ConnectionState::Disconnected
            && backend::connection_state != backend::ConnectionState::Failed) {
            Fail("Disconnect from the current vehicle first");
            return false;
        }
        KillSim();  // a previous run that failed may still be alive
        if (!SpawnSim(home_lat, home_lon)) { Fail("Could not start kayra-sim"); return false; }
        g_upload = std::move(upload);
        backend::connect("udpin://0.0.0.0:" + std::to_string(kPort));
        SetPhase(Phase::Connecting, "Starting kayra-sim and connecting...");
        return true;
    }

    void Stop()
    {
        if (g_phase == Phase::Idle && !SimAlive()) return;
        backend::disconnect();
        KillSim();
        SetPhase(Phase::Idle, "Simulation stopped");
    }

    void Update()
    {
        if (!Running()) return;
        if (!SimAlive()) {
            backend::disconnect();
            Fail("kayra-sim stopped unexpectedly (see Terminal)");
            return;
        }
        const auto state = backend::connection_state.load();
        if (g_phase != Phase::Connecting && state != backend::ConnectionState::Connected
            && state != backend::ConnectionState::LinkLost) {
            KillSim();
            Fail("Disconnected from kayra-sim");
            return;
        }

        switch (g_phase) {
            case Phase::Connecting:
                // Connected, and the vehicle's (empty) mission has been fetched
                if (state == backend::ConnectionState::Connected && !backend::mission_busy() && PhaseSeconds() > 1.0)
                    SetPhase(Phase::Uploading, "Uploading the plan...");
                else if (PhaseSeconds() > kStepTimeoutS) { Stop(); Fail("kayra-sim did not answer"); }
                break;

            case Phase::Uploading:
                if (!g_step_sent) {
                    if (!backend::mission_busy()) {
                        if (!g_upload || !g_upload()) { Stop(); Fail("Could not upload the plan"); return; }
                        g_step_sent = true;
                    }
                }
                else if (!backend::mission_busy()) {
                    // After a successful upload KAYRA may already have re-downloaded the mission
                    // (status "N waypoints"), so only an explicit failure counts as one.
                    const std::string ms = backend::mission_status();
                    if (ms.rfind("Upload failed", 0) == 0) { Stop(); Fail(ms); return; }
                    if (backend::Mission_total > 0) SetPhase(Phase::Arming, "Arming...");
                }
                else if (PhaseSeconds() > kStepTimeoutS) { Stop(); Fail("Plan upload timed out"); }
                break;

            case Phase::Arming:
            case Phase::StartingMission: {
                const bool arming = g_phase == Phase::Arming;
                if (!g_step_sent) {
                    if (!backend::command_busy() &&
                        backend::send_command(arming ? backend::Command::Arm : backend::Command::StartMission))
                        g_step_sent = true;
                }
                else if (!backend::command_busy()) {
                    if (!backend::command_ok()) { Stop(); Fail(backend::command_status()); return; }
                    if (arming) SetPhase(Phase::StartingMission, "Starting the mission...");
                    else        SetPhase(Phase::Flying, "Flying the plan");
                }
                else if (PhaseSeconds() > kStepTimeoutS) { Stop(); Fail("No answer from kayra-sim"); }
                break;
            }

            case Phase::Flying:
                if (backend::Mission_current >= backend::Mission_total && backend::Mission_total > 0 && !backend::Is_armed)
                    g_status = "Plan finished";
                break;

            default:
                break;
        }
    }
}
