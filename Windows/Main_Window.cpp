#include "Main_Window.h"
#include "Widgets_Controls.h"
#include "Attitude_Indicator.h"
#include "Aircraft_View.h"
#include "Mission_Plan.h"
#include "Settings.h"
#include "Terminal.h"
#include "Theme.h"
#include "backend.h"
#include "imgui.h"
#include "imgui_internal.h"   // DockBuilder API
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>

#ifndef KAYRA_ASSETS_DIR
#define KAYRA_ASSETS_DIR "../assets"
#endif

using namespace Widgets_Controls;

namespace MyWindow {

    // Textures are created once in Init() — loading them every frame leaks GPU memory.
    static GLuint airspeed_bg = 0;
    static GLuint airspeed_hand = 0;
    static GLuint verticalspeed_bg = 0;
    static GLuint verticalspeed_hand = 0;
    static GLuint altitude_bg = 0;
    static GLuint compass_bg = 0;
    static GLuint compass_handle = 0;
    static GLuint roll_bg = 0;
    static GLuint roll_handle = 0;

    static GLuint* const all_textures[] = {
        &airspeed_bg, &airspeed_hand, &verticalspeed_bg, &verticalspeed_hand,
        &altitude_bg, &compass_bg, &compass_handle, &roll_bg, &roll_handle,
    };

    // Window titles (also used by the dock layout).
    static const char* const kAirSpeedTitle      = "Airspeed";
    static const char* const kVerticalSpeedTitle = "Vertical Speed";
    static const char* const kAltitudeTitle      = "Altitude";
    static const char* const kCompassTitle       = "Compass";
    static const char* const kRollTitle          = "Roll";
    static const char* const kConnectionTitle    = "Connection";
    static const char* const kHealthTitle        = "Health";
    static const char* const kBatteryTitle       = "Battery";
    static const char* const kLocationTitle      = "Location";
    static const char* const kFlightDataTitle    = "Flight Data";

    static constexpr float kPi = 3.14159265358979f;
    static constexpr float kDegToRad = kPi / 180.0f;
    static constexpr float kRadToDeg = 180.0f / kPi;

    // Status colors come from the theme (they differ between dark and light).
#define kGood    (Theme::P().good)
#define kWarn    (Theme::P().warn)
#define kBad     (Theme::P().bad)
#define kNeutral (Theme::P().text_faint)

    static ImTextureID ToTexID(GLuint tex) { return (ImTextureID)(intptr_t)tex; }

    static bool LoadAsset(const char* relative_path, GLuint* out_texture)
    {
        std::string path = std::string(KAYRA_ASSETS_DIR) + "/" + relative_path;
        int w = 0, h = 0;
        if (!LoadTextureFromFile(path.c_str(), out_texture, &w, &h)) {
            fprintf(stderr, "KAYRA: failed to load texture '%s'\n", path.c_str());
            return false;
        }
        return true;
    }

    bool Init()
    {
        Settings::ApplyStyle();
        Theme::InstallTabBarButton();
        SetConnectionUrl(Settings::Get().connection_url);

        bool ok = true;
        ok &= LoadAsset("images/ais/ais_case_v10.png", &airspeed_bg);
        ok &= LoadAsset("images/ais/ais_hand_v3.png",  &airspeed_hand);
        ok &= LoadAsset("images/vsi/vsi_case.png",     &verticalspeed_bg);
        ok &= LoadAsset("images/vsi/vsi_hand.png",     &verticalspeed_hand);
        ok &= LoadAsset("images/alt/alt_case_v2.png",  &altitude_bg);
        ok &= LoadAsset("images/hsi/hsi_v2.png",       &compass_bg);
        ok &= LoadAsset("images/hsi/hsi_face_v2.png",  &compass_handle);
        ok &= LoadAsset("images/tc/tc_case_v2.png",    &roll_bg);
        ok &= LoadAsset("images/tc/tc_drone.png",      &roll_handle);
        return ok;
    }

    void Shutdown()
    {
        MissionPlan::Shutdown();
        AircraftView::Shutdown();
        for (GLuint* tex : all_textures) {
            if (*tex) {
                glDeleteTextures(1, tex);
                *tex = 0;
            }
        }
    }

    // ------------------------------------------------------------------------------------
    // Layout
    // ------------------------------------------------------------------------------------

    // Builds the default Flight layout:
    //   +----------+-----------------------------------------+-------------+
    //   | Attitude |           Map  (3D View tab)            | Connection  |
    //   |          |                                         | (Health)    |
    //   +----------+-----------------------------------------+             |
    //   | Battery  |                Terminal                 +-------------+
    //   +----------+-------+-------+-------+-------+---------+ Flight Data |
    //   | Location | Alt   |Compass| Roll  |Airspd | VertSpd |             |
    //   +----------+-------+-------+-------+-------+---------+-------------+
    // Health is closed by default; it opens as a tab behind Connection.
    static void BuildDefaultLayout(ImGuiID dockspace_id, ImVec2 size)
    {
        ImGui::DockBuilderRemoveNode(dockspace_id);
        ImGui::DockBuilderAddNode(dockspace_id, ImGuiDockNodeFlags_DockSpace);
        ImGui::DockBuilderSetNodeSize(dockspace_id, size);

        // Side columns
        ImGuiID left = 0, rest = 0, right = 0, center = 0;
        ImGui::DockBuilderSplitNode(dockspace_id, ImGuiDir_Left, 0.155f, &left, &rest);
        ImGui::DockBuilderSplitNode(rest, ImGuiDir_Right, 0.215f, &right, &center);

        // Left: Attitude, Battery, Location
        ImGuiID attitude = 0, left_rest = 0, battery = 0, location = 0;
        ImGui::DockBuilderSplitNode(left, ImGuiDir_Up, 0.35f, &attitude, &left_rest);
        ImGui::DockBuilderSplitNode(left_rest, ImGuiDir_Up, 0.385f, &battery, &location);

        // Right: Connection, Flight Data
        ImGuiID connection = 0, flight_data = 0;
        ImGui::DockBuilderSplitNode(right, ImGuiDir_Up, 0.64f, &connection, &flight_data);

        // Center: map, terminal strip, then a row of four equal gauges
        ImGuiID upper = 0, gauges = 0, map = 0, terminal = 0;
        ImGui::DockBuilderSplitNode(center, ImGuiDir_Down, 0.30f, &gauges, &upper);
        ImGui::DockBuilderSplitNode(upper, ImGuiDir_Down, 0.26f, &terminal, &map);
        // Five equal gauge cells: each split takes 1/n of what is left
        ImGuiID g[5] = {};
        ImGuiID remaining = gauges;
        for (int i = 0; i < 4; ++i)
            ImGui::DockBuilderSplitNode(remaining, ImGuiDir_Left, 1.0f / float(5 - i), &g[i], &remaining);
        g[4] = remaining;

        ImGui::DockBuilderDockWindow(AttitudeIndicator::kWindowTitle, attitude);
        ImGui::DockBuilderDockWindow(kBatteryTitle,                   battery);
        ImGui::DockBuilderDockWindow(kLocationTitle,                  location);
        ImGui::DockBuilderDockWindow(AircraftView::kWindowTitle,      map);  // tab next to Map
        ImGui::DockBuilderDockWindow(MissionPlan::kFlightMapTitle,    map);
        ImGui::DockBuilderDockWindow(kAltitudeTitle,                  g[0]);
        ImGui::DockBuilderDockWindow(kCompassTitle,                   g[1]);
        ImGui::DockBuilderDockWindow(kRollTitle,                      g[2]);
        ImGui::DockBuilderDockWindow(kAirSpeedTitle,                  g[3]);
        ImGui::DockBuilderDockWindow(kVerticalSpeedTitle,             g[4]);
        ImGui::DockBuilderDockWindow(kConnectionTitle,                connection);
        ImGui::DockBuilderDockWindow(kHealthTitle,                    connection);  // tab behind Connection
        ImGui::DockBuilderDockWindow(kFlightDataTitle,                flight_data);
        ImGui::DockBuilderDockWindow(Terminal::kFlightTitle,          terminal);

        ImGui::DockBuilderFinish(dockspace_id);
    }

    static bool layout_built = false;

    void ResetLayout()
    {
        layout_built = false;
    }

    void ShowMainDockSpace(bool flight_visible, bool plan_visible)
    {
        // Two dockspaces share this host window: Flight and Mission Plan. The one not shown is
        // submitted with KeepAliveOnly, which keeps its layout without taking any space.
        const bool visible = flight_visible || plan_visible;

        // Note: ImGuiDockNodeFlags_* must not be mixed into ImGuiWindowFlags (different enums).
        ImGuiWindowFlags window_flags = ImGuiWindowFlags_NoDocking;
        ImGuiViewport* viewport = ImGui::GetMainViewport();
        // Work area excludes the main menu bar, so the dockspace doesn't sit under it.
        ImGui::SetNextWindowPos(viewport->WorkPos);
        ImGui::SetNextWindowSize(viewport->WorkSize);
        ImGui::SetNextWindowViewport(viewport->ID);
        window_flags |= ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove;
        window_flags |= ImGuiWindowFlags_NoBringToFrontOnFocus | ImGuiWindowFlags_NoNavFocus;
        if (!visible)  // another tab is shown on top: this host must not draw or take clicks
            window_flags |= ImGuiWindowFlags_NoBackground | ImGuiWindowFlags_NoInputs;

        // Background window that hosts the DockSpace
        ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);

        ImGui::Begin("Main", nullptr, window_flags);
        ImGui::PopStyleVar(2);

        ImGuiIO& io = ImGui::GetIO();
        if (io.ConfigFlags & ImGuiConfigFlags_DockingEnable)
        {
            // Build the default layouts only once the top bar has been measured (the work area
            // shrinks by its height from frame 2 on). Building earlier makes one dock area absorb
            // the difference and the gauge rows come out uneven.
            const bool sizes_known = ImGui::GetFrameCount() > 2;
            const ImVec2 area = ImGui::GetContentRegionAvail();
            const ImGuiID flight_id = ImGui::GetID("MyDockSpace");
            if (!layout_built && sizes_known) {
                BuildDefaultLayout(flight_id, area);
                layout_built = true;
            }
            const ImGuiID plan_id = ImGui::GetID("PlanDockSpace");
            if (!MissionPlan::LayoutBuilt() && sizes_known)
                MissionPlan::BuildDefaultLayout(plan_id, area.x, area.y);

            ImGui::DockSpace(flight_id, ImVec2(0.0f, 0.0f), flight_visible ? ImGuiDockNodeFlags_None : ImGuiDockNodeFlags_KeepAliveOnly);
            ImGui::DockSpace(plan_id, ImVec2(0.0f, 0.0f), plan_visible ? ImGuiDockNodeFlags_None : ImGuiDockNodeFlags_KeepAliveOnly);
        }

        ImGui::End();
    }

    // ------------------------------------------------------------------------------------
    // Small helpers
    // ------------------------------------------------------------------------------------

    static float  Load(const std::atomic<float>& v)  { return v.load(); }
    static double Load(const std::atomic<double>& v) { return v.load(); }
    static bool   Valid(double v)                    { return std::isfinite(v); }
    static float  OrZero(float v)                    { return std::isfinite(v) ? v : 0.0f; }

    // Formats `v` with printf format `fmt`, or "--" if there is no data.
    static const char* Fmt(char* buf, size_t n, const char* fmt, double v)
    {
        if (!Valid(v)) snprintf(buf, n, "--");
        else           snprintf(buf, n, fmt, v);
        return buf;
    }

    static bool BeginDataTable(const char* id)
    {
        if (!ImGui::BeginTable(id, 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp))
            return false;
        ImGui::TableSetupColumn("Name",  ImGuiTableColumnFlags_WidthStretch, 1.0f);
        ImGui::TableSetupColumn("Value", ImGuiTableColumnFlags_WidthStretch, 1.0f);
        return true;
    }

    static void Row(const char* label, const char* value, const ImVec4* color = nullptr)
    {
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        ImGui::TextDisabled("%s", label);
        ImGui::TableSetColumnIndex(1);
        if (color) ImGui::TextColored(*color, "%s", value);
        else       ImGui::TextUnformatted(value);
    }

    static void RowValue(const char* label, const char* fmt, double v)
    {
        char buf[64];
        Row(label, Fmt(buf, sizeof(buf), fmt, v));
    }

    // Coloured dot + label, for health flags.
    static void StatusRow(const char* label, bool ok, const char* ok_text = "OK", const char* bad_text = "NO")
    {
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        ImGui::TextDisabled("%s", label);
        ImGui::TableSetColumnIndex(1);
        const bool live = backend::mavsdk_connected;
        const ImVec4 col = !live ? kNeutral : (ok ? kGood : kBad);
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const ImVec2 p = ImGui::GetCursorScreenPos();
        const float r = ImGui::GetTextLineHeight() * 0.3f;
        dl->AddCircleFilled(ImVec2(p.x + r, p.y + ImGui::GetTextLineHeight() * 0.5f), r, ImGui::GetColorU32(col));
        ImGui::Dummy(ImVec2(r * 2.0f, 0.0f));
        ImGui::SameLine();
        ImGui::TextColored(col, "%s", !live ? "--" : (ok ? ok_text : bad_text));
    }

    static ImVec4 StateColor(backend::ConnectionState s)
    {
        switch (s) {
            case backend::ConnectionState::Connected:  return kGood;
            case backend::ConnectionState::Connecting: return kWarn;
            case backend::ConnectionState::LinkLost:   return kBad;
            case backend::ConnectionState::Failed:     return kBad;
            default:                                   return kNeutral;
        }
    }

    // ------------------------------------------------------------------------------------
    // Gauges
    // ------------------------------------------------------------------------------------

    // Optional digital readout drawn on top of a gauge image.
    struct Readout {
        const char* text = nullptr;
        ImVec2 uv = ImVec2(0.5f, 0.8f);   // position inside the image, 0..1
        ImU32 color = IM_COL32_WHITE;
    };

    // Ring diameter as a fraction of the largest square that fits a gauge window.
    constexpr float kGaugeFill = 0.92f;

    // Draws a gauge (background + rotated needle) filling and centered in its window.
    // `visible` is the fraction of the image the dial ring fills (measured from the PNGs), so
    // rings in equal windows come out the same size on screen.
    static void GaugeWindow(const char* title, bool* p_open, GLuint background, GLuint needle, float angle,
                            const Readout& readout = Readout(), float visible = 0.977f)
    {
        if (!*p_open)
            return;

        const ImGuiWindowFlags flags = ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse;
        if (ImGui::Begin(title, p_open, flags)) {
            const ImVec2 origin = ImGui::GetCursorScreenPos();
            const ImVec2 avail  = ImGui::GetContentRegionAvail();
            const float ring = std::min(avail.x, avail.y) * kGaugeFill;
            const float side = ring / visible;  // image size that gives that ring size

            if (side > 1.0f) {
                // Case and needle share one center, so the needle always pivots in the dial's middle.
                const ImVec2 center(origin.x + avail.x * 0.5f, origin.y + avail.y * 0.5f);
                const ImVec2 half(side * 0.5f, side * 0.5f);
                const ImVec2 top_left(center.x - half.x, center.y - half.y);

                ImDrawList* dl = ImGui::GetWindowDrawList();
                dl->AddImage(ToTexID(background), top_left, ImVec2(center.x + half.x, center.y + half.y));
                ImageRotated(ToTexID(needle), center, ImVec2(side, side), std::isfinite(angle) ? angle : 0.0f);

                if (readout.text) {
                    ImFont* font = ImGui::GetFont();
                    const float font_size = std::max(10.0f, side * 0.06f);
                    const ImVec2 ts = font->CalcTextSizeA(font_size, FLT_MAX, 0.0f, readout.text);
                    const ImVec2 pos(top_left.x + readout.uv.x * side - ts.x * 0.5f,
                                     top_left.y + readout.uv.y * side - ts.y * 0.5f);
                    dl->AddText(font, font_size, pos, readout.color, readout.text);
                }
            }

            // Reserve the area so ImGui's layout knows it is used.
            ImGui::Dummy(avail);
        }
        ImGui::End();
    }

    // Needle angles (radians, clockwise). Each mapping matches the printed scale on its dial;
    // at angle 0 every needle image points at the dial's zero mark.
    namespace Needle {
        // Airspeed dial: 0..24 m/s over 270 degrees.
        static float Airspeed(float v_m_s)  { return std::clamp(OrZero(v_m_s), 0.0f, 24.0f) * (270.0f / 24.0f) * kDegToRad; }
        // Vertical speed dial: zero at 9 o'clock, climb clockwise; labelled 0-3-6-9-12 every 45 degrees.
        static float Vertical(float v_m_s)  { return std::clamp(OrZero(v_m_s), -12.0f, 12.0f) * (45.0f / 3.0f) * kDegToRad; }
        // Altimeter: 0..40 m once around, 0 at 12 o'clock. Reuses the airspeed needle, which
        // points at -135 degrees when unrotated, hence the +135 degree offset.
        static float Altitude(float alt_m)  { return (std::clamp(OrZero(alt_m), 0.0f, 40.0f) * (360.0f / 40.0f) + 135.0f) * kDegToRad; }
        // Compass card rotates opposite to the heading (heading-up display).
        static float Compass(float hdg_deg) { return -OrZero(hdg_deg) * kDegToRad; }
        // Drone symbol banks with the vehicle.
        static float Roll(float roll_deg)   { return OrZero(roll_deg) * kDegToRad; }
    }

    // ------------------------------------------------------------------------------------
    // Telemetry windows
    // ------------------------------------------------------------------------------------

    static char connection_url[256] = "udpin://0.0.0.0:14540";

    void SetConnectionUrl(const char* url)
    {
        snprintf(connection_url, sizeof(connection_url), "%s", url);
    }

    // Vehicle commands (in the Connection window). Arm, disarm and takeoff ask first.
    static void CommandsSection()
    {
        using C = backend::Command;
        static C pending = C::Count;  // command waiting for confirmation

        const bool live = backend::connection_state == backend::ConnectionState::Connected;
        const bool busy = backend::command_busy();
        const bool armed = backend::Is_armed;

        Theme::Section("Commands");
        const float gap = ImGui::GetStyle().ItemSpacing.x;
        const float bw = (ImGui::GetContentRegionAvail().x - gap) * 0.5f;
        auto button = [&](C c, const char* label, bool confirm, bool enabled = true) {
            ImGui::BeginDisabled(!live || busy || !enabled);
            if (ImGui::Button(label, ImVec2(bw, 0))) {
                if (confirm) { pending = c; ImGui::OpenPopup("Confirm command"); }
                else         backend::send_command(c);
            }
            ImGui::EndDisabled();
        };

        if (armed) button(C::Disarm, "Disarm", true);
        else       button(C::Arm, "Arm", true);
        ImGui::SameLine();
        button(C::Takeoff, "Takeoff", true, armed);
        button(C::Land, "Land", false, armed);
        ImGui::SameLine();
        button(C::ReturnToLaunch, "Return", false, armed);
        button(C::StartMission, "Start mission", false, backend::Mission_total > 0);
        ImGui::SameLine();
        button(C::Hold, "Hold", false, armed);

        // Confirmation
        if (ImGui::BeginPopupModal("Confirm command", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
            Settings::Values& v = Settings::Get();
            switch (pending) {
                case C::Arm:     ImGui::TextUnformatted("Arm the vehicle? Motors may start spinning."); break;
                case C::Disarm:  ImGui::TextUnformatted("Disarm the vehicle? In the air this may be refused,\nor stop the motors."); break;
                case C::Takeoff:
                    ImGui::TextUnformatted("Take off and hold at");
                    ImGui::SameLine();
                    ImGui::SetNextItemWidth(110.0f * Theme::Scale());
                    ImGui::DragFloat("##takeoff_alt", &v.takeoff_altitude_m, 0.5f, 1.0f, 500.0f, "%.1f m");
                    ImGui::TextDisabled("Altitude above home.");
                    break;
                default: break;
            }
            ImGui::Spacing();
            if (Theme::PrimaryButton(backend::command_name(pending), ImVec2(140.0f * Theme::Scale(), 0))) {
                backend::send_command(pending, pending == C::Takeoff ? v.takeoff_altitude_m : 0.0f);
                ImGui::CloseCurrentPopup();
            }
            ImGui::SameLine();
            if (ImGui::Button("Cancel", ImVec2(100.0f * Theme::Scale(), 0)) || ImGui::IsKeyPressed(ImGuiKey_Escape))
                ImGui::CloseCurrentPopup();
            ImGui::EndPopup();
        }

        // Result of the last command
        const std::string status = backend::command_status();
        if (!status.empty()) {
            ImGui::PushTextWrapPos(0.0f);
            if (busy)                         ImGui::TextDisabled("%s", status.c_str());
            else if (backend::command_ok())   ImGui::TextColored(kGood, "%s", status.c_str());
            else                              ImGui::TextColored(kBad, "%s", status.c_str());
            ImGui::PopTextWrapPos();
        }

        // Latest important message from the autopilot (shown for a minute)
        const backend::VehicleMessage msg = backend::last_vehicle_message();
        if (!msg.text.empty() && msg.age_s < 60.0) {
            const ImVec4 col = msg.severity <= 3 ? kBad : msg.severity == 4 ? kWarn : Theme::P().text_dim;
            ImGui::PushTextWrapPos(0.0f);
            ImGui::TextColored(col, "%s: %s", backend::severity_name(msg.severity), msg.text.c_str());
            ImGui::PopTextWrapPos();
        }
    }

    static void ConnectionWindow(bool* p_open)
    {
        if (!*p_open) return;
        if (ImGui::Begin(kConnectionTitle, p_open)) {
            char* url = connection_url;
            const size_t url_size = sizeof(connection_url);

            const backend::ConnectionState state = backend::connection_state;
            const bool busy = state == backend::ConnectionState::Connecting
                           || state == backend::ConnectionState::Connected
                           || state == backend::ConnectionState::LinkLost;

            ImGui::TextDisabled("Connection URL");
            ImGui::SetNextItemWidth(-FLT_MIN);
            ImGui::BeginDisabled(busy);
            const bool enter = ImGui::InputText("##url", url, url_size, ImGuiInputTextFlags_EnterReturnsTrue);
            ImGui::EndDisabled();
            if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                ImGui::SetTooltip("PX4 SITL:  udpin://0.0.0.0:14540\nQGC port:  udpin://0.0.0.0:14550\nSerial:    serial:///dev/ttyUSB0:57600");

            const float w = ImGui::GetContentRegionAvail().x;
            if (!busy) {
                if (Theme::PrimaryButton("Connect", ImVec2(w, 0)) || enter) {
                    // Remember the last URL used as the default
                    snprintf(Settings::Get().connection_url, sizeof(Settings::Get().connection_url), "%s", url);
                    backend::connect(url);
                }
            }
            else {
                if (Theme::DangerButton(state == backend::ConnectionState::Connecting ? "Cancel" : "Disconnect", ImVec2(w, 0)))
                    backend::disconnect();
            }

            ImGui::Spacing();
            Theme::Pill(backend::connection_state_name(state), StateColor(state));
            ImGui::PushTextWrapPos(0.0f);
            ImGui::TextDisabled("%s", backend::status_text().c_str());
            ImGui::PopTextWrapPos();

            ImGui::Separator();
            if (BeginDataTable("conn")) {
                const std::string mode = backend::flight_mode();
                Row("Flight mode", mode.empty() ? "--" : mode.c_str());
                StatusRow("Armed", backend::Is_armed, "ARMED", "Disarmed");
                // How fresh the data is: amber after 2 s without updates
                const double age = backend::telemetry_age_s();
                char buf[32];
                if (std::isfinite(age) && backend::mavsdk_connected) {
                    snprintf(buf, sizeof(buf), age < 1.0 ? "live" : "%.0f s ago", age);
                    Row("Last data", buf, age > 2.0 ? &kWarn : nullptr);
                }
                else {
                    Row("Last data", "--");
                }
                ImGui::EndTable();
            }
            CommandsSection();
        }
        ImGui::End();
    }

    static void HealthWindow(bool* p_open)
    {
        if (!*p_open) return;
        if (ImGui::Begin(kHealthTitle, p_open)) {
            Theme::Section("Sensors");
            if (BeginDataTable("health_sensors")) {
                StatusRow("Gyro calibration",  backend::Is_gyrometer_calibration_ok);
                StatusRow("Accel calibration", backend::Is_accelerometer_calibration_ok);
                StatusRow("Mag calibration",   backend::Is_magnetometer_calibration_ok);
                ImGui::EndTable();
            }
            Theme::Section("Position");
            if (BeginDataTable("health_pos")) {
                StatusRow("Local position",  backend::Is_local_position_ok);
                StatusRow("Global position", backend::Is_global_position_ok);
                StatusRow("Home position",   backend::Is_home_position_ok);
                ImGui::EndTable();
            }
            Theme::Section("Arming");
            if (BeginDataTable("health_arm")) {
                StatusRow("Armable", backend::Is_armable, "YES", "NO");
                StatusRow("Armed",   backend::Is_armed,   "YES", "NO");
                ImGui::EndTable();
            }
            Theme::Section("RC link");
            if (BeginDataTable("health_rc")) {
                StatusRow("RC available", backend::Is_available, "YES", "NO");
                StatusRow("Seen once",    backend::Was_available_once, "YES", "NO");
                RowValue("Signal", "%.0f %%", Load(backend::Signal_strength_percent));
                ImGui::EndTable();
            }
        }
        ImGui::End();
    }

    static void BatteryWindow(bool* p_open)
    {
        if (!*p_open) return;
        if (ImGui::Begin(kBatteryTitle, p_open)) {
            float pct = Load(backend::Battery_remaining_percent);
            if (Valid(pct) && (pct < 0.0f || pct > 100.5f))
                pct = NAN;  // out of range: the autopilot doesn't know (often reported as -1)
            char overlay[32];
            Fmt(overlay, sizeof(overlay), "%.0f %%", pct);

            const ImVec4 col = !Valid(pct) ? kNeutral : (pct > 50.0f ? kGood : (pct > 20.0f ? kWarn : kBad));
            ImGui::PushStyleColor(ImGuiCol_PlotHistogram, col);
            ImGui::ProgressBar(Valid(pct) ? std::clamp(pct / 100.0f, 0.0f, 1.0f) : 0.0f,
                               ImVec2(-FLT_MIN, ImGui::GetTextLineHeight() * 1.6f), overlay);
            ImGui::PopStyleColor();

            if (BeginDataTable("battery")) {
                RowValue("Voltage",     "%.2f V",  Load(backend::Battery_voltage));
                RowValue("Current",     "%.2f A",  Load(backend::Battery_current_battery));
                RowValue("Consumed",    "%.3f Ah", Load(backend::Battery_capacity_consumed));
                RowValue("Temperature", "%.1f C",  Load(backend::Battery_temperature_deg));

                const float t = Load(backend::Battery_time_remaining);
                char buf[32];
                if (Valid(t) && t >= 0.0f) snprintf(buf, sizeof(buf), "%d:%02d", (int)t / 60, (int)t % 60);
                else                       snprintf(buf, sizeof(buf), "--");
                Row("Time left", buf);
                ImGui::EndTable();
            }
        }
        ImGui::End();
    }

    static void LocationWindow(bool* p_open)
    {
        if (!*p_open) return;
        if (ImGui::Begin(kLocationTitle, p_open)) {
            if (BeginDataTable("location")) {
                RowValue("Latitude",      "%.7f",   Load(backend::Position_latitude));
                RowValue("Longitude",     "%.7f",   Load(backend::Position_longitude));
                RowValue("Altitude AMSL", "%.1f m", Load(backend::Position_altitude));
                RowValue("Altitude rel.", "%.1f m", Load(backend::Position_relative_altitude));

                const int fix = backend::GPS_fix_type;
                const ImVec4 fix_col = !backend::mavsdk_connected ? kNeutral : (fix >= 3 ? kGood : (fix == 2 ? kWarn : kBad));
                char buf[48];
                if (backend::mavsdk_connected)
                    snprintf(buf, sizeof(buf), "%s (%d sats)", backend::gps_fix_name(fix), backend::GPS_num_satellites.load());
                else
                    snprintf(buf, sizeof(buf), "--");
                Row("GPS", buf, &fix_col);
                ImGui::EndTable();
            }

            Theme::Section("Velocity (NED)");
            if (BeginDataTable("velocity")) {
                const float vn = Load(backend::Velocity_x_m_s);
                const float ve = Load(backend::Velocity_y_m_s);
                const float vd = Load(backend::Velocity_z_m_s);
                RowValue("North", "%.2f m/s", vn);
                RowValue("East",  "%.2f m/s", ve);
                RowValue("Down",  "%.2f m/s", vd);
                RowValue("Horizontal", "%.2f m/s", std::sqrt(vn * vn + ve * ve));
                ImGui::EndTable();
            }
        }
        ImGui::End();
    }

    static void FlightDataWindow(bool* p_open)
    {
        if (!*p_open) return;
        if (ImGui::Begin(kFlightDataTitle, p_open)) {
            Theme::Section("Attitude");
            if (BeginDataTable("attitude")) {
                RowValue("Roll",    "%.1f deg", Load(backend::Attitude_roll_deg));
                RowValue("Pitch",   "%.1f deg", Load(backend::Attitude_pitch_deg));
                RowValue("Yaw",     "%.1f deg", Load(backend::Attitude_yaw_deg));
                RowValue("Heading", "%.0f deg", Load(backend::Heading_deg));
                ImGui::EndTable();
            }
            Theme::Section("Angular rate");
            if (BeginDataTable("rates")) {
                RowValue("Roll rate",  "%.1f deg/s", Load(backend::Angular_velocity_roll_rad)  * kRadToDeg);
                RowValue("Pitch rate", "%.1f deg/s", Load(backend::Angular_velocity_pitch_rad) * kRadToDeg);
                RowValue("Yaw rate",   "%.1f deg/s", Load(backend::Angular_velocity_yaw_rad)   * kRadToDeg);
                ImGui::EndTable();
            }
            Theme::Section("Speed");
            if (BeginDataTable("speeds")) {
                RowValue("Airspeed",    "%.1f m/s", Load(backend::Airspeed_m_s));
                RowValue("Groundspeed", "%.1f m/s", Load(backend::Groundspeed_m_s));
                RowValue("Climb rate",  "%.2f m/s", Load(backend::Climb_rate_m_s));
                RowValue("Throttle",    "%.0f %%",  Load(backend::Throttle_percent));
                ImGui::EndTable();
            }
        }
        ImGui::End();
    }

    // ------------------------------------------------------------------------------------
    // Frame
    // ------------------------------------------------------------------------------------

    enum View : int { ViewFlight = 0, ViewMissionPlan, ViewSettings };

    // Top bar: OPEN-WINDOW menu, view tabs and connection status.
    static void TopBar(int& view)
    {
        const Theme::Palette& pal = Theme::P();
        const float sc = Theme::Scale();

        // A taller bar than ImGui's default gives the controls room to breathe.
        ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(12.0f * sc, 11.0f * sc));
        const bool open = ImGui::BeginMainMenuBar();
        ImGui::PopStyleVar();
        if (!open)
            return;

        ImDrawList* dl = ImGui::GetWindowDrawList();
        const ImVec2 bar_pos = ImGui::GetWindowPos();
        const float bar_w = ImGui::GetWindowWidth();
        const float bar_h = ImGui::GetWindowHeight();
        const float mid_y = bar_pos.y + bar_h * 0.5f;

        // Hairline under the bar
        dl->AddLine(ImVec2(bar_pos.x, bar_pos.y + bar_h - 1), ImVec2(bar_pos.x + bar_w, bar_pos.y + bar_h - 1),
                    Theme::Col(pal.border));

        // ---- Wordmark: arrow mark + KAYRA ----
        {
            const float x = bar_pos.x + 14.0f * sc;
            const ImVec2 c(x + 7.0f * sc, mid_y);
            auto pt = [&](float px, float py) { return ImVec2(c.x + px * sc, c.y + py * sc); };
            dl->AddTriangleFilled(pt(0, -8), pt(7, 7), pt(0, 3), Theme::Col(pal.accent));
            dl->AddTriangleFilled(pt(0, -8), pt(0, 3), pt(-7, 7), Theme::Col(pal.accent, 0.75f));

            ImFont* font = Theme::Get(Theme::Font::Heading);
            const float fs = font->FontSize * ImGui::GetIO().FontGlobalScale;
            dl->AddText(font, fs, ImVec2(x + 22.0f * sc, mid_y - fs * 0.5f), Theme::Col(pal.text), "KAYRA");
            const float text_w = font->CalcTextSizeA(fs, FLT_MAX, 0.0f, "KAYRA").x;
            ImGui::SetCursorScreenPos(ImVec2(x + 22.0f * sc + text_w + 20.0f * sc, ImGui::GetCursorScreenPos().y));
        }

        // ---- Windows menu (lists the current tab's windows) ----
        ImGui::BeginDisabled(view == ViewSettings);
        ImGui::PushStyleColor(ImGuiCol_Text, pal.text_dim);
        const bool menu_open = ImGui::BeginMenu("Windows");
        ImGui::PopStyleColor();
        if (menu_open) {
            if (view == ViewMissionPlan) {
                MissionPlan::WindowsMenu();
            }
            else {
                Settings::FlightWindows& w = Settings::Get().windows;
                Theme::Section("Gauges");
                ImGui::MenuItem("Airspeed",       nullptr, &w.air_speed);
                ImGui::MenuItem("Attitude",       nullptr, &w.attitude);
                ImGui::MenuItem("Altitude",       nullptr, &w.altitude);
                ImGui::MenuItem("Roll",           nullptr, &w.roll);
                ImGui::MenuItem("Compass",        nullptr, &w.compass);
                ImGui::MenuItem("Vertical Speed", nullptr, &w.vertical_speed);
                Theme::Section("Telemetry");
                ImGui::MenuItem("Connection",     nullptr, &w.connection);
                ImGui::MenuItem("Health",         nullptr, &w.health);
                ImGui::MenuItem("Battery",        nullptr, &w.battery);
                ImGui::MenuItem("Location",       nullptr, &w.location);
                ImGui::MenuItem("Flight Data",    nullptr, &w.flight_data);
                Theme::Section("Navigation");
                ImGui::MenuItem("Map",            nullptr, &w.map);
                ImGui::MenuItem("3D View",        nullptr, &w.aircraft_3d);
                Theme::Section("Output");
                ImGui::MenuItem("Terminal",       nullptr, &w.terminal);
                ImGui::Separator();
                if (ImGui::MenuItem("Reset layout"))
                    ResetLayout();
            }
            ImGui::EndMenu();
        }
        ImGui::EndDisabled();

        // ---- Segmented control for the tabs, centered ----
        {
            static const char* kTabs[] = {"Flight", "Mission Plan", "Settings"};
            ImFont* font = Theme::Get(Theme::Font::Medium);
            const float fs = font->FontSize * ImGui::GetIO().FontGlobalScale;
            const float pad_x = 16.0f * sc, inset = 3.0f * sc;
            const float seg_h = std::min(bar_h - 14.0f * sc, fs + 14.0f * sc);

            float widths[IM_ARRAYSIZE(kTabs)];
            float total = inset * 2.0f;
            for (int i = 0; i < IM_ARRAYSIZE(kTabs); ++i) {
                widths[i] = font->CalcTextSizeA(fs, FLT_MAX, 0.0f, kTabs[i]).x + pad_x * 2.0f;
                total += widths[i];
            }
            const ImVec2 box_min(bar_pos.x + (bar_w - total) * 0.5f, mid_y - seg_h * 0.5f);
            const float r = std::min(ImGui::GetStyle().FrameRounding + 2.0f * sc, seg_h * 0.5f);
            dl->AddRectFilled(box_min, ImVec2(box_min.x + total, box_min.y + seg_h), Theme::Col(pal.raised), r);

            float x = box_min.x + inset;
            for (int i = 0; i < IM_ARRAYSIZE(kTabs); ++i) {
                const ImVec2 a(x, box_min.y + inset), b(x + widths[i], box_min.y + seg_h - inset);
                ImGui::SetCursorScreenPos(a);
                ImGui::PushID(i);
                const bool clicked = ImGui::InvisibleButton("##tab", ImVec2(b.x - a.x, b.y - a.y));
                const bool hovered = ImGui::IsItemHovered();
                ImGui::PopID();
                if (clicked) view = i;

                const bool active = view == i;
                if (active) {
                    dl->AddRectFilled(a, b, Theme::Col(pal.dark ? pal.hover : pal.surface), r - inset * 0.5f);
                    if (!pal.dark)
                        dl->AddRect(a, b, Theme::Col(pal.border), r - inset * 0.5f);
                }
                const ImVec4 text = active ? pal.text : (hovered ? pal.text : pal.text_dim);
                const float tw = widths[i] - pad_x * 2.0f;
                dl->AddText(font, fs, ImVec2(a.x + (b.x - a.x - tw) * 0.5f, mid_y - fs * 0.5f), Theme::Col(text), kTabs[i]);
                x += widths[i];
            }
        }

        // ---- Right: vehicle mode/arming + connection pill ----
        {
            const backend::ConnectionState state = backend::connection_state;
            const char* state_name = backend::connection_state_name(state);

            ImGui::PushFont(Theme::Get(Theme::Font::Small));
            const float pill_w = ImGui::CalcTextSize(state_name).x + 8.0f * sc * 2.0f + 3.0f * sc * 2.0f + 6.0f * sc;
            ImGui::PopFont();
            float x = bar_pos.x + bar_w - pill_w - 14.0f * sc;
            ImGui::SetCursorScreenPos(ImVec2(x, mid_y - ImGui::GetFrameHeight() * 0.5f));
            Theme::Pill(state_name, StateColor(state));

            if (backend::mavsdk_connected) {
                std::string mode = backend::flight_mode();
                if (mode.empty()) mode = "--";
                const bool armed = backend::Is_armed;
                char info[96];
                snprintf(info, sizeof(info), "%s  \xC2\xB7  %s", mode.c_str(), armed ? "Armed" : "Disarmed");
                const float tw = ImGui::CalcTextSize(info).x;
                x -= tw + 14.0f * sc;
                dl->AddText(ImVec2(x, mid_y - ImGui::GetFontSize() * 0.5f),
                            Theme::Col(armed ? pal.warn : pal.text_dim), info);
            }
        }
        ImGui::EndMainMenuBar();
    }

    // A borderless window that fills the area under the top bar (for the non-docking tabs).
    static bool BeginFullView(const char* name, bool just_opened)
    {
        if (just_opened)
            ImGui::SetNextWindowFocus();  // bring it in front of the (hidden) Flight dockspace
        const ImGuiViewport* viewport = ImGui::GetMainViewport();
        ImGui::SetNextWindowPos(viewport->WorkPos);
        ImGui::SetNextWindowSize(viewport->WorkSize);
        ImGui::SetNextWindowViewport(viewport->ID);
        const ImGuiWindowFlags flags = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove
                                     | ImGuiWindowFlags_NoDocking | ImGuiWindowFlags_NoSavedSettings;
        ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
        const bool open = ImGui::Begin(name, nullptr, flags);
        ImGui::PopStyleVar();
        return open;
    }

    void Mycode() {
        int& view = Settings::Get().last_view;
        static int shown_view = -1;
        const bool view_changed = view != shown_view;
        shown_view = view;

        // The dockspaces stay alive in every tab so each layout is kept while hidden.
        ShowMainDockSpace(view == ViewFlight, view == ViewMissionPlan);
        TopBar(view);
        MissionPlan::Update();

        if (view == ViewMissionPlan) {
            MissionPlan::ShowWindows();
            return;
        }
        if (view == ViewSettings) {
            if (BeginFullView("##settings_view", view_changed))
                Settings::ShowView();
            ImGui::End();
            return;
        }

        Settings::FlightWindows& w = Settings::Get().windows;

        // ---- Read telemetry once per frame ----
        const bool  live      = backend::mavsdk_connected;
        const float roll      = Load(backend::Attitude_roll_deg);
        const float pitch     = Load(backend::Attitude_pitch_deg);
        float heading         = Load(backend::Heading_deg);
        if (!Valid(heading)) heading = Load(backend::Attitude_yaw_deg);
        float airspeed        = Load(backend::Airspeed_m_s);
        if (!Valid(airspeed)) airspeed = Load(backend::Groundspeed_m_s);
        float climb           = Load(backend::Climb_rate_m_s);
        if (!Valid(climb) && Valid(Load(backend::Velocity_z_m_s))) climb = -Load(backend::Velocity_z_m_s);
        const float rel_alt   = Load(backend::Position_relative_altitude);

        if (live && Valid(roll) && Valid(pitch))
            AttitudeIndicator::SetAttitude(pitch, roll);

        // ---- Gauges ----
        char airspeed_txt[16], climb_txt[16], alt_txt[24], heading_txt[16], roll_txt[24];
        Fmt(airspeed_txt, sizeof(airspeed_txt), "%.1f", airspeed);
        Fmt(climb_txt,    sizeof(climb_txt),    "%+.1f", climb);
        Fmt(alt_txt,      sizeof(alt_txt),      "%.1f m", rel_alt);
        Fmt(heading_txt,  sizeof(heading_txt),  "%03.0f", Valid(heading) ? std::fmod(heading + 360.0f, 360.0f) : heading);
        Fmt(roll_txt,     sizeof(roll_txt),     "%+.1f deg", roll);

        // Readout positions are measured from the dial images (fractions of the image size).
        const ImU32 dark  = IM_COL32(20, 25, 35, 255);
        const ImU32 light = IM_COL32(230, 240, 245, 255);
        GaugeWindow(kAirSpeedTitle,      &w.air_speed,                airspeed_bg,      airspeed_hand,
                    Needle::Airspeed(airspeed), { airspeed_txt, ImVec2(0.495f, 0.793f), dark }, 0.934f);
        GaugeWindow(kVerticalSpeedTitle, &w.vertical_speed,      verticalspeed_bg, verticalspeed_hand,
                    Needle::Vertical(climb),    { climb_txt,    ImVec2(0.503f, 0.781f), dark });
        // There is no dedicated altimeter needle asset yet, so the airspeed needle is reused.
        GaugeWindow(kAltitudeTitle,      &w.altitude,                 altitude_bg,      airspeed_hand,
                    Needle::Altitude(rel_alt),  { alt_txt,      ImVec2(0.500f, 0.750f), light });
        GaugeWindow(kCompassTitle,       &w.compass,                  compass_bg,       compass_handle,
                    Needle::Compass(heading),   { heading_txt,  ImVec2(0.500f, 0.740f), light });
        GaugeWindow(kRollTitle,          &w.roll,                     roll_bg,          roll_handle,
                    Needle::Roll(roll),         { roll_txt,     ImVec2(0.500f, 0.800f), light });
        AttitudeIndicator::ShowWindow(&w.attitude, kGaugeFill);

        // ---- Telemetry windows ----
        ConnectionWindow(&w.connection);
        HealthWindow(&w.health);
        BatteryWindow(&w.battery);
        LocationWindow(&w.location);
        FlightDataWindow(&w.flight_data);
        MissionPlan::ShowFlightMap(&w.map);
        AircraftView::ShowWindow(&w.aircraft_3d);
        Terminal::ShowWindow(Terminal::kFlightTitle, &w.terminal);
    }
}
