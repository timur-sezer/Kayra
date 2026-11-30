#pragma once

// Runs the current plan on kayra-sim (the fake vehicle built with KAYRA): starts the simulator
// as a child process at the plan's start point, connects KAYRA to it, uploads the plan, arms and
// starts the mission. Telemetry then shows everywhere as from a real vehicle.

#include <functional>
#include <string>

namespace SimLauncher {
    enum class Phase { Idle, Connecting, Uploading, Arming, StartingMission, Flying, Failed };

    bool Available();            // kayra-sim was built and found
    bool Running();              // the simulator process is running (any phase but Idle/Failed)
    Phase CurrentPhase();
    std::string Status();        // one line for the GUI, e.g. "Uploading plan..."

    // `upload` uploads the plan (returns false if it could not start). Start the simulator at
    // home_lat/home_lon. Returns false (and explains in Status()) if it can't start.
    bool Start(double home_lat, double home_lon, std::function<bool()> upload);
    void Stop();                 // disconnects and stops the simulator
    void Update();               // call once per frame: advances the start-up sequence
}
