#pragma once

#include "gcs/console.hpp"
#include "gcs/vehicle_session.hpp"

#include <chrono>
#include <optional>
#include <string>
#include <vector>

namespace gcs {

// The interactive ground station without its terminal: runs the vehicle session, reports what
// happens (link changes, vehicle messages, mission progress, a status line each second) and passes
// typed lines to the Console. Output goes through the log function and the clock is injected.
class GroundStation {
public:
    using Clock = VehicleSession::Clock;

    // The telemetry the status line shows.
    static std::vector<StreamRequest> streams();

    GroundStation(VehicleSession& session, std::string address, VehicleFactoryGenerator& vehicles,
                  Console::Log log,
                  VehicleSession::Now now = Clock::now);

    // One pass of the event loop. False if the connection couldn't be opened: wait before retrying.
    bool step(int poll_ms = 50);

    void execute(const std::string& line) { console_.execute(line); }
    bool quit_requested() const { return console_.quit_requested(); }

private:
    void report_vehicle();

    VehicleSession& session_;
    std::string address_;
    Console::Log log_;
    VehicleSession::Now now_;
    Console console_;
    Clock::time_point connected_at_;
    Clock::time_point next_status_;
    bool warned_silent_ = false;
    std::string last_text_;
    std::optional<int> last_mission_current_;
    std::optional<int> last_mission_reached_;
};

}  // namespace gcs
