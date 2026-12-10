#pragma once

#include "gcs/console.hpp"
#include "gcs/vehicle_session.hpp"

#include <memory>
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

    virtual ~GroundStation() = default;

    // One pass of the event loop. False if the connection couldn't be opened: wait before retrying.
    virtual bool step(int poll_ms = 50) = 0;

    virtual void execute(const std::string& line) = 0;
    virtual bool quit_requested() const = 0;
};

// The telemetry the status line shows.
std::vector<StreamRequest> ground_station_streams();

std::shared_ptr<GroundStation> make_ground_station(
    VehicleSession& session, std::string address, VehicleRegistry& vehicles, Console::Log log,
    VehicleSession::Now now = GroundStation::Clock::now);

}  // namespace gcs
