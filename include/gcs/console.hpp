#pragma once

#include "gcs/mission_service.hpp"
#include "gcs/plan_executor.hpp"
#include "gcs/telemetry.hpp"
#include "gcs/vehicle.hpp"

#include <memory>
#include <chrono>
#include <cstdint>
#include <functional>
#include <iosfwd>
#include <string>
#include <vector>

namespace gcs {

// One-line vehicle status: mode, armed, position, altitude, speeds, battery, GPS, waypoint.
std::string status_line(const VehicleState& state, const Vehicle& vehicle);

// The ground station's typed commands: parses a line, asks the vehicle for a plan or the mission
// service for a transfer, and prints what comes back.
//
// Dependencies are injected: Telemetry, the PlanExecutor, the MissionService, a log function for all output, and a clock. No terminal, socket or
// vehicle is needed, so every command is unit tested.
class Console {
public:
    using Clock = std::chrono::steady_clock;
    using Log = std::function<void(const std::string&)>;
    using Now = std::function<Clock::time_point()>;

    virtual ~Console() = default;

    // Runs one typed line: help, status, watch on|off, arm, disarm, mode <name>, takeoff [m],
    // land, rtl, mission square [side] [alt], mission show, mission fly, quit.
    virtual void execute(const std::string& line) = 0;

    virtual bool watch() const = 0;  // print the status line every second
    virtual bool quit_requested() const = 0;

    // The status line for the vehicle as it is now.
    virtual std::string status() const = 0;
};

std::shared_ptr<Console> make_console(const Telemetry& telemetry, PlanExecutor& executor,
                                      MissionService& missions, VehicleRegistry& vehicles,
                                      Console::Log log,
                                      Console::Now now = Console::Clock::now);

}  // namespace gcs
