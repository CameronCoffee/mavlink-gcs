#pragma once

#include "gcs/command.hpp"
#include "gcs/mission.hpp"
#include "gcs/telemetry.hpp"
#include "gcs/vehicle.hpp"

#include <chrono>
#include <cstdint>
#include <functional>
#include <iosfwd>
#include <string>
#include <vector>

namespace gcs {

// One-line vehicle status: mode, armed, position, altitude, speeds, battery, GPS, waypoint.
std::string status_line(const VehicleState& s, const Vehicle& vehicle);

// The ground station's typed commands: parses a line, checks it against the vehicle state,
// and sends it through the command and mission clients.
//
// Dependencies are injected: the real Telemetry and clients (which send through their own
// injected functions), a log function for all output, and a clock. No terminal, socket or
// vehicle is needed, so every command is unit tested.
class Console {
public:
    using Clock = std::chrono::steady_clock;
    using Log = std::function<void(const std::string&)>;
    using Now = std::function<Clock::time_point()>;

    Console(const Telemetry& telemetry, CommandClient& command_client, MissionClient& mission_client,
            VehicleFactoryGenerator& vehicles, Log log, Now now = Clock::now);

    // The callbacks given to the clients capture this object, so it must not be copied.
    Console(const Console&) = delete;
    Console& operator=(const Console&) = delete;

    // Runs one typed line: help, status, watch on|off, arm, disarm, mode <name>, takeoff [m],
    // land, rtl, mission square [side] [alt], mission show, mission fly, quit.
    void execute(const std::string& line);

    bool watch() const { return watch_; }  // print the status line every second
    bool quit_requested() const { return quit_; }

    // The status line for the vehicle as it is now.
    std::string status() const;

    static const char* help();

private:
    void mission(std::istream& args);
    void upload_square(std::uint8_t target, float side_m, float height_m);
    void show_mission(std::uint8_t target);
    void submit(std::vector<Command> steps);
    void report(const CommandResult& result) const;

    const Telemetry& telemetry_;
    CommandClient& command_client_;
    MissionClient& mission_client_;
    VehicleFactoryGenerator& vehicles_;
    Log log_;
    Now now_;
    bool watch_ = true;
    bool quit_ = false;
};

}  // namespace gcs
