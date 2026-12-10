#pragma once

#include "gcs/command.hpp"
#include "gcs/telemetry.hpp"

#include <vector>

// Command sequences built from the vehicle's current state: only the steps still needed.
// Submit each one as a single CommandClient::submit_sequence(), so a step that fails cancels
// the steps after it. Pure functions: no I/O, no clients.
namespace gcs::plan {

// Arm: switch to GUIDED first if needed (ArduCopter arms in GUIDED, not in AUTO).
// Empty if already armed.
std::vector<Command> arm(const VehicleState& state);

// Take off to altitude_m: GUIDED if not in it (takeoff is a GUIDED command), arm if disarmed,
// then takeoff.
std::vector<Command> takeoff(const VehicleState& state, float altitude_m);

// Fly the uploaded mission: arm (as above) if disarmed, then AUTO and MISSION_START.
std::vector<Command> fly_mission(const VehicleState& state);

}  // namespace gcs::plan
