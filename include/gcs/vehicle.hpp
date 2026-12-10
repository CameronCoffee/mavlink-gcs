#pragma once

#include "gcs/command.hpp"
#include "gcs/mission.hpp"
#include "gcs/telemetry.hpp"

#include <cstdint>
#include <istream>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace gcs {

// What to do about a typed command: the steps to send, or why it is refused.
struct Plan {
    std::vector<Command> steps{};
    std::string refusal{};  // empty if there are steps to send
};

// The square mission for a kind of vehicle: its defaults and the limits on what can be typed.
// "Height" is altitude for a copter and depth for a submarine.
struct SquareSpec {
    const char* name;         // "square mission"
    const char* height_word;  // "altitude" or "depth"
    float side_m;
    float height_m;
    float min_height_m;
    float max_height_m;
};

// Everything that differs between kinds of vehicle. Implementations hold no state.
// Get one from a VehicleRegistry; callers don't need to know which kind they have.
class Vehicle {
public:
    virtual ~Vehicle() = default;

    // Name of an ArduPilot custom mode, which is numbered differently per kind of vehicle.
    virtual std::string mode_name(std::uint32_t custom_mode) const = 0;
    // The reverse, case-insensitive, e.g. "guided".
    std::optional<std::uint32_t> mode_from_name(std::string_view name) const;
    // The command that switches to a mode, labelled with this vehicle's name for it.
    Command set_mode(std::uint32_t custom_mode) const;

    // The height to show, from the altitude relative to home.
    virtual const char* height_label() const = 0;  // "alt" or "depth"
    virtual float height(float relative_altitude_m) const = 0;

    // The plan for a typed command: arm, disarm, mode, "mission fly", and the movement commands
    // of each kind of vehicle. Anything else is refused. arguments holds the rest of the line.
    Plan plan_for(std::string_view verb, std::istream& arguments, const VehicleState& state) const;

    virtual SquareSpec square_spec() const = 0;
    virtual std::vector<MissionItem> square(double latitude_deg, double longitude_deg, float side_m,
                                            float height_m) const = 0;

    // End-to-end test: if the ground station has to disarm the vehicle now that the mission is
    // done, the message to log. A vehicle that disarms itself returns nothing.
    virtual std::optional<std::string> disarm_after_mission(const VehicleState& state) const = 0;
    // End-to-end test: why the greatest height seen is not enough for this mission, if it isn't.
    virtual std::optional<std::string> height_failure(float max_height_m,
                                                      float target_m) const = 0;

private:
    // The commands that depend on the kind of vehicle: takeoff, land, rtl, surface.
    virtual Plan plan_movement(std::string_view verb, std::istream& arguments,
                                  const VehicleState& state) const = 0;
};

// Holds one vehicle of each kind and hands out the one for a HEARTBEAT type. The programs create
// one in main() and pass it to whatever needs vehicles.
class VehicleRegistry {
public:
    virtual ~VehicleRegistry() = default;

    // The one place that looks at the vehicle type. Anything that isn't a submarine is treated as
    // a copter (also before the first heartbeat, when the type is unknown).
    virtual std::shared_ptr<const Vehicle> get(std::uint8_t mav_type) const = 0;
};

std::shared_ptr<VehicleRegistry> make_vehicle_registry();

}  // namespace gcs
