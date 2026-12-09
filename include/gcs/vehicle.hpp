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
    std::vector<Command> steps;
    std::string refusal;  // empty if there are steps to send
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
// Get one from a VehicleFactory; callers don't need to know which kind they have.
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
    virtual float height(float rel_alt_m) const = 0;

    // The movement commands: takeoff, land, rtl, surface. args holds the rest of the line.
    virtual Plan command(std::string_view verb, std::istream& args,
                         const VehicleState& s) const = 0;

    virtual SquareSpec square_spec() const = 0;
    virtual std::vector<MissionItem> square(double lat_deg, double lon_deg, float side_m,
                                            float height_m) const = 0;

    // End-to-end test: if the ground station has to disarm the vehicle now that the mission is
    // done, the message to log. A vehicle that disarms itself returns nothing.
    virtual std::optional<std::string> disarm_after_mission(const VehicleState& s) const = 0;
    // End-to-end test: why the greatest height seen is not enough for this mission, if it isn't.
    virtual std::optional<std::string> height_failure(float max_height_m,
                                                      float target_m) const = 0;
};

// Provides one kind of vehicle: make() creates it the first time and returns the same one after
// that. Not thread-safe, like the rest of the ground station.
class VehicleFactory {
public:
    virtual ~VehicleFactory() = default;
    std::shared_ptr<const Vehicle> make();

private:
    virtual std::shared_ptr<const Vehicle> create() const = 0;

    std::shared_ptr<const Vehicle> cached_;
};

// Picks the factory for a HEARTBEAT type. It owns one factory of each kind, so each cached vehicle
// lasts as long as the generator. The programs create one in main() and pass it to whatever
// needs vehicles.
class VehicleFactoryGenerator {
public:
    VehicleFactoryGenerator();

    // The one place that looks at the vehicle type. Anything that isn't a submarine is treated as
    // a copter (also before the first heartbeat, when the type is unknown).
    std::shared_ptr<VehicleFactory> factory_for(std::uint8_t mav_type) const;

private:
    std::shared_ptr<VehicleFactory> copter_;
    std::shared_ptr<VehicleFactory> submarine_;
};

}  // namespace gcs
