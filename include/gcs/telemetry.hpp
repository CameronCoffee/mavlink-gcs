#pragma once

#include "gcs/mavlink.hpp"

#include <memory>
#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

namespace gcs {

// Latest known state of one vehicle, in display units.
struct VehicleState {
    // Identity and status (HEARTBEAT)
    std::uint8_t system_id = 0;
    std::uint8_t component_id = 0;
    std::uint8_t mav_type = 0;
    std::uint8_t autopilot = 0;
    std::uint32_t custom_mode = 0;
    std::uint8_t system_status = 0;
    bool armed = false;

    // Position (GLOBAL_POSITION_INT)
    double latitude_deg = 0.0;
    double longitude_deg = 0.0;
    float altitude_msl_m = 0.0F;
    float relative_altitude_m = 0.0F;

    // Attitude (ATTITUDE)
    float roll_deg = 0.0F;
    float pitch_deg = 0.0F;
    float yaw_deg = 0.0F;

    // Flight data (VFR_HUD)
    float groundspeed_mps = 0.0F;
    float climb_mps = 0.0F;
    int heading_deg = 0;

    // Power (SYS_STATUS)
    std::optional<float> battery_v;
    std::optional<int> battery_percent;

    // GPS (GPS_RAW_INT)
    std::uint8_t gps_fix_type = 0;
    std::optional<int> satellites;

    // Mission progress (MISSION_CURRENT, MISSION_ITEM_REACHED)
    std::optional<int> mission_current;
    std::optional<int> mission_total;
    std::optional<int> mission_last_reached;

    // Latest STATUSTEXT from the vehicle (pre-arm failures, mode changes...)
    std::string last_status_text;
};

// Applies decoded MAVLink messages to a VehicleState and tracks link health.
// Pure logic, no I/O: time is passed in so tests can control it.
class Telemetry {
public:
    using Clock = std::chrono::steady_clock;

    virtual ~Telemetry() = default;

    virtual void handle(const mavlink_message_t& message, Clock::time_point now) = 0;

    virtual const VehicleState& state() const = 0;

    // System id of the vehicle we locked onto (first autopilot heartbeat seen).
    virtual std::optional<std::uint8_t> target_system() const = 0;

    // True while vehicle heartbeats keep arriving within the timeout.
    virtual bool link_ok(Clock::time_point now) const = 0;
};

std::shared_ptr<Telemetry> make_telemetry(
    std::chrono::milliseconds link_timeout = std::chrono::seconds(3));

// Modes that plans use on both kinds of vehicle: ArduCopter and ArduSub number them the same.
namespace ardupilot_mode {
inline constexpr std::uint32_t kAuto = 3;
inline constexpr std::uint32_t kGuided = 4;
}  // namespace ardupilot_mode

// Other custom mode numbers. Names for all of them are in Copter and Submarine (vehicle.hpp).
namespace copter_mode {
using ardupilot_mode::kAuto;
using ardupilot_mode::kGuided;
inline constexpr std::uint32_t kLoiter = 5;
inline constexpr std::uint32_t kRtl = 6;
inline constexpr std::uint32_t kLand = 9;
}  // namespace copter_mode

namespace sub_mode {
inline constexpr std::uint32_t kSurface = 9;  // ArduCopter uses 9 for LAND
inline constexpr std::uint32_t kManual = 19;
}  // namespace sub_mode

// GPS_FIX_TYPE as short text ("NO FIX", "2D", "3D", "RTK"...).
std::string gps_fix_name(std::uint8_t fix_type);

}  // namespace gcs
