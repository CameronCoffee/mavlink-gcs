#pragma once

#include "gcs/mavlink.hpp"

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
    double lat_deg = 0.0;
    double lon_deg = 0.0;
    float alt_msl_m = 0.0F;
    float rel_alt_m = 0.0F;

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
    std::optional<int> battery_pct;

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

    explicit Telemetry(std::chrono::milliseconds link_timeout = std::chrono::seconds(3));

    void handle(const mavlink_message_t& msg, Clock::time_point now);

    const VehicleState& state() const { return state_; }

    // System id of the vehicle we locked onto (first autopilot heartbeat seen).
    std::optional<std::uint8_t> target_system() const { return target_system_; }

    // True while vehicle heartbeats keep arriving within the timeout.
    bool link_ok(Clock::time_point now) const;

private:
    void on_heartbeat(const mavlink_message_t& msg, Clock::time_point now);

    std::chrono::milliseconds link_timeout_;
    std::optional<std::uint8_t> target_system_;
    std::optional<Clock::time_point> last_heartbeat_;
    VehicleState state_;
};

// ArduCopter custom_mode numbers (HEARTBEAT.custom_mode, MAV_CMD_DO_SET_MODE param2) used here.
namespace copter_mode {
inline constexpr std::uint32_t kAuto = 3;
inline constexpr std::uint32_t kGuided = 4;
inline constexpr std::uint32_t kLoiter = 5;
inline constexpr std::uint32_t kRtl = 6;
inline constexpr std::uint32_t kLand = 9;
}  // namespace copter_mode

// ArduSub custom_mode numbers that mean something different from ArduCopter's.
namespace sub_mode {
inline constexpr std::uint32_t kSurface = 9;  // ArduCopter uses 9 for LAND
inline constexpr std::uint32_t kManual = 19;
}  // namespace sub_mode

// True for an underwater vehicle (HEARTBEAT.type).
inline bool is_submarine(std::uint8_t mav_type) { return mav_type == MAV_TYPE_SUBMARINE; }

// ArduCopter flight mode name for HEARTBEAT.custom_mode.
std::string copter_mode_name(std::uint32_t custom_mode);

// ArduSub mode name for HEARTBEAT.custom_mode.
std::string sub_mode_name(std::uint32_t custom_mode);

// Mode name for the kind of vehicle: ArduSub's for a submarine, otherwise ArduCopter's.
std::string mode_name(std::uint8_t mav_type, std::uint32_t custom_mode);

// GPS_FIX_TYPE as short text ("NO FIX", "2D", "3D", "RTK"...).
std::string gps_fix_name(std::uint8_t fix_type);

}  // namespace gcs
