#include "gcs/telemetry.hpp"

#include <cmath>
#include <cstring>
#include <limits>
#include <numbers>

namespace gcs {

namespace {

float to_degrees(float radians) { return radians * 180.0F / std::numbers::pi_v<float>; }

}  // namespace

namespace {

class TelemetryImpl final : public Telemetry {
public:
    explicit TelemetryImpl(std::chrono::milliseconds link_timeout);

    void handle(const mavlink_message_t& message, Clock::time_point now) override;
    const VehicleState& state() const override { return state_; }
    std::optional<std::uint8_t> target_system() const override { return target_system_; }
    bool link_ok(Clock::time_point now) const override;

private:
    void on_heartbeat(const mavlink_message_t& message, Clock::time_point now);

    std::chrono::milliseconds link_timeout_;
    std::optional<std::uint8_t> target_system_;
    std::optional<Clock::time_point> last_heartbeat_;
    VehicleState state_;
};

}  // namespace

TelemetryImpl::TelemetryImpl(std::chrono::milliseconds link_timeout) : link_timeout_(link_timeout) {}

bool TelemetryImpl::link_ok(Clock::time_point now) const {
    return last_heartbeat_.has_value() && now - *last_heartbeat_ <= link_timeout_;
}

void TelemetryImpl::handle(const mavlink_message_t& message, Clock::time_point now) {
    if (message.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
        on_heartbeat(message, now);
        return;
    }
    // Until we've locked onto a vehicle, and for any other system on the link, ignore data.
    if (!target_system_ || message.sysid != *target_system_) {
        return;
    }

    switch (message.msgid) {
    case MAVLINK_MSG_ID_GLOBAL_POSITION_INT: {
        mavlink_global_position_int_t position{};
        mavlink_msg_global_position_int_decode(&message, &position);
        state_.latitude_deg = position.lat / 1e7;
        state_.longitude_deg = position.lon / 1e7;
        state_.altitude_msl_m = static_cast<float>(position.alt) / 1000.0F;
        state_.relative_altitude_m = static_cast<float>(position.relative_alt) / 1000.0F;
        break;
    }
    case MAVLINK_MSG_ID_ATTITUDE: {
        mavlink_attitude_t attitude{};
        mavlink_msg_attitude_decode(&message, &attitude);
        state_.roll_deg = to_degrees(attitude.roll);
        state_.pitch_deg = to_degrees(attitude.pitch);
        state_.yaw_deg = to_degrees(attitude.yaw);
        break;
    }
    case MAVLINK_MSG_ID_VFR_HUD: {
        mavlink_vfr_hud_t hud{};
        mavlink_msg_vfr_hud_decode(&message, &hud);
        state_.groundspeed_mps = hud.groundspeed;
        state_.climb_mps = hud.climb;
        state_.heading_deg = hud.heading;
        break;
    }
    case MAVLINK_MSG_ID_SYS_STATUS: {
        mavlink_sys_status_t system_status{};
        mavlink_msg_sys_status_decode(&message, &system_status);
        if (system_status.voltage_battery != std::numeric_limits<std::uint16_t>::max()) {  // UINT16_MAX = unknown
            state_.battery_v = static_cast<float>(system_status.voltage_battery) / 1000.0F;
        }
        if (system_status.battery_remaining >= 0) {  // -1 = unknown
            state_.battery_percent = system_status.battery_remaining;
        }
        break;
    }
    case MAVLINK_MSG_ID_GPS_RAW_INT: {
        mavlink_gps_raw_int_t gps_raw{};
        mavlink_msg_gps_raw_int_decode(&message, &gps_raw);
        state_.gps_fix_type = gps_raw.fix_type;
        if (gps_raw.satellites_visible != std::numeric_limits<std::uint8_t>::max()) {  // 255 = unknown
            state_.satellites = gps_raw.satellites_visible;
        }
        break;
    }
    case MAVLINK_MSG_ID_MISSION_CURRENT: {
        mavlink_mission_current_t current{};
        mavlink_msg_mission_current_decode(&message, &current);
        state_.mission_current = static_cast<int>(current.seq);
        // total is a MAVLink 2 extension: 0 when the sender doesn't fill it, UINT16_MAX = unknown
        if (current.total != 0 && current.total != std::numeric_limits<std::uint16_t>::max()) {
            state_.mission_total = static_cast<int>(current.total);
        }
        break;
    }
    case MAVLINK_MSG_ID_MISSION_ITEM_REACHED: {
        mavlink_mission_item_reached_t reached{};
        mavlink_msg_mission_item_reached_decode(&message, &reached);
        state_.mission_last_reached = static_cast<int>(reached.seq);
        break;
    }
    case MAVLINK_MSG_ID_STATUSTEXT: {
        mavlink_statustext_t status{};
        mavlink_msg_statustext_decode(&message, &status);
        // text is not null-terminated when all 50 characters are used
        state_.last_status_text.assign(status.text, ::strnlen(status.text, sizeof status.text));
        break;
    }
    default:
        break;
    }
}

void TelemetryImpl::on_heartbeat(const mavlink_message_t& message, Clock::time_point now) {
    mavlink_heartbeat_t heartbeat{};
    mavlink_msg_heartbeat_decode(&message, &heartbeat);

    // Only autopilot heartbeats identify a vehicle (GCSs, cameras etc. also send heartbeats).
    if (heartbeat.autopilot == MAV_AUTOPILOT_INVALID) {
        return;
    }
    if (!target_system_) {
        target_system_ = message.sysid;
    } else if (message.sysid != *target_system_) {
        return;
    }

    last_heartbeat_ = now;
    state_.system_id = message.sysid;
    state_.component_id = message.compid;
    state_.mav_type = heartbeat.type;
    state_.autopilot = heartbeat.autopilot;
    state_.custom_mode = heartbeat.custom_mode;
    state_.system_status = heartbeat.system_status;
    state_.armed = (heartbeat.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
}

std::string gps_fix_name(std::uint8_t fix_type) {
    switch (fix_type) {
    case GPS_FIX_TYPE_NO_GPS: return "NO GPS";
    case GPS_FIX_TYPE_NO_FIX: return "NO FIX";
    case GPS_FIX_TYPE_2D_FIX: return "2D";
    case GPS_FIX_TYPE_3D_FIX: return "3D";
    case GPS_FIX_TYPE_DGPS: return "DGPS";
    case GPS_FIX_TYPE_RTK_FLOAT: return "RTK FLOAT";
    case GPS_FIX_TYPE_RTK_FIXED: return "RTK FIXED";
    default: return "FIX(" + std::to_string(fix_type) + ")";
    }
}

std::shared_ptr<Telemetry> make_telemetry(std::chrono::milliseconds link_timeout) {
    return std::make_shared<TelemetryImpl>(link_timeout);
}

}  // namespace gcs
