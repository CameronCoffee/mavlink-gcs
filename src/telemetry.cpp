#include "gcs/telemetry.hpp"

#include <cmath>
#include <cstring>
#include <limits>
#include <numbers>

namespace gcs {

namespace {

float to_degrees(float radians) { return radians * 180.0F / std::numbers::pi_v<float>; }

}  // namespace

Telemetry::Telemetry(std::chrono::milliseconds link_timeout) : link_timeout_(link_timeout) {}

bool Telemetry::link_ok(Clock::time_point now) const {
    return last_heartbeat_.has_value() && now - *last_heartbeat_ <= link_timeout_;
}

void Telemetry::handle(const mavlink_message_t& msg, Clock::time_point now) {
    if (msg.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
        on_heartbeat(msg, now);
        return;
    }
    // Until we've locked onto a vehicle, and for any other system on the link, ignore data.
    if (!target_system_ || msg.sysid != *target_system_) {
        return;
    }

    switch (msg.msgid) {
    case MAVLINK_MSG_ID_GLOBAL_POSITION_INT: {
        mavlink_global_position_int_t p{};
        mavlink_msg_global_position_int_decode(&msg, &p);
        state_.lat_deg = p.lat / 1e7;
        state_.lon_deg = p.lon / 1e7;
        state_.alt_msl_m = static_cast<float>(p.alt) / 1000.0F;
        state_.rel_alt_m = static_cast<float>(p.relative_alt) / 1000.0F;
        break;
    }
    case MAVLINK_MSG_ID_ATTITUDE: {
        mavlink_attitude_t a{};
        mavlink_msg_attitude_decode(&msg, &a);
        state_.roll_deg = to_degrees(a.roll);
        state_.pitch_deg = to_degrees(a.pitch);
        state_.yaw_deg = to_degrees(a.yaw);
        break;
    }
    case MAVLINK_MSG_ID_VFR_HUD: {
        mavlink_vfr_hud_t h{};
        mavlink_msg_vfr_hud_decode(&msg, &h);
        state_.groundspeed_mps = h.groundspeed;
        state_.climb_mps = h.climb;
        state_.heading_deg = h.heading;
        break;
    }
    case MAVLINK_MSG_ID_SYS_STATUS: {
        mavlink_sys_status_t s{};
        mavlink_msg_sys_status_decode(&msg, &s);
        if (s.voltage_battery != std::numeric_limits<std::uint16_t>::max()) {  // UINT16_MAX = unknown
            state_.battery_v = static_cast<float>(s.voltage_battery) / 1000.0F;
        }
        if (s.battery_remaining >= 0) {  // -1 = unknown
            state_.battery_pct = s.battery_remaining;
        }
        break;
    }
    case MAVLINK_MSG_ID_GPS_RAW_INT: {
        mavlink_gps_raw_int_t g{};
        mavlink_msg_gps_raw_int_decode(&msg, &g);
        state_.gps_fix_type = g.fix_type;
        if (g.satellites_visible != std::numeric_limits<std::uint8_t>::max()) {  // 255 = unknown
            state_.satellites = g.satellites_visible;
        }
        break;
    }
    case MAVLINK_MSG_ID_MISSION_CURRENT: {
        mavlink_mission_current_t c{};
        mavlink_msg_mission_current_decode(&msg, &c);
        state_.mission_current = static_cast<int>(c.seq);
        // total is a MAVLink 2 extension: 0 when the sender doesn't fill it, UINT16_MAX = unknown
        if (c.total != 0 && c.total != std::numeric_limits<std::uint16_t>::max()) {
            state_.mission_total = static_cast<int>(c.total);
        }
        break;
    }
    case MAVLINK_MSG_ID_MISSION_ITEM_REACHED: {
        mavlink_mission_item_reached_t r{};
        mavlink_msg_mission_item_reached_decode(&msg, &r);
        state_.mission_last_reached = static_cast<int>(r.seq);
        break;
    }
    case MAVLINK_MSG_ID_STATUSTEXT: {
        mavlink_statustext_t t{};
        mavlink_msg_statustext_decode(&msg, &t);
        // text is not null-terminated when all 50 characters are used
        state_.last_status_text.assign(t.text, ::strnlen(t.text, sizeof t.text));
        break;
    }
    default:
        break;
    }
}

void Telemetry::on_heartbeat(const mavlink_message_t& msg, Clock::time_point now) {
    mavlink_heartbeat_t hb{};
    mavlink_msg_heartbeat_decode(&msg, &hb);

    // Only autopilot heartbeats identify a vehicle (GCSs, cameras etc. also send heartbeats).
    if (hb.autopilot == MAV_AUTOPILOT_INVALID) {
        return;
    }
    if (!target_system_) {
        target_system_ = msg.sysid;
    } else if (msg.sysid != *target_system_) {
        return;
    }

    last_heartbeat_ = now;
    state_.system_id = msg.sysid;
    state_.component_id = msg.compid;
    state_.mav_type = hb.type;
    state_.autopilot = hb.autopilot;
    state_.custom_mode = hb.custom_mode;
    state_.system_status = hb.system_status;
    state_.armed = (hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
}

std::string copter_mode_name(std::uint32_t custom_mode) {
    switch (custom_mode) {
    case 0: return "STABILIZE";
    case 1: return "ACRO";
    case 2: return "ALT_HOLD";
    case 3: return "AUTO";
    case 4: return "GUIDED";
    case 5: return "LOITER";
    case 6: return "RTL";
    case 7: return "CIRCLE";
    case 9: return "LAND";
    case 11: return "DRIFT";
    case 13: return "SPORT";
    case 14: return "FLIP";
    case 15: return "AUTOTUNE";
    case 16: return "POSHOLD";
    case 17: return "BRAKE";
    case 18: return "THROW";
    case 21: return "SMART_RTL";
    default: return "MODE(" + std::to_string(custom_mode) + ")";
    }
}

std::string sub_mode_name(std::uint32_t custom_mode) {
    switch (custom_mode) {
    case 0: return "STABILIZE";
    case 1: return "ACRO";
    case 2: return "ALT_HOLD";  // depth hold
    case 3: return "AUTO";
    case 4: return "GUIDED";
    case 7: return "CIRCLE";
    case 9: return "SURFACE";
    case 16: return "POSHOLD";
    case 19: return "MANUAL";
    default: return "MODE(" + std::to_string(custom_mode) + ")";
    }
}

std::string mode_name(std::uint8_t mav_type, std::uint32_t custom_mode) {
    return is_submarine(mav_type) ? sub_mode_name(custom_mode) : copter_mode_name(custom_mode);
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

}  // namespace gcs
