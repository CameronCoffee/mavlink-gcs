#include "gcs/ground_station.hpp"

#include <utility>

namespace gcs {

std::vector<StreamRequest> GroundStation::streams() {
    return {{MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 4}, {MAVLINK_MSG_ID_ATTITUDE, 4},
            {MAVLINK_MSG_ID_VFR_HUD, 4},             {MAVLINK_MSG_ID_SYS_STATUS, 1},
            {MAVLINK_MSG_ID_GPS_RAW_INT, 1},         {MAVLINK_MSG_ID_MISSION_CURRENT, 1}};
}

GroundStation::GroundStation(VehicleSession& session, std::string address,
                             VehicleFactoryGenerator& vehicles, Console::Log log,
                             VehicleSession::Now now)
    : session_(session), address_(std::move(address)), log_(std::move(log)), now_(std::move(now)),
      console_(session_.telemetry(), session_.commands(), session_.missions(), vehicles, log_, now_),
      connected_at_(now_()), next_status_(now_() + std::chrono::seconds(1)) {}

bool GroundStation::step(int poll_ms) {
    if (!session_.connected()) {
        log_("connecting to " + address_ + " ...");
    }
    const auto report = session_.step(poll_ms);
    if (report.connect_failed) {
        log_("connect failed, retrying in 2 s");
        return false;
    }
    if (report.connected) {
        log_("TCP connected");
        connected_at_ = now_();
        warned_silent_ = false;
    }
    if (report.connection_lost) {
        log_("TCP connection lost");
        return true;
    }

    // Connected but never heard the vehicle: usually another client holds this port
    // (ArduPilot SITL serves one client per TCP port).
    if (!session_.telemetry().target_system() && !warned_silent_ &&
        now_() - connected_at_ > std::chrono::seconds(5)) {
        log_("connected but no vehicle heartbeat after 5 s - is another client using this port?");
        warned_silent_ = true;
    }
    if (report.link_changed) {
        log_(*report.link_changed ? "LINK OK (vehicle heartbeat)"
                                  : "LINK LOST (no vehicle heartbeat for 3 s)");
    }
    if (report.streams_requested_from) {
        log_("telemetry requested from system " + std::to_string(*report.streams_requested_from));
    }
    report_vehicle();

    if (now_() >= next_status_) {
        next_status_ += std::chrono::seconds(1);
        if (session_.link_ok() && console_.watch()) {
            log_(console_.status());
        }
    }
    return true;
}

// Logs what is new in the vehicle state: status text and mission progress.
void GroundStation::report_vehicle() {
    const auto& state = session_.telemetry().state();
    if (state.last_status_text != last_text_) {
        last_text_ = state.last_status_text;
        log_("vehicle: " + last_text_);
    }
    if (state.custom_mode == ardupilot_mode::kAuto && state.mission_current != last_mission_current_) {
        last_mission_current_ = state.mission_current;
        if (state.mission_current) {
            log_("mission: now on item " + std::to_string(*state.mission_current));
        }
    }
    if (state.mission_last_reached != last_mission_reached_) {
        last_mission_reached_ = state.mission_last_reached;
        if (state.mission_last_reached) {
            log_("mission: reached item " + std::to_string(*state.mission_last_reached));
        }
    }
}

}  // namespace gcs
