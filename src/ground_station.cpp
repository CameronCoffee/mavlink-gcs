#include "gcs/ground_station.hpp"

#include <utility>

namespace gcs {

std::vector<StreamRequest> ground_station_streams() {
    return {{MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 4}, {MAVLINK_MSG_ID_ATTITUDE, 4},
            {MAVLINK_MSG_ID_VFR_HUD, 4},             {MAVLINK_MSG_ID_SYS_STATUS, 1},
            {MAVLINK_MSG_ID_GPS_RAW_INT, 1},         {MAVLINK_MSG_ID_MISSION_CURRENT, 1}};
}

namespace {

class GroundStationImpl final : public GroundStation {
public:
    GroundStationImpl(VehicleSession& session, std::string address, VehicleRegistry& vehicles,
                      Console::Log log, VehicleSession::Now now);

    bool step(int poll_ms) override;
    void execute(const std::string& line) override { console_->execute(line); }
    bool quit_requested() const override { return console_->quit_requested(); }

private:
    void report_vehicle();

    VehicleSession& session_;
    std::string address_;
    Console::Log log_;
    VehicleSession::Now now_;
    std::shared_ptr<PlanExecutor> executor_;
    std::shared_ptr<MissionService> missions_;
    std::shared_ptr<Console> console_;
    Clock::time_point connected_at_;
    Clock::time_point next_status_;
    bool warned_silent_ = false;
    std::string last_text_;
    std::optional<int> last_mission_current_;
    std::optional<int> last_mission_reached_;
};

}  // namespace

GroundStationImpl::GroundStationImpl(VehicleSession& session, std::string address,
                             VehicleRegistry& vehicles, Console::Log log,
                             VehicleSession::Now now)
    : session_(session), address_(std::move(address)), log_(std::move(log)), now_(std::move(now)),
      executor_(make_plan_executor(session_.telemetry(), session_.commands(), log_, now_)),
      missions_(make_mission_service(session_.missions(), now_)),
      console_(make_console(session_.telemetry(), *executor_, *missions_, vehicles, log_, now_)),
      connected_at_(now_()), next_status_(now_() + std::chrono::seconds(1)) {}

bool GroundStationImpl::step(int poll_ms) {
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
        if (session_.link_ok() && console_->watch()) {
            log_(console_->status());
        }
    }
    return true;
}

// Logs what is new in the vehicle state: status text and mission progress.
void GroundStationImpl::report_vehicle() {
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

std::shared_ptr<GroundStation> make_ground_station(VehicleSession& session, std::string address,
                                                   VehicleRegistry& vehicles, Console::Log log,
                                                   VehicleSession::Now now) {
    return std::make_shared<GroundStationImpl>(session, std::move(address), vehicles,
                                               std::move(log), std::move(now));
}

}  // namespace gcs
