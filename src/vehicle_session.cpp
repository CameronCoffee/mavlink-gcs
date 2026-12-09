#include "gcs/vehicle_session.hpp"

#include <utility>

namespace gcs {

VehicleSession::VehicleSession(Connection& connection, std::vector<StreamRequest> streams, Now now)
    : connection_(connection), streams_(std::move(streams)), now_(std::move(now)), link_(connection),
      command_client_([this](const mavlink_command_long_t& c) { return link_.send_command(c); }),
      mission_client_(link_.system_id(), link_.component_id(), link_.channel(),
                      [this](const mavlink_message_t& m) { return link_.send(m); }),
      next_heartbeat_(now_()) {}

StepReport VehicleSession::step(int poll_ms) {
    StepReport report;
    if (!connection_.connected()) {
        if (!connection_.connect()) {
            report.connect_failed = true;
            return report;
        }
        report.connected = true;
        link_.reset_parser();  // drop any half message from a previous connection
        streams_requested_ = false;
    }

    if (const auto now = now_(); now >= next_heartbeat_) {
        link_.send_heartbeat();
        next_heartbeat_ = now + std::chrono::seconds(1);
    }

    if (!link_.poll(poll_ms, [this](const mavlink_message_t& msg) {
            const auto t = now_();
            telemetry_.handle(msg, t);
            command_client_.handle(msg, t);
            mission_client_.handle(msg, t);
        })) {
        report.connection_lost = true;
        return report;
    }
    command_client_.tick(now_());
    mission_client_.tick(now_());

    const bool ok = link_ok();
    if (ok != link_was_ok_) {
        link_was_ok_ = ok;
        report.link_changed = ok;
        if (!ok) {
            streams_requested_ = false;  // re-request when the vehicle comes back
        }
    }

    // While the vehicle is talking to us, make sure it streams the telemetry we use.
    if (const auto target = telemetry_.target_system(); ok && target && !streams_requested_) {
        for (const auto& stream : streams_) {
            link_.request_message_interval(*target, MAV_COMP_ID_AUTOPILOT1, stream.message_id,
                                           stream.rate_hz);
        }
        streams_requested_ = true;
        report.streams_requested_from = *target;
    }
    return report;
}

}  // namespace gcs
