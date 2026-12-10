#include "gcs/vehicle_session.hpp"

#include <utility>

namespace gcs {

namespace {

class VehicleSessionImpl final : public VehicleSession {
public:
    VehicleSessionImpl(Connection& connection, std::vector<StreamRequest> streams, Now now);

    // The clients' send functions capture this object, so it must not be copied.
    VehicleSessionImpl(const VehicleSessionImpl&) = delete;
    VehicleSessionImpl& operator=(const VehicleSessionImpl&) = delete;

    StepReport step(int poll_ms) override;
    bool connected() const override { return connection_.connected(); }
    bool link_ok() const override { return telemetry_->link_ok(now_()); }
    std::uint32_t parse_errors() const override { return link_->parse_errors(); }
    const Telemetry& telemetry() const override { return *telemetry_; }
    CommandClient& commands() override { return *command_client_; }
    MissionClient& missions() override { return *mission_client_; }

private:
    Connection& connection_;
    std::vector<StreamRequest> streams_;
    Now now_;
    std::shared_ptr<MavlinkLink> link_;
    std::shared_ptr<Telemetry> telemetry_;
    std::shared_ptr<CommandClient> command_client_;
    std::shared_ptr<MissionClient> mission_client_;
    Clock::time_point next_heartbeat_;
    bool streams_requested_ = false;
    bool link_was_ok_ = false;
};

}  // namespace

VehicleSessionImpl::VehicleSessionImpl(Connection& connection, std::vector<StreamRequest> streams,
                                       Now now)
    : connection_(connection), streams_(std::move(streams)), now_(std::move(now)),
      link_(make_mavlink_link(connection)), telemetry_(make_telemetry()),
      command_client_(make_command_client(
          [this](const mavlink_command_long_t& command) { return link_->send_command(command); })),
      mission_client_(make_mission_client(
          link_->system_id(), link_->component_id(), link_->channel(),
          [this](const mavlink_message_t& message) { return link_->send(message); })),
      next_heartbeat_(now_()) {}

StepReport VehicleSessionImpl::step(int poll_ms) {
    StepReport report;
    if (!connection_.connected()) {
        if (!connection_.connect()) {
            report.connect_failed = true;
            return report;
        }
        report.connected = true;
        link_->reset_parser();  // drop any half message from a previous connection
        streams_requested_ = false;
    }

    if (const auto now = now_(); now >= next_heartbeat_) {
        link_->send_heartbeat();
        next_heartbeat_ = now + std::chrono::seconds(1);
    }

    if (!link_->poll(poll_ms, [this](const mavlink_message_t& message) {
            const auto received_at = now_();
            telemetry_->handle(message, received_at);
            command_client_->handle(message, received_at);
            mission_client_->handle(message, received_at);
        })) {
        report.connection_lost = true;
        return report;
    }
    command_client_->tick(now_());
    mission_client_->tick(now_());

    const bool ok = link_ok();
    if (ok != link_was_ok_) {
        link_was_ok_ = ok;
        report.link_changed = ok;
        if (!ok) {
            streams_requested_ = false;  // re-request when the vehicle comes back
        }
    }

    // While the vehicle is talking to us, make sure it streams the telemetry we use.
    if (const auto target = telemetry_->target_system(); ok && target && !streams_requested_) {
        for (const auto& stream : streams_) {
            link_->request_message_interval(*target, MAV_COMP_ID_AUTOPILOT1, stream.message_id,
                                           stream.rate_hz);
        }
        streams_requested_ = true;
        report.streams_requested_from = *target;
    }
    return report;
}

std::shared_ptr<VehicleSession> make_vehicle_session(Connection& connection,
                                                     std::vector<StreamRequest> streams,
                                                     VehicleSession::Now now) {
    return std::make_shared<VehicleSessionImpl>(connection, std::move(streams), std::move(now));
}

}  // namespace gcs
