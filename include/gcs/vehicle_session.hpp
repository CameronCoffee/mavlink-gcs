#pragma once

#include "gcs/command.hpp"
#include "gcs/mavlink_link.hpp"
#include "gcs/mission.hpp"
#include "gcs/telemetry.hpp"
#include "gcs/transport.hpp"

#include <chrono>
#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

namespace gcs {

// A telemetry message to ask the vehicle for, and how often.
struct StreamRequest {
    std::uint32_t message_id = 0;
    float rate_hz = 1.0F;
};

// What happened during one VehicleSession::step().
struct StepReport {
    bool connect_failed = false;   // couldn't connect; the caller decides how long to wait
    bool connected = false;        // a new connection was opened in this step
    bool connection_lost = false;  // the transport failed
    std::optional<bool> link_changed;  // vehicle heartbeats started (true) or stopped (false)
    std::optional<std::uint8_t> streams_requested_from;  // system id asked for telemetry
};

// One conversation with a vehicle: the connection, the MAVLink link, the telemetry state and the
// command and mission clients, wired together. step() runs one pass of the event loop: connect if
// needed, send the GCS heartbeat once a second, read and dispatch messages, drive resends and
// timeouts, and request telemetry while the vehicle is talking.
//
// It only reports what happened; what to do about it is up to the caller. The clock is injected.
class VehicleSession {
public:
    using Clock = std::chrono::steady_clock;
    using Now = std::function<Clock::time_point()>;

    VehicleSession(Connection& connection, std::vector<StreamRequest> streams, Now now = Clock::now);

    // The clients' send functions capture this object, so it must not be copied.
    VehicleSession(const VehicleSession&) = delete;
    VehicleSession& operator=(const VehicleSession&) = delete;

    // poll_ms: how long to wait for incoming data.
    StepReport step(int poll_ms = 50);

    bool connected() const { return connection_.connected(); }
    bool link_ok() const { return telemetry_.link_ok(now_()); }
    std::uint32_t parse_errors() const { return link_.parse_errors(); }

    const Telemetry& telemetry() const { return telemetry_; }
    CommandClient& commands() { return command_client_; }
    MissionClient& missions() { return mission_client_; }

private:
    Connection& connection_;
    std::vector<StreamRequest> streams_;
    Now now_;
    MavlinkLink link_;
    Telemetry telemetry_;
    CommandClient command_client_;
    MissionClient mission_client_;
    Clock::time_point next_heartbeat_;
    bool streams_requested_ = false;
    bool link_was_ok_ = false;
};

}  // namespace gcs
