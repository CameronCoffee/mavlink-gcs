#pragma once

#include "gcs/mavlink.hpp"
#include "gcs/transport.hpp"

#include <cstdint>
#include <functional>

namespace gcs {

// MAVLink framing over a Transport: turns incoming bytes into complete messages and
// packs/sends outgoing ones. Holds no vehicle state (see Telemetry).
//
// Each link owns its receive parser state (not the MAVLink library's static per-channel
// arrays), so links never share partly received messages. Like the library, a link is not
// thread-safe: use it from one thread.
class MavlinkLink {
public:
    using Handler = std::function<void(const mavlink_message_t&)>;

    explicit MavlinkLink(Transport& transport,
                         std::uint8_t system_id = 255,  // conventional GCS system id
                         std::uint8_t component_id = MAV_COMP_ID_MISSIONPLANNER,
                         mavlink_channel_t channel = MAVLINK_COMM_0);

    // Reads whatever arrives within timeout_ms and calls handler once per complete,
    // CRC-checked message. A message split across reads is kept until the rest arrives.
    // Returns false if the transport failed.
    bool poll(int timeout_ms, const Handler& handler);

    // Discards any partly received message. Call when a new connection starts, so leftover
    // bytes from the old one aren't joined to the new stream.
    void reset_parser();

    // GCS heartbeat: a vehicle treats the ground station as present while these arrive (1 Hz).
    bool send_heartbeat();

    // Packs and sends a COMMAND_LONG (from this link's system/component id).
    bool send_command(const mavlink_command_long_t& command);

    // MAV_CMD_SET_MESSAGE_INTERVAL: ask the vehicle to stream message_id at rate_hz.
    bool request_message_interval(std::uint8_t target_system, std::uint8_t target_component,
                                  std::uint32_t message_id, float rate_hz);

    // Sends an already-packed message (e.g. from MissionClient).
    bool send(const mavlink_message_t& msg);

    std::uint8_t system_id() const { return system_id_; }
    std::uint8_t component_id() const { return component_id_; }
    mavlink_channel_t channel() const { return channel_; }

    // Packets the parser dropped (bad CRC or framing), for link diagnostics.
    std::uint32_t parse_errors() const { return parse_errors_; }

private:
    Transport& transport_;
    std::uint8_t system_id_;
    std::uint8_t component_id_;
    mavlink_channel_t channel_;  // outgoing only: the library's per-channel sequence number
    mavlink_message_t rx_message_{};  // the message being assembled
    mavlink_status_t rx_status_{};    // parser state (zero = waiting for a start byte)
    std::uint32_t parse_errors_ = 0;
};

}  // namespace gcs
