#pragma once

#include "gcs/mavlink.hpp"
#include "gcs/transport.hpp"

#include <memory>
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

    virtual ~MavlinkLink() = default;

    // Reads whatever arrives within timeout_ms and calls handler once per complete,
    // CRC-checked message. A message split across reads is kept until the rest arrives.
    // Returns false if the transport failed.
    virtual bool poll(int timeout_ms, const Handler& handler) = 0;

    // Discards any partly received message. Call when a new connection starts, so leftover
    // bytes from the old one aren't joined to the new stream.
    virtual void reset_parser() = 0;

    // GCS heartbeat: a vehicle treats the ground station as present while these arrive (1 Hz).
    virtual bool send_heartbeat() = 0;

    // Packs and sends a COMMAND_LONG (from this link's system/component id).
    virtual bool send_command(const mavlink_command_long_t& command) = 0;

    // MAV_CMD_SET_MESSAGE_INTERVAL: ask the vehicle to stream message_id at rate_hz.
    virtual bool request_message_interval(std::uint8_t target_system, std::uint8_t target_component,
                                          std::uint32_t message_id, float rate_hz) = 0;

    // Sends an already-packed message (e.g. from MissionClient).
    virtual bool send(const mavlink_message_t& message) = 0;

    virtual std::uint8_t system_id() const = 0;
    virtual std::uint8_t component_id() const = 0;
    virtual mavlink_channel_t channel() const = 0;

    // Packets the parser dropped (bad CRC or framing), for link diagnostics.
    virtual std::uint32_t parse_errors() const = 0;
};

std::shared_ptr<MavlinkLink> make_mavlink_link(
    Transport& transport,
    std::uint8_t system_id = 255,  // conventional GCS system id
    std::uint8_t component_id = MAV_COMP_ID_MISSIONPLANNER,
    mavlink_channel_t channel = MAVLINK_COMM_0);

}  // namespace gcs
