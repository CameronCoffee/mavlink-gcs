#include "gcs/mavlink_link.hpp"

#include <array>

namespace gcs {

MavlinkLink::MavlinkLink(Transport& transport, std::uint8_t system_id, std::uint8_t component_id,
                         mavlink_channel_t channel)
    : transport_(transport), system_id_(system_id), component_id_(component_id), channel_(channel) {}

bool MavlinkLink::poll(int timeout_ms, const Handler& handler) {
    std::array<std::uint8_t, 2048> buffer{};
    const std::ptrdiff_t n = transport_.read(buffer, timeout_ms);
    if (n < 0) {
        return false;
    }
    for (std::ptrdiff_t i = 0; i < n; ++i) {
        mavlink_message_t msg{};
        mavlink_status_t status{};
        // parse_error is an 8-bit counter: count the change, allowing wrap.
        const std::uint8_t before = rx_status_.parse_error;
        if (mavlink_parse_char_buffer(&rx_message_, &rx_status_, buffer[static_cast<std::size_t>(i)],
                                      &msg, &status) != 0) {
            handler(msg);
        }
        parse_errors_ += static_cast<std::uint8_t>(rx_status_.parse_error - before);
    }
    return true;
}

void MavlinkLink::reset_parser() {
    rx_message_ = {};
    rx_status_ = {};  // parse_errors_ keeps its running total
}

bool MavlinkLink::send_heartbeat() {
    mavlink_message_t msg{};
    mavlink_msg_heartbeat_pack_chan(system_id_, component_id_, channel_, &msg,
                                    MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID,
                                    0, 0, MAV_STATE_ACTIVE);
    return send(msg);
}

bool MavlinkLink::request_message_interval(std::uint8_t target_system, std::uint8_t target_component,
                                           std::uint32_t message_id, float rate_hz) {
    const float interval_us = rate_hz > 0.0F ? 1e6F / rate_hz : -1.0F;  // -1 = stop streaming
    mavlink_message_t msg{};
    mavlink_msg_command_long_pack_chan(system_id_, component_id_, channel_, &msg,
                                       target_system, target_component,
                                       MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                       static_cast<float>(message_id), interval_us,
                                       0, 0, 0, 0, 0);
    return send(msg);
}

bool MavlinkLink::send_command(const mavlink_command_long_t& command) {
    mavlink_message_t msg{};
    mavlink_msg_command_long_encode_chan(system_id_, component_id_, channel_, &msg, &command);
    return send(msg);
}

bool MavlinkLink::send(const mavlink_message_t& msg) {
    std::array<std::uint8_t, MAVLINK_MAX_PACKET_LEN> buffer{};
    const std::uint16_t len = mavlink_msg_to_send_buffer(buffer.data(), &msg);
    return transport_.write(std::span<const std::uint8_t>(buffer.data(), len));
}

}  // namespace gcs
