#include "gcs/mavlink_link.hpp"

#include <array>

namespace gcs {

namespace {

class MavlinkLinkImpl final : public MavlinkLink {
public:
    MavlinkLinkImpl(Transport& transport, std::uint8_t system_id, std::uint8_t component_id,
                    mavlink_channel_t channel);

    bool poll(int timeout_ms, const Handler& handler) override;
    void reset_parser() override;
    bool send_heartbeat() override;
    bool send_command(const mavlink_command_long_t& command) override;
    bool request_message_interval(std::uint8_t target_system, std::uint8_t target_component,
                                  std::uint32_t message_id, float rate_hz) override;
    bool send(const mavlink_message_t& message) override;
    std::uint8_t system_id() const override { return system_id_; }
    std::uint8_t component_id() const override { return component_id_; }
    mavlink_channel_t channel() const override { return channel_; }
    std::uint32_t parse_errors() const override { return parse_errors_; }

private:
    Transport& transport_;
    std::uint8_t system_id_;
    std::uint8_t component_id_;
    mavlink_channel_t channel_;  // outgoing only: the library's per-channel sequence number
    mavlink_message_t received_message_{};  // the message being assembled
    mavlink_status_t parser_status_{};      // parser state (zero = waiting for a start byte)
    std::uint32_t parse_errors_ = 0;
};

}  // namespace

MavlinkLinkImpl::MavlinkLinkImpl(Transport& transport, std::uint8_t system_id, std::uint8_t component_id,
                         mavlink_channel_t channel)
    : transport_(transport), system_id_(system_id), component_id_(component_id), channel_(channel) {}

bool MavlinkLinkImpl::poll(int timeout_ms, const Handler& handler) {
    std::array<std::uint8_t, 2048> buffer{};
    const std::ptrdiff_t byte_count = transport_.read(buffer, timeout_ms);
    if (byte_count < 0) {
        return false;
    }
    for (std::ptrdiff_t index = 0; index < byte_count; ++index) {
        mavlink_message_t message{};
        mavlink_status_t status{};
        // parse_error is an 8-bit counter: count the change, allowing wrap.
        const std::uint8_t before = parser_status_.parse_error;
        if (mavlink_parse_char_buffer(&received_message_, &parser_status_, buffer[static_cast<std::size_t>(index)],
                                      &message, &status) != 0) {
            handler(message);
        }
        parse_errors_ += static_cast<std::uint8_t>(parser_status_.parse_error - before);
    }
    return true;
}

void MavlinkLinkImpl::reset_parser() {
    received_message_ = {};
    parser_status_ = {};  // parse_errors_ keeps its running total
}

bool MavlinkLinkImpl::send_heartbeat() {
    mavlink_message_t message{};
    mavlink_msg_heartbeat_pack_chan(system_id_, component_id_, channel_, &message,
                                    MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID,
                                    0, 0, MAV_STATE_ACTIVE);
    return send(message);
}

bool MavlinkLinkImpl::request_message_interval(std::uint8_t target_system, std::uint8_t target_component,
                                           std::uint32_t message_id, float rate_hz) {
    const float interval_us = rate_hz > 0.0F ? 1e6F / rate_hz : -1.0F;  // -1 = stop streaming
    mavlink_message_t message{};
    mavlink_msg_command_long_pack_chan(system_id_, component_id_, channel_, &message,
                                       target_system, target_component,
                                       MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                       static_cast<float>(message_id), interval_us,
                                       0, 0, 0, 0, 0);
    return send(message);
}

bool MavlinkLinkImpl::send_command(const mavlink_command_long_t& command) {
    mavlink_message_t message{};
    mavlink_msg_command_long_encode_chan(system_id_, component_id_, channel_, &message, &command);
    return send(message);
}

bool MavlinkLinkImpl::send(const mavlink_message_t& message) {
    std::array<std::uint8_t, MAVLINK_MAX_PACKET_LEN> buffer{};
    const std::uint16_t length = mavlink_msg_to_send_buffer(buffer.data(), &message);
    return transport_.write(std::span<const std::uint8_t>(buffer.data(), length));
}

std::shared_ptr<MavlinkLink> make_mavlink_link(Transport& transport, std::uint8_t system_id,
                                               std::uint8_t component_id,
                                               mavlink_channel_t channel) {
    return std::make_shared<MavlinkLinkImpl>(transport, system_id, component_id, channel);
}

}  // namespace gcs
