#pragma once

// A simulated vehicle behind the Connection interface, with a fake clock. The code under test
// writes bytes to it; it decodes them, answers commands and the mission protocol like an
// ArduPilot vehicle, and queues the replies as bytes to be read back. No sockets, no sleeping.

#include "gcs/mavlink.hpp"
#include "gcs/transport.hpp"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <deque>
#include <vector>

namespace gcs::test {

class FakeVehicle : public Connection {
public:
    using Clock = std::chrono::steady_clock;

    Clock::time_point now = Clock::now();

    // Connection behaviour
    bool refuse_connection = false;
    bool drop_connection = false;  // the next read fails

    // Vehicle state, sent by heartbeat() / telemetry()
    std::uint8_t type = MAV_TYPE_QUADROTOR;
    std::uint32_t custom_mode = 0;
    bool armed = false;
    float relative_altitude_m = 0.0F;
    std::uint8_t gps_fix = GPS_FIX_TYPE_3D_FIX;

    // How it answers
    int arm_rejections = 0;       // reject this many arm commands first
    bool reject_upload = false;

    // What it received
    int heartbeats_received = 0;
    std::vector<mavlink_command_long_t> commands;
    std::vector<mavlink_mission_item_int_t> mission;

    bool connect() override {
        connected_ = !refuse_connection;
        return connected_;
    }
    bool connected() const override { return connected_; }

    std::ptrdiff_t read(std::span<std::uint8_t> buffer, int /*timeout_ms*/) override {
        if (drop_connection) {
            drop_connection = false;
            connected_ = false;
            return -1;
        }
        const std::size_t byte_count = std::min(buffer.size(), to_gcs_.size());
        std::copy_n(to_gcs_.begin(), byte_count, buffer.begin());
        to_gcs_.erase(to_gcs_.begin(), to_gcs_.begin() + static_cast<std::ptrdiff_t>(byte_count));
        return static_cast<std::ptrdiff_t>(byte_count);
    }

    bool write(std::span<const std::uint8_t> data) override {
        for (const auto byte : data) {
            mavlink_message_t message{};
            mavlink_status_t status{};
            if (mavlink_frame_char_buffer(&received_message_, &parser_status_, byte, &message, &status) ==
                MAVLINK_FRAMING_OK) {
                on_message(message);
            }
        }
        return true;
    }

    // --- things the vehicle sends ---

    void heartbeat() {
        mavlink_message_t message{};
        mavlink_msg_heartbeat_pack_chan(kSystem, kComponent, kChannel, &message, type,
            MAV_AUTOPILOT_ARDUPILOTMEGA,
            static_cast<std::uint8_t>(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED |
                                      (armed ? MAV_MODE_FLAG_SAFETY_ARMED : 0)),
            custom_mode, MAV_STATE_ACTIVE);
        send(message);
    }

    // Heartbeat, GPS fix and position.
    void telemetry() {
        heartbeat();
        mavlink_gps_raw_int_t gps_raw{};
        gps_raw.fix_type = gps_fix;
        mavlink_message_t message{};
        mavlink_msg_gps_raw_int_encode_chan(kSystem, kComponent, kChannel, &message, &gps_raw);
        send(message);
        mavlink_global_position_int_t position{};
        position.lat = -378700000;
        position.lon = 1449500000;
        position.relative_alt = static_cast<std::int32_t>(relative_altitude_m * 1000.0F);
        mavlink_msg_global_position_int_encode_chan(kSystem, kComponent, kChannel, &message, &position);
        send(message);
    }

    void reached(std::uint16_t sequence_number) {
        mavlink_mission_item_reached_t reached{};
        reached.seq = sequence_number;
        mavlink_message_t message{};
        mavlink_msg_mission_item_reached_encode_chan(kSystem, kComponent, kChannel, &message, &reached);
        send(message);
    }

    void status_text(const char* text) {
        mavlink_statustext_t status{};
        for (std::size_t index = 0; index < sizeof status.text && text[index] != '\0'; ++index) {
            status.text[index] = text[index];
        }
        mavlink_message_t message{};
        mavlink_msg_statustext_encode_chan(kSystem, kComponent, kChannel, &message, &status);
        send(message);
    }

private:
    static constexpr std::uint8_t kSystem = 1;
    static constexpr std::uint8_t kComponent = MAV_COMP_ID_AUTOPILOT1;
    static constexpr mavlink_channel_t kChannel = MAVLINK_COMM_1;

    void send(const mavlink_message_t& message) {
        std::uint8_t bytes[MAVLINK_MAX_PACKET_LEN];
        const auto byte_count = mavlink_msg_to_send_buffer(bytes, &message);
        to_gcs_.insert(to_gcs_.end(), bytes, bytes + byte_count);
    }

    void on_message(const mavlink_message_t& message) {
        switch (message.msgid) {
        case MAVLINK_MSG_ID_HEARTBEAT: ++heartbeats_received; break;
        case MAVLINK_MSG_ID_COMMAND_LONG: on_command(message); break;
        case MAVLINK_MSG_ID_MISSION_COUNT: {
            mavlink_mission_count_t mission_count{};
            mavlink_msg_mission_count_decode(&message, &mission_count);
            mission.clear();
            expected_ = mission_count.count;
            request(0);
            break;
        }
        case MAVLINK_MSG_ID_MISSION_ITEM_INT: {
            mavlink_mission_item_int_t item{};
            mavlink_msg_mission_item_int_decode(&message, &item);
            mission.push_back(item);
            if (mission.size() < expected_) {
                request(static_cast<std::uint16_t>(mission.size()));
            } else {
                mission_ack(reject_upload ? MAV_MISSION_ERROR : MAV_MISSION_ACCEPTED);
            }
            break;
        }
        case MAVLINK_MSG_ID_MISSION_REQUEST_LIST: {
            mavlink_mission_count_t mission_count{};
            mission_count.count = static_cast<std::uint16_t>(mission.size());
            mission_count.target_system = 255;
            mission_count.target_component = MAV_COMP_ID_MISSIONPLANNER;
            mavlink_message_t reply{};
            mavlink_msg_mission_count_encode_chan(kSystem, kComponent, kChannel, &reply, &mission_count);
            send(reply);
            break;
        }
        case MAVLINK_MSG_ID_MISSION_REQUEST_INT: {
            mavlink_mission_request_int_t request{};
            mavlink_msg_mission_request_int_decode(&message, &request);
            auto item = mission.at(request.seq);
            item.target_system = 255;
            item.target_component = MAV_COMP_ID_MISSIONPLANNER;
            mavlink_message_t reply{};
            mavlink_msg_mission_item_int_encode_chan(kSystem, kComponent, kChannel, &reply, &item);
            send(reply);
            break;
        }
        default: break;
        }
    }

    void on_command(const mavlink_message_t& message) {
        mavlink_command_long_t command{};
        mavlink_msg_command_long_decode(&message, &command);
        commands.push_back(command);
        std::uint8_t result = MAV_RESULT_ACCEPTED;
        if (command.command == MAV_CMD_DO_SET_MODE) {
            custom_mode = static_cast<std::uint32_t>(command.param2);
        } else if (command.command == MAV_CMD_COMPONENT_ARM_DISARM) {
            if (command.param1 == 1.0F && arm_rejections > 0) {
                --arm_rejections;
                result = MAV_RESULT_FAILED;
            } else {
                armed = command.param1 == 1.0F;
            }
        }
        mavlink_command_ack_t acknowledgement{};
        acknowledgement.command = command.command;
        acknowledgement.result = result;
        acknowledgement.target_system = 255;
        acknowledgement.target_component = MAV_COMP_ID_MISSIONPLANNER;
        mavlink_message_t reply{};
        mavlink_msg_command_ack_encode_chan(kSystem, kComponent, kChannel, &reply, &acknowledgement);
        send(reply);
    }

    void request(std::uint16_t sequence_number) {
        mavlink_mission_request_int_t request{};
        request.seq = sequence_number;
        request.target_system = 255;
        request.target_component = MAV_COMP_ID_MISSIONPLANNER;
        mavlink_message_t message{};
        mavlink_msg_mission_request_int_encode_chan(kSystem, kComponent, kChannel, &message, &request);
        send(message);
    }

    void mission_ack(std::uint8_t type_) {
        mavlink_mission_ack_t acknowledgement{};
        acknowledgement.type = type_;
        acknowledgement.target_system = 255;
        acknowledgement.target_component = MAV_COMP_ID_MISSIONPLANNER;
        mavlink_message_t message{};
        mavlink_msg_mission_ack_encode_chan(kSystem, kComponent, kChannel, &message, &acknowledgement);
        send(message);
    }

    bool connected_ = false;
    std::size_t expected_ = 0;
    std::deque<std::uint8_t> to_gcs_;
    mavlink_message_t received_message_{};
    mavlink_status_t parser_status_{};
};

}  // namespace gcs::test
