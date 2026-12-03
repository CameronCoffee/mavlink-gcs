#include "gcs/mavlink_link.hpp"

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <vector>

using ::testing::_;
using ::testing::Return;

namespace {

class MockTransport : public gcs::Transport {
public:
    MOCK_METHOD(std::ptrdiff_t, read, (std::span<std::uint8_t> buffer, int timeout_ms), (override));
    MOCK_METHOD(bool, write, (std::span<const std::uint8_t> data), (override));
};

// gMock action for read(): copy these bytes into the caller's buffer.
auto ReturnBytes(std::vector<std::uint8_t> bytes) {
    return [bytes](std::span<std::uint8_t> buffer, int /*timeout_ms*/) {
        std::copy(bytes.begin(), bytes.end(), buffer.begin());
        return static_cast<std::ptrdiff_t>(bytes.size());
    };
}

// gMock action for write(): record the bytes and report success.
auto Capture(std::vector<std::uint8_t>& out) {
    return [&out](std::span<const std::uint8_t> data) {
        out.assign(data.begin(), data.end());
        return true;
    };
}

std::vector<std::uint8_t> vehicle_heartbeat_bytes() {
    mavlink_message_t msg{};
    mavlink_msg_heartbeat_pack_chan(1, MAV_COMP_ID_AUTOPILOT1, MAVLINK_COMM_2, &msg,
                                    MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_ARDUPILOTMEGA, 0, 0,
                                    MAV_STATE_STANDBY);
    std::vector<std::uint8_t> bytes(MAVLINK_MAX_PACKET_LEN);
    bytes.resize(mavlink_msg_to_send_buffer(bytes.data(), &msg));
    return bytes;
}

// Decode bytes the link wrote, on a channel separate from the link's own.
std::vector<mavlink_message_t> decode(const std::vector<std::uint8_t>& bytes) {
    std::vector<mavlink_message_t> out;
    for (const auto b : bytes) {
        mavlink_message_t msg{};
        mavlink_status_t status{};
        if (mavlink_parse_char(MAVLINK_COMM_3, b, &msg, &status) != 0) {
            out.push_back(msg);
        }
    }
    return out;
}

}  // namespace

TEST(MavlinkLink, MessageSplitAcrossSeveralReadsIsReassembledOnce) {
    MockTransport transport;
    gcs::MavlinkLink link(transport, 255, MAV_COMP_ID_MISSIONPLANNER, MAVLINK_COMM_0);

    const auto bytes = vehicle_heartbeat_bytes();
    const auto third = static_cast<std::ptrdiff_t>(bytes.size() / 3);
    EXPECT_CALL(transport, read(_, _))
        .WillOnce(ReturnBytes({bytes.begin(), bytes.begin() + third}))
        .WillOnce(ReturnBytes({bytes.begin() + third, bytes.begin() + 2 * third}))
        .WillOnce(ReturnBytes({bytes.begin() + 2 * third, bytes.end()}));

    int heartbeats = 0;
    for (int i = 0; i < 3; ++i) {
        EXPECT_TRUE(link.poll(0, [&](const mavlink_message_t& msg) {
            heartbeats += msg.msgid == MAVLINK_MSG_ID_HEARTBEAT ? 1 : 0;
        }));
    }
    EXPECT_EQ(heartbeats, 1);
    EXPECT_EQ(link.parse_errors(), 0U);
}

TEST(MavlinkLink, CorruptedMessageIsDroppedAndCounted) {
    MockTransport transport;
    gcs::MavlinkLink link(transport, 255, MAV_COMP_ID_MISSIONPLANNER, MAVLINK_COMM_0);

    auto corrupted = vehicle_heartbeat_bytes();
    corrupted[corrupted.size() / 2] ^= 0xFF;  // flip a payload byte so the CRC fails
    EXPECT_CALL(transport, read(_, _))
        .WillOnce(ReturnBytes(corrupted))
        .WillOnce(ReturnBytes(vehicle_heartbeat_bytes()));  // a good one follows

    int messages = 0;
    link.poll(0, [&](const mavlink_message_t&) { ++messages; });
    link.poll(0, [&](const mavlink_message_t&) { ++messages; });
    EXPECT_EQ(messages, 1);
    EXPECT_GE(link.parse_errors(), 1U);
}

TEST(MavlinkLink, PollReportsAFailedTransport) {
    MockTransport transport;
    gcs::MavlinkLink link(transport);
    EXPECT_CALL(transport, read(_, _)).WillOnce(Return(-1));
    EXPECT_CALL(transport, write(_)).Times(0);
    EXPECT_FALSE(link.poll(0, [](const mavlink_message_t&) { FAIL() << "no message expected"; }));
}

TEST(MavlinkLink, HeartbeatIdentifiesUsAsAGroundControlStation) {
    MockTransport transport;
    gcs::MavlinkLink link(transport, 255, MAV_COMP_ID_MISSIONPLANNER, MAVLINK_COMM_0);
    std::vector<std::uint8_t> written;
    EXPECT_CALL(transport, write(_)).WillOnce(Capture(written));  // exactly one write

    ASSERT_TRUE(link.send_heartbeat());
    const auto messages = decode(written);
    ASSERT_EQ(messages.size(), 1U);
    EXPECT_EQ(messages[0].sysid, 255);
    EXPECT_EQ(messages[0].compid, MAV_COMP_ID_MISSIONPLANNER);
    mavlink_heartbeat_t hb{};
    mavlink_msg_heartbeat_decode(&messages[0], &hb);
    EXPECT_EQ(hb.type, MAV_TYPE_GCS);
    EXPECT_EQ(hb.autopilot, MAV_AUTOPILOT_INVALID);
}

TEST(MavlinkLink, SendFailureIsReported) {
    MockTransport transport;
    gcs::MavlinkLink link(transport);
    EXPECT_CALL(transport, write(_)).WillOnce(Return(false));
    EXPECT_FALSE(link.send_heartbeat());
}

TEST(MavlinkLink, MessageIntervalRequestIsSetMessageIntervalInMicroseconds) {
    MockTransport transport;
    gcs::MavlinkLink link(transport, 255, MAV_COMP_ID_MISSIONPLANNER, MAVLINK_COMM_0);
    std::vector<std::uint8_t> written;
    EXPECT_CALL(transport, write(_)).WillOnce(Capture(written));

    ASSERT_TRUE(link.request_message_interval(1, MAV_COMP_ID_AUTOPILOT1,
                                              MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 4.0F));
    const auto messages = decode(written);
    ASSERT_EQ(messages.size(), 1U);
    ASSERT_EQ(messages[0].msgid, static_cast<std::uint32_t>(MAVLINK_MSG_ID_COMMAND_LONG));
    mavlink_command_long_t cmd{};
    mavlink_msg_command_long_decode(&messages[0], &cmd);
    EXPECT_EQ(+cmd.target_system, 1);
    EXPECT_EQ(+cmd.command, MAV_CMD_SET_MESSAGE_INTERVAL);
    EXPECT_FLOAT_EQ(+cmd.param1, static_cast<float>(MAVLINK_MSG_ID_GLOBAL_POSITION_INT));
    EXPECT_FLOAT_EQ(+cmd.param2, 250000.0F);  // 4 Hz
}
