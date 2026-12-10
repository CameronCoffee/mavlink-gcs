#include "gcs/mission.hpp"
#include "test_support.hpp"

#include <memory>
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <numbers>
#include <vector>

using gcs::MissionClient;
using gcs::MissionItem;
using gcs::MissionOutcome;
using gcs::MissionResult;
using Clock = MissionClient::Clock;
using namespace std::chrono_literals;

namespace {

constexpr std::uint8_t kGcs = 255;
constexpr std::uint8_t kVehicle = 1;
constexpr std::uint8_t kAutopilot = MAV_COMP_ID_AUTOPILOT1;
// Separate channels for the client under test and for the simulated vehicle.
constexpr mavlink_channel_t kClientChannel = MAVLINK_COMM_0;
constexpr mavlink_channel_t kVehicleChannel = MAVLINK_COMM_1;

std::vector<MissionItem> three_items() {
    return {gcs::mission::waypoint(-37.85, 144.968, 0), gcs::mission::takeoff(15),
            gcs::mission::waypoint(-37.849, 144.969, 15)};
}

// Plays the vehicle side of the protocol against the client, with a controllable clock.
class MissionClientTest : public ::testing::Test {
protected:
    std::vector<mavlink_message_t> sent;  // everything the client transmitted
    Clock::time_point now = Clock::now();
    const std::shared_ptr<MissionClient> client_owner = gcs::make_mission_client(kGcs, MAV_COMP_ID_MISSIONPLANNER, kClientChannel,
                         [this](const mavlink_message_t& message) {
                             sent.push_back(message);
                             return true;
                         },
                         MissionClient::Options{1500ms, 2});
    MissionClient& client = *client_owner;
    std::vector<MissionResult> results;
    std::vector<MissionItem> downloaded;

    bool upload(std::vector<MissionItem> items) {
        return client.upload(kVehicle, kAutopilot, std::move(items),
                             [this](const MissionResult& result) { results.push_back(result); }, now);
    }

    bool download() {
        return client.download(kVehicle, kAutopilot,
                               [this](const MissionResult& result, const std::vector<MissionItem>& items) {
                                   results.push_back(result);
                                   downloaded = items;
                               },
                               now);
    }

    void advance(std::chrono::milliseconds duration) {
        now += duration;
        client.tick(now);
    }

    void vehicle_requests(std::uint16_t sequence_number, std::uint8_t from = kVehicle) {
        mavlink_mission_request_int_t request{};
        request.target_system = kGcs;
        request.target_component = MAV_COMP_ID_MISSIONPLANNER;
        request.seq = sequence_number;
        request.mission_type = MAV_MISSION_TYPE_MISSION;
        mavlink_message_t message{};
        mavlink_msg_mission_request_int_encode_chan(from, kAutopilot, kVehicleChannel, &message, &request);
        client.handle(message, now);
    }

    void vehicle_acks(std::uint8_t type, std::uint8_t mission_type = MAV_MISSION_TYPE_MISSION) {
        mavlink_mission_ack_t acknowledgement{};
        acknowledgement.target_system = kGcs;
        acknowledgement.type = type;
        acknowledgement.mission_type = mission_type;
        mavlink_message_t message{};
        mavlink_msg_mission_ack_encode_chan(kVehicle, kAutopilot, kVehicleChannel, &message, &acknowledgement);
        client.handle(message, now);
    }

    void vehicle_counts(std::uint16_t count) {
        mavlink_mission_count_t mission_count{};
        mission_count.target_system = kGcs;
        mission_count.count = count;
        mission_count.mission_type = MAV_MISSION_TYPE_MISSION;
        mavlink_message_t message{};
        mavlink_msg_mission_count_encode_chan(kVehicle, kAutopilot, kVehicleChannel, &message, &mission_count);
        client.handle(message, now);
    }

    void vehicle_sends_item(std::uint16_t sequence_number, const MissionItem& item) {
        mavlink_mission_item_int_t wire_item{};
        wire_item.target_system = kGcs;
        wire_item.seq = sequence_number;
        wire_item.frame = item.frame;
        wire_item.command = item.command;
        wire_item.autocontinue = 1;
        wire_item.x = item.latitude_e7;
        wire_item.y = item.longitude_e7;
        wire_item.z = item.altitude_m;
        wire_item.mission_type = MAV_MISSION_TYPE_MISSION;
        mavlink_message_t message{};
        mavlink_msg_mission_item_int_encode_chan(kVehicle, kAutopilot, kVehicleChannel, &message, &wire_item);
        client.handle(message, now);
    }

    std::uint32_t last_msgid() const { return sent.back().msgid; }

    mavlink_mission_item_int_t last_item() const {
        mavlink_mission_item_int_t item{};
        mavlink_msg_mission_item_int_decode(&sent.back(), &item);
        return item;
    }

    std::uint16_t last_request_seq() const {
        mavlink_mission_request_int_t request{};
        mavlink_msg_mission_request_int_decode(&sent.back(), &request);
        return request.seq;
    }
};

}  // namespace

TEST_F(MissionClientTest, UploadSendsCountThenEachRequestedItemThenAwaitsTheAck) {
    const auto items = three_items();
    ASSERT_TRUE(upload(items));

    ASSERT_EQ(sent.size(), 1U);
    ASSERT_EQ(last_msgid(), static_cast<std::uint32_t>(MAVLINK_MSG_ID_MISSION_COUNT));
    mavlink_mission_count_t mission_count{};
    mavlink_msg_mission_count_decode(&sent[0], &mission_count);
    EXPECT_EQ(+mission_count.count, 3);
    EXPECT_EQ(+mission_count.target_system, kVehicle);
    EXPECT_EQ(+mission_count.mission_type, MAV_MISSION_TYPE_MISSION);

    for (std::uint16_t sequence_number = 0; sequence_number < 3; ++sequence_number) {
        vehicle_requests(sequence_number);
        ASSERT_EQ(last_msgid(), static_cast<std::uint32_t>(MAVLINK_MSG_ID_MISSION_ITEM_INT));
        const auto item = last_item();
        EXPECT_EQ(+item.seq, sequence_number);
        EXPECT_EQ(+item.command, items[sequence_number].command);
        EXPECT_EQ(+item.x, items[sequence_number].latitude_e7);
        EXPECT_EQ(+item.y, items[sequence_number].longitude_e7);
        EXPECT_FLOAT_EQ(+item.z, items[sequence_number].altitude_m);
        EXPECT_EQ(+item.frame, MAV_FRAME_GLOBAL_RELATIVE_ALT_INT);
    }
    EXPECT_TRUE(client.busy());
    vehicle_acks(MAV_MISSION_ACCEPTED);
    ASSERT_EQ(results.size(), 1U);
    EXPECT_EQ(results[0].outcome, MissionOutcome::Success);
    EXPECT_FALSE(client.busy());
}

TEST_F(MissionClientTest, UploadAnswersRepeatedAndOutOfOrderRequestsAsAsked) {
    upload(three_items());
    vehicle_requests(0);
    vehicle_requests(0);  // vehicle missed our reply and asks again
    EXPECT_EQ(+last_item().seq, 0);
    vehicle_requests(2);
    EXPECT_EQ(+last_item().seq, 2);
    vehicle_requests(1);
    EXPECT_EQ(+last_item().seq, 1);
    EXPECT_EQ(sent.size(), 5U) << "count + 4 items";
}

TEST_F(MissionClientTest, UploadResendsAnUnansweredCountThenTimesOut) {
    upload(three_items());  // max_retries = 2
    advance(1499ms);
    EXPECT_EQ(sent.size(), 1U);
    advance(1ms);
    ASSERT_EQ(sent.size(), 2U);
    EXPECT_EQ(last_msgid(), static_cast<std::uint32_t>(MAVLINK_MSG_ID_MISSION_COUNT));
    advance(1500ms);
    EXPECT_EQ(sent.size(), 3U);
    advance(1500ms);
    ASSERT_EQ(results.size(), 1U);
    EXPECT_EQ(results[0].outcome, MissionOutcome::TimedOut);
    EXPECT_FALSE(client.busy());
}

TEST_F(MissionClientTest, UploadResendsTheLastItemIfTheVehicleGoesQuiet) {
    upload(three_items());
    vehicle_requests(0);
    vehicle_requests(1);
    advance(1500ms);
    ASSERT_EQ(last_msgid(), static_cast<std::uint32_t>(MAVLINK_MSG_ID_MISSION_ITEM_INT));
    EXPECT_EQ(+last_item().seq, 1);
    vehicle_requests(2);  // progress resets the retry count
    advance(1500ms);
    advance(1500ms);
    EXPECT_TRUE(results.empty()) << "two retries for item 2 allowed";
    advance(1500ms);
    ASSERT_EQ(results.size(), 1U);
    EXPECT_EQ(results[0].outcome, MissionOutcome::TimedOut);
}

TEST_F(MissionClientTest, UploadVehicleErrorAckRejectsWithItsResultCode) {
    upload(three_items());
    vehicle_acks(MAV_MISSION_NO_SPACE);
    ASSERT_EQ(results.size(), 1U);
    EXPECT_EQ(results[0].outcome, MissionOutcome::Rejected);
    EXPECT_EQ(results[0].vehicle_result, MAV_MISSION_NO_SPACE);
}

TEST_F(MissionClientTest, UploadRequestBeyondTheMissionIsAProtocolErrorAndIsNacked) {
    upload(three_items());
    vehicle_requests(3);
    ASSERT_EQ(results.size(), 1U);
    EXPECT_EQ(results[0].outcome, MissionOutcome::ProtocolError);
    ASSERT_EQ(last_msgid(), static_cast<std::uint32_t>(MAVLINK_MSG_ID_MISSION_ACK));
    mavlink_mission_ack_t acknowledgement{};
    mavlink_msg_mission_ack_decode(&sent.back(), &acknowledgement);
    EXPECT_EQ(+acknowledgement.type, MAV_MISSION_INVALID_SEQUENCE);
}

TEST_F(MissionClientTest, UploadIgnoresOtherSystemsAndOtherMissionTypes) {
    upload(three_items());
    vehicle_requests(0, /*from=*/2);
    EXPECT_EQ(sent.size(), 1U);
    vehicle_acks(MAV_MISSION_ACCEPTED, MAV_MISSION_TYPE_FENCE);
    EXPECT_TRUE(results.empty());
    EXPECT_TRUE(client.busy());
}

TEST_F(MissionClientTest, OnlyOneTransferAtATime) {
    EXPECT_TRUE(upload(three_items()));
    EXPECT_FALSE(upload(three_items()));
    EXPECT_FALSE(download());
}

TEST_F(MissionClientTest, CancellingAnUploadTellsTheVehicle) {
    upload(three_items());
    client.cancel();
    ASSERT_EQ(results.size(), 1U);
    EXPECT_EQ(results[0].outcome, MissionOutcome::Cancelled);
    EXPECT_EQ(last_msgid(), static_cast<std::uint32_t>(MAVLINK_MSG_ID_MISSION_ACK));
    EXPECT_FALSE(client.busy());
}

TEST_F(MissionClientTest, DownloadRequestsListThenEachItemInTurnThenAcks) {
    const auto items = three_items();
    ASSERT_TRUE(download());
    ASSERT_EQ(last_msgid(), static_cast<std::uint32_t>(MAVLINK_MSG_ID_MISSION_REQUEST_LIST));

    vehicle_counts(3);
    for (std::uint16_t sequence_number = 0; sequence_number < 3; ++sequence_number) {
        ASSERT_EQ(last_msgid(), static_cast<std::uint32_t>(MAVLINK_MSG_ID_MISSION_REQUEST_INT));
        EXPECT_EQ(last_request_seq(), sequence_number);
        vehicle_sends_item(sequence_number, items[sequence_number]);
    }
    EXPECT_EQ(last_msgid(), static_cast<std::uint32_t>(MAVLINK_MSG_ID_MISSION_ACK));
    ASSERT_EQ(results.size(), 1U);
    EXPECT_EQ(results[0].outcome, MissionOutcome::Success);
    ASSERT_EQ(downloaded.size(), 3U);
    EXPECT_EQ(gcs::mission::compare(items, downloaded), std::nullopt);
}

TEST_F(MissionClientTest, DownloadOfAnEmptyMissionIsAcknowledgedAndReturnsNoItems) {
    download();
    vehicle_counts(0);
    ASSERT_EQ(results.size(), 1U);
    EXPECT_EQ(results[0].outcome, MissionOutcome::Success);
    EXPECT_TRUE(downloaded.empty());
    EXPECT_EQ(last_msgid(), static_cast<std::uint32_t>(MAVLINK_MSG_ID_MISSION_ACK));
}

TEST_F(MissionClientTest, DownloadReRequestsAMissingItemAndIgnoresDuplicates) {
    const auto items = three_items();
    download();
    vehicle_counts(3);
    vehicle_sends_item(0, items[0]);
    vehicle_sends_item(0, items[0]);  // duplicate
    EXPECT_EQ(last_request_seq(), 1);
    const auto sent_before = sent.size();
    advance(1500ms);
    ASSERT_EQ(sent.size(), sent_before + 1);
    EXPECT_EQ(last_request_seq(), 1);
}

TEST(MissionSquare, HasHomePlaceholderTakeoffFourCornersAndRtl) {
    const double latitude = -37.8497;
    const double longitude = 144.968;
    const auto items = gcs::mission::square(latitude, longitude, 40, 15);
    ASSERT_EQ(items.size(), 7U);
    EXPECT_EQ(items[0].command, MAV_CMD_NAV_WAYPOINT);
    EXPECT_EQ(items[1].command, MAV_CMD_NAV_TAKEOFF);
    EXPECT_EQ(items[1].altitude_m, 15.0F);
    EXPECT_EQ(items[6].command, MAV_CMD_NAV_RETURN_TO_LAUNCH);

    // NW to NE corner is one side: 40 m east-west
    const double delta_longitude_deg = (items[3].longitude_e7 - items[2].longitude_e7) / 1e7;
    const double east_m = delta_longitude_deg * 111'320.0 * std::cos(latitude * std::numbers::pi / 180.0);
    EXPECT_NEAR(east_m, 40.0, 0.05);
    // NE to SE corner: 40 m north-south
    const double north_m = (items[3].latitude_e7 - items[4].latitude_e7) / 1e7 * 111'320.0;
    EXPECT_NEAR(north_m, 40.0, 0.05);
}

TEST(MissionCompare, IgnoresItemZeroAndIntVersusFloatFrames) {
    auto sent = three_items();
    auto back = sent;
    back[0].latitude_e7 += 12345;  // vehicle replaced home
    back[2].frame = MAV_FRAME_GLOBAL_RELATIVE_ALT;
    EXPECT_EQ(gcs::mission::compare(sent, back), std::nullopt);

    back[2].altitude_m = 20;
    const auto difference = gcs::mission::compare(sent, back);
    ASSERT_TRUE(difference.has_value());
    EXPECT_NE(difference->find("item 2"), std::string::npos) << *difference;

    back.pop_back();
    EXPECT_TRUE(gcs::mission::compare(sent, back).has_value());
}

TEST(MissionCompare, ChecksOnlyTheCommandForReturnToLaunch) {
    std::vector<MissionItem> sent = {gcs::mission::waypoint(0, 0, 0), gcs::mission::return_to_launch()};
    auto back = sent;
    back[1].frame = MAV_FRAME_MISSION;  // how a vehicle might store a position-less item
    back[1].altitude_m = 3.0F;
    EXPECT_EQ(gcs::mission::compare(sent, back), std::nullopt);
    back[1].command = MAV_CMD_NAV_LAND;
    EXPECT_TRUE(gcs::mission::compare(sent, back).has_value());
}

TEST(MissionDiveSquare, HasHomeFourCornersAtDepthThenSurfaces) {
    const auto items = gcs::mission::dive_square(-37.87, 144.95, 20, 5);
    ASSERT_EQ(items.size(), 6U);
    for (std::size_t index = 1; index <= 4; ++index) {
        EXPECT_EQ(items[index].command, MAV_CMD_NAV_WAYPOINT);
        EXPECT_EQ(items[index].altitude_m, -5.0F);
    }
    EXPECT_EQ(items[5].command, MAV_CMD_NAV_LAND);
    EXPECT_EQ(items[5].altitude_m, 0.0F);
    EXPECT_EQ(items[5].latitude_e7, items[4].latitude_e7);  // comes up under the last corner
    EXPECT_EQ(items[5].longitude_e7, items[4].longitude_e7);
}
