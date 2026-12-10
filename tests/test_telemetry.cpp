#include "gcs/telemetry.hpp"
#include "gcs/copter.hpp"
#include "gcs/submarine.hpp"

#include <memory>
#include <gtest/gtest.h>

#include <chrono>
#include <cstring>

using gcs::Telemetry;
using Clock = Telemetry::Clock;
using namespace std::chrono_literals;

namespace {

// Tests pack on their own channel so they don't disturb the link's sequence/parse state.
constexpr mavlink_channel_t kChannel = MAVLINK_COMM_1;
constexpr std::uint8_t kVehicle = 1;

mavlink_message_t heartbeat(std::uint8_t system_id, bool armed, std::uint32_t mode,
                            std::uint8_t autopilot = MAV_AUTOPILOT_ARDUPILOTMEGA) {
    mavlink_message_t message{};
    const std::uint8_t base_mode =
        MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (armed ? MAV_MODE_FLAG_SAFETY_ARMED : 0);
    mavlink_msg_heartbeat_pack_chan(system_id, MAV_COMP_ID_AUTOPILOT1, kChannel, &message, MAV_TYPE_QUADROTOR,
                                    autopilot, base_mode, mode, MAV_STATE_ACTIVE);
    return message;
}

mavlink_message_t gcs_heartbeat(std::uint8_t system_id) {
    mavlink_message_t message{};
    mavlink_msg_heartbeat_pack_chan(system_id, MAV_COMP_ID_MISSIONPLANNER, kChannel, &message, MAV_TYPE_GCS,
                                    MAV_AUTOPILOT_INVALID, 0, 0, MAV_STATE_ACTIVE);
    return message;
}

mavlink_message_t position(std::uint8_t system_id, std::int32_t latitude_e7, std::int32_t longitude_e7,
                           std::int32_t altitude_mm, std::int32_t relative_altitude_mm) {
    mavlink_message_t message{};
    mavlink_msg_global_position_int_pack_chan(system_id, MAV_COMP_ID_AUTOPILOT1, kChannel, &message, 1000,
                                              latitude_e7, longitude_e7, altitude_mm, relative_altitude_mm, 0, 0, 0, 9000);
    return message;
}

}  // namespace

TEST(Telemetry, HeartbeatSetsIdentityFlightModeAndArmedState) {
    const std::shared_ptr<Telemetry> telemetry_owner = gcs::make_telemetry();
    Telemetry& telemetry = *telemetry_owner;
    const auto now = Clock::now();
    telemetry.handle(heartbeat(kVehicle, true, 4 /* GUIDED */), now);

    ASSERT_EQ(telemetry.target_system(), kVehicle);
    EXPECT_TRUE(telemetry.state().armed);
    EXPECT_EQ(telemetry.state().custom_mode, 4U);
    EXPECT_EQ(gcs::Copter{}.mode_name(telemetry.state().custom_mode), "GUIDED");
    EXPECT_EQ(telemetry.state().mav_type, MAV_TYPE_QUADROTOR);

    telemetry.handle(heartbeat(kVehicle, false, 9 /* LAND */), now + 1s);
    EXPECT_FALSE(telemetry.state().armed);
    EXPECT_EQ(gcs::Copter{}.mode_name(telemetry.state().custom_mode), "LAND");
}

TEST(Telemetry, LinkIsLostWhenHeartbeatsStopForLongerThanTheTimeout) {
    const std::shared_ptr<Telemetry> telemetry_owner = gcs::make_telemetry(3s);
    Telemetry& telemetry = *telemetry_owner;
    const auto start = Clock::now();
    EXPECT_FALSE(telemetry.link_ok(start)) << "nothing heard yet";

    telemetry.handle(heartbeat(kVehicle, false, 0), start);
    EXPECT_TRUE(telemetry.link_ok(start + 2s));
    EXPECT_TRUE(telemetry.link_ok(start + 3s));
    EXPECT_FALSE(telemetry.link_ok(start + 3s + 1ms));

    telemetry.handle(heartbeat(kVehicle, false, 0), start + 5s);  // vehicle comes back
    EXPECT_TRUE(telemetry.link_ok(start + 5s));
}

TEST(Telemetry, GroundStationHeartbeatsDoNotCountAsAVehicle) {
    const std::shared_ptr<Telemetry> telemetry_owner = gcs::make_telemetry();
    Telemetry& telemetry = *telemetry_owner;
    const auto now = Clock::now();
    telemetry.handle(gcs_heartbeat(255), now);
    EXPECT_FALSE(telemetry.target_system().has_value());
    EXPECT_FALSE(telemetry.link_ok(now));
}

TEST(Telemetry, GlobalPositionIsConvertedToDegreesAndMetres) {
    const std::shared_ptr<Telemetry> telemetry_owner = gcs::make_telemetry();
    Telemetry& telemetry = *telemetry_owner;
    const auto now = Clock::now();
    telemetry.handle(heartbeat(kVehicle, false, 0), now);
    telemetry.handle(position(kVehicle, -378497000, 1449680000, 20000, 10000), now);

    EXPECT_DOUBLE_EQ(telemetry.state().latitude_deg, -37.8497);
    EXPECT_DOUBLE_EQ(telemetry.state().longitude_deg, 144.968);
    EXPECT_FLOAT_EQ(telemetry.state().altitude_msl_m, 20.0F);
    EXPECT_FLOAT_EQ(telemetry.state().relative_altitude_m, 10.0F);
}

TEST(Telemetry, DataIsIgnoredBeforeAVehicleIsFoundAndFromOtherSystems) {
    const std::shared_ptr<Telemetry> telemetry_owner = gcs::make_telemetry();
    Telemetry& telemetry = *telemetry_owner;
    const auto now = Clock::now();
    telemetry.handle(position(kVehicle, 10, 10, 0, 0), now);  // before any heartbeat
    EXPECT_EQ(telemetry.state().latitude_deg, 0.0);

    telemetry.handle(heartbeat(kVehicle, false, 0), now);
    telemetry.handle(heartbeat(2, true, 3), now);  // a second vehicle
    telemetry.handle(position(2, 500000000, 500000000, 0, 0), now);
    EXPECT_EQ(telemetry.target_system(), kVehicle);
    EXPECT_FALSE(telemetry.state().armed);
    EXPECT_EQ(telemetry.state().latitude_deg, 0.0);
}

TEST(Telemetry, AttitudeIsConvertedFromRadiansToDegrees) {
    const std::shared_ptr<Telemetry> telemetry_owner = gcs::make_telemetry();
    Telemetry& telemetry = *telemetry_owner;
    const auto now = Clock::now();
    telemetry.handle(heartbeat(kVehicle, false, 0), now);

    mavlink_message_t message{};
    mavlink_msg_attitude_pack_chan(kVehicle, MAV_COMP_ID_AUTOPILOT1, kChannel, &message, 1000,
                                   0.1F, -0.2F, 3.14159265F, 0, 0, 0);
    telemetry.handle(message, now);
    EXPECT_NEAR(telemetry.state().roll_deg, 5.7296, 0.001);
    EXPECT_NEAR(telemetry.state().pitch_deg, -11.4592, 0.001);
    EXPECT_NEAR(telemetry.state().yaw_deg, 180.0, 0.001);
}

TEST(Telemetry, StatusTextIsCapturedWhenAll50CharactersAreUsed) {
    const std::shared_ptr<Telemetry> telemetry_owner = gcs::make_telemetry();
    Telemetry& telemetry = *telemetry_owner;
    const auto now = Clock::now();
    telemetry.handle(heartbeat(kVehicle, false, 0), now);

    char text[50];
    std::memset(text, 'x', sizeof text);  // full length: no null terminator on the wire
    mavlink_message_t message{};
    mavlink_msg_statustext_pack_chan(kVehicle, MAV_COMP_ID_AUTOPILOT1, kChannel, &message,
                                     MAV_SEVERITY_WARNING, text, 0, 0);
    telemetry.handle(message, now);
    EXPECT_EQ(telemetry.state().last_status_text, std::string(50, 'x'));
}

TEST(Telemetry, MissionProgressCurrentItemTotalAndLastReached) {
    const std::shared_ptr<Telemetry> telemetry_owner = gcs::make_telemetry();
    Telemetry& telemetry = *telemetry_owner;
    const auto now = Clock::now();
    telemetry.handle(heartbeat(kVehicle, true, 3 /* AUTO */), now);

    mavlink_mission_current_t current{};
    current.seq = 3;
    current.total = 7;
    mavlink_message_t message{};
    mavlink_msg_mission_current_encode_chan(kVehicle, MAV_COMP_ID_AUTOPILOT1, kChannel, &message, &current);
    telemetry.handle(message, now);
    EXPECT_EQ(telemetry.state().mission_current, 3);
    EXPECT_EQ(telemetry.state().mission_total, 7);

    mavlink_mission_item_reached_t reached{};
    reached.seq = 2;
    mavlink_msg_mission_item_reached_encode_chan(kVehicle, MAV_COMP_ID_AUTOPILOT1, kChannel, &message, &reached);
    telemetry.handle(message, now);
    EXPECT_EQ(telemetry.state().mission_last_reached, 2);

    current.total = 0;  // extension not filled in: keep the last known total
    mavlink_msg_mission_current_encode_chan(kVehicle, MAV_COMP_ID_AUTOPILOT1, kChannel, &message, &current);
    telemetry.handle(message, now);
    EXPECT_EQ(telemetry.state().mission_total, 7);
}

TEST(Telemetry, UnknownFlightModesAndFixTypesAreShownByNumber) {
    EXPECT_EQ(gcs::Copter{}.mode_name(99), "MODE(99)");
    EXPECT_EQ(gcs::gps_fix_name(GPS_FIX_TYPE_3D_FIX), "3D");
}

TEST(Telemetry, ModeNamesDependOnTheVehicleType) {
    EXPECT_EQ(gcs::Copter{}.mode_name(9), "LAND");
    EXPECT_EQ(gcs::Submarine{}.mode_name(9), "SURFACE");
    EXPECT_EQ(gcs::Submarine{}.mode_name(19), "MANUAL");
}
