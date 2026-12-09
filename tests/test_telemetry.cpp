#include "gcs/telemetry.hpp"
#include "gcs/copter.hpp"
#include "gcs/submarine.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cstring>

using gcs::Telemetry;
using Clock = Telemetry::Clock;
using namespace std::chrono_literals;

namespace {

// Tests pack on their own channel so they don't disturb the link's sequence/parse state.
constexpr mavlink_channel_t kChan = MAVLINK_COMM_1;
constexpr std::uint8_t kVehicle = 1;

mavlink_message_t heartbeat(std::uint8_t sysid, bool armed, std::uint32_t mode,
                            std::uint8_t autopilot = MAV_AUTOPILOT_ARDUPILOTMEGA) {
    mavlink_message_t msg{};
    const std::uint8_t base_mode =
        MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (armed ? MAV_MODE_FLAG_SAFETY_ARMED : 0);
    mavlink_msg_heartbeat_pack_chan(sysid, MAV_COMP_ID_AUTOPILOT1, kChan, &msg, MAV_TYPE_QUADROTOR,
                                    autopilot, base_mode, mode, MAV_STATE_ACTIVE);
    return msg;
}

mavlink_message_t gcs_heartbeat(std::uint8_t sysid) {
    mavlink_message_t msg{};
    mavlink_msg_heartbeat_pack_chan(sysid, MAV_COMP_ID_MISSIONPLANNER, kChan, &msg, MAV_TYPE_GCS,
                                    MAV_AUTOPILOT_INVALID, 0, 0, MAV_STATE_ACTIVE);
    return msg;
}

mavlink_message_t position(std::uint8_t sysid, std::int32_t lat_e7, std::int32_t lon_e7,
                           std::int32_t alt_mm, std::int32_t rel_alt_mm) {
    mavlink_message_t msg{};
    mavlink_msg_global_position_int_pack_chan(sysid, MAV_COMP_ID_AUTOPILOT1, kChan, &msg, 1000,
                                              lat_e7, lon_e7, alt_mm, rel_alt_mm, 0, 0, 0, 9000);
    return msg;
}

}  // namespace

TEST(Telemetry, HeartbeatSetsIdentityFlightModeAndArmedState) {
    Telemetry t;
    const auto now = Clock::now();
    t.handle(heartbeat(kVehicle, true, 4 /* GUIDED */), now);

    ASSERT_EQ(t.target_system(), kVehicle);
    EXPECT_TRUE(t.state().armed);
    EXPECT_EQ(t.state().custom_mode, 4U);
    EXPECT_EQ(gcs::Copter{}.mode_name(t.state().custom_mode), "GUIDED");
    EXPECT_EQ(t.state().mav_type, MAV_TYPE_QUADROTOR);

    t.handle(heartbeat(kVehicle, false, 9 /* LAND */), now + 1s);
    EXPECT_FALSE(t.state().armed);
    EXPECT_EQ(gcs::Copter{}.mode_name(t.state().custom_mode), "LAND");
}

TEST(Telemetry, LinkIsLostWhenHeartbeatsStopForLongerThanTheTimeout) {
    Telemetry t(3s);
    const auto start = Clock::now();
    EXPECT_FALSE(t.link_ok(start)) << "nothing heard yet";

    t.handle(heartbeat(kVehicle, false, 0), start);
    EXPECT_TRUE(t.link_ok(start + 2s));
    EXPECT_TRUE(t.link_ok(start + 3s));
    EXPECT_FALSE(t.link_ok(start + 3s + 1ms));

    t.handle(heartbeat(kVehicle, false, 0), start + 5s);  // vehicle comes back
    EXPECT_TRUE(t.link_ok(start + 5s));
}

TEST(Telemetry, GroundStationHeartbeatsDoNotCountAsAVehicle) {
    Telemetry t;
    const auto now = Clock::now();
    t.handle(gcs_heartbeat(255), now);
    EXPECT_FALSE(t.target_system().has_value());
    EXPECT_FALSE(t.link_ok(now));
}

TEST(Telemetry, GlobalPositionIsConvertedToDegreesAndMetres) {
    Telemetry t;
    const auto now = Clock::now();
    t.handle(heartbeat(kVehicle, false, 0), now);
    t.handle(position(kVehicle, -378497000, 1449680000, 20000, 10000), now);

    EXPECT_DOUBLE_EQ(t.state().lat_deg, -37.8497);
    EXPECT_DOUBLE_EQ(t.state().lon_deg, 144.968);
    EXPECT_FLOAT_EQ(t.state().alt_msl_m, 20.0F);
    EXPECT_FLOAT_EQ(t.state().rel_alt_m, 10.0F);
}

TEST(Telemetry, DataIsIgnoredBeforeAVehicleIsFoundAndFromOtherSystems) {
    Telemetry t;
    const auto now = Clock::now();
    t.handle(position(kVehicle, 10, 10, 0, 0), now);  // before any heartbeat
    EXPECT_EQ(t.state().lat_deg, 0.0);

    t.handle(heartbeat(kVehicle, false, 0), now);
    t.handle(heartbeat(2, true, 3), now);  // a second vehicle
    t.handle(position(2, 500000000, 500000000, 0, 0), now);
    EXPECT_EQ(t.target_system(), kVehicle);
    EXPECT_FALSE(t.state().armed);
    EXPECT_EQ(t.state().lat_deg, 0.0);
}

TEST(Telemetry, AttitudeIsConvertedFromRadiansToDegrees) {
    Telemetry t;
    const auto now = Clock::now();
    t.handle(heartbeat(kVehicle, false, 0), now);

    mavlink_message_t msg{};
    mavlink_msg_attitude_pack_chan(kVehicle, MAV_COMP_ID_AUTOPILOT1, kChan, &msg, 1000,
                                   0.1F, -0.2F, 3.14159265F, 0, 0, 0);
    t.handle(msg, now);
    EXPECT_NEAR(t.state().roll_deg, 5.7296, 0.001);
    EXPECT_NEAR(t.state().pitch_deg, -11.4592, 0.001);
    EXPECT_NEAR(t.state().yaw_deg, 180.0, 0.001);
}

TEST(Telemetry, StatusTextIsCapturedWhenAll50CharactersAreUsed) {
    Telemetry t;
    const auto now = Clock::now();
    t.handle(heartbeat(kVehicle, false, 0), now);

    char text[50];
    std::memset(text, 'x', sizeof text);  // full length: no null terminator on the wire
    mavlink_message_t msg{};
    mavlink_msg_statustext_pack_chan(kVehicle, MAV_COMP_ID_AUTOPILOT1, kChan, &msg,
                                     MAV_SEVERITY_WARNING, text, 0, 0);
    t.handle(msg, now);
    EXPECT_EQ(t.state().last_status_text, std::string(50, 'x'));
}

TEST(Telemetry, MissionProgressCurrentItemTotalAndLastReached) {
    Telemetry t;
    const auto now = Clock::now();
    t.handle(heartbeat(kVehicle, true, 3 /* AUTO */), now);

    mavlink_mission_current_t c{};
    c.seq = 3;
    c.total = 7;
    mavlink_message_t msg{};
    mavlink_msg_mission_current_encode_chan(kVehicle, MAV_COMP_ID_AUTOPILOT1, kChan, &msg, &c);
    t.handle(msg, now);
    EXPECT_EQ(t.state().mission_current, 3);
    EXPECT_EQ(t.state().mission_total, 7);

    mavlink_mission_item_reached_t r{};
    r.seq = 2;
    mavlink_msg_mission_item_reached_encode_chan(kVehicle, MAV_COMP_ID_AUTOPILOT1, kChan, &msg, &r);
    t.handle(msg, now);
    EXPECT_EQ(t.state().mission_last_reached, 2);

    c.total = 0;  // extension not filled in: keep the last known total
    mavlink_msg_mission_current_encode_chan(kVehicle, MAV_COMP_ID_AUTOPILOT1, kChan, &msg, &c);
    t.handle(msg, now);
    EXPECT_EQ(t.state().mission_total, 7);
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
