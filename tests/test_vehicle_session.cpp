#include "gcs/vehicle_session.hpp"

#include "fake_vehicle.hpp"

#include <memory>
#include <gtest/gtest.h>

using namespace std::chrono_literals;

namespace {

class VehicleSessionTest : public ::testing::Test {
protected:
    gcs::test::FakeVehicle vehicle;
    const std::shared_ptr<gcs::VehicleSession> session_owner = gcs::make_vehicle_session(vehicle, {{MAVLINK_MSG_ID_GPS_RAW_INT, 1}}, [this] { return vehicle.now; });
    gcs::VehicleSession& session = *session_owner;

    // COMMAND_LONGs that ask for a message stream
    std::size_t stream_requests() const {
        std::size_t count = 0;
        for (const auto& command : vehicle.commands) {
            count += command.command == MAV_CMD_SET_MESSAGE_INTERVAL ? 1 : 0;
        }
        return count;
    }
};

TEST_F(VehicleSessionTest, ReportsAFailedConnectionAndSendsNothing) {
    vehicle.refuse_connection = true;
    EXPECT_TRUE(session.step().connect_failed);
    EXPECT_EQ(vehicle.heartbeats_received, 0);
}

TEST_F(VehicleSessionTest, SendsTheGcsHeartbeatOncePerSecond) {
    EXPECT_TRUE(session.step().connected);
    vehicle.now += 999ms;
    session.step();
    EXPECT_EQ(vehicle.heartbeats_received, 1);
    vehicle.now += 1ms;
    session.step();
    EXPECT_EQ(vehicle.heartbeats_received, 2);
}

TEST_F(VehicleSessionTest, RequestsTelemetryOnceWhenTheVehicleIsHeard) {
    vehicle.heartbeat();
    const auto report = session.step();
    EXPECT_EQ(report.link_changed, true);
    EXPECT_EQ(report.streams_requested_from, 1);
    session.step();
    EXPECT_EQ(stream_requests(), 1U);
}

TEST_F(VehicleSessionTest, RequestsTelemetryAgainAfterTheLinkIsLost) {
    vehicle.heartbeat();
    session.step();
    vehicle.now += 4s;
    EXPECT_EQ(session.step().link_changed, false);
    vehicle.heartbeat();
    EXPECT_EQ(session.step().link_changed, true);
    EXPECT_EQ(stream_requests(), 2U);
}

TEST_F(VehicleSessionTest, ReportsALostConnectionAndReconnectsOnTheNextStep) {
    session.step();
    vehicle.drop_connection = true;
    EXPECT_TRUE(session.step().connection_lost);
    EXPECT_TRUE(session.step().connected);
}

}  // namespace
