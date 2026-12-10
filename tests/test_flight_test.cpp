#include "gcs/flight_test.hpp"

#include "fake_vehicle.hpp"

#include <memory>
#include <gtest/gtest.h>

#include <string>

using namespace std::chrono_literals;
using Result = gcs::FlightTest::Result;

namespace {

class FlightTestTest : public ::testing::Test {
protected:
    gcs::test::FakeVehicle vehicle;
    const std::shared_ptr<gcs::VehicleSession> session_owner = gcs::make_vehicle_session(vehicle, gcs::flight_test_streams(), [this] { return vehicle.now; });
    gcs::VehicleSession& session = *session_owner;
    const std::shared_ptr<gcs::VehicleRegistry> vehicles_owner = gcs::make_vehicle_registry();
    gcs::VehicleRegistry& vehicles = *vehicles_owner;
    const std::shared_ptr<gcs::FlightTest> test_owner = gcs::make_flight_test(session, "fake", 300s, vehicles, [](const std::string&) {},
                         [this] { return vehicle.now; });
    gcs::FlightTest& test = *test_owner;
    Result result = Result::Running;

    // Runs the test for a while: the vehicle reports 10 times a second.
    void run(std::chrono::milliseconds duration = 2s) {
        for (auto elapsed = 0ms; elapsed < duration && result == Result::Running; elapsed += 100ms) {
            vehicle.now += 100ms;
            vehicle.telemetry();
            result = test.step();
        }
    }

    // Up to the point where the mission is running.
    void start() {
        run();
        ASSERT_EQ(vehicle.custom_mode, gcs::copter_mode::kAuto);
        ASSERT_TRUE(vehicle.armed);
    }

    void reach_items(std::uint16_t first, std::uint16_t last) {
        for (auto sequence_number = first; sequence_number <= last; ++sequence_number) {
            vehicle.reached(sequence_number);
            run(200ms);
        }
    }

    void make_submarine() { vehicle.type = MAV_TYPE_SUBMARINE; }
};

TEST_F(FlightTestTest, CopterPassesWhenItFliesEveryItemAndDisarms) {
    start();
    vehicle.relative_altitude_m = 15.0F;
    reach_items(1, 6);
    vehicle.relative_altitude_m = 0.0F;
    vehicle.armed = false;
    run();
    EXPECT_EQ(result, Result::Passed);
    EXPECT_EQ(test.summary().items_reached, 6);
}

TEST_F(FlightTestTest, KeepsTryingToArmWhilePreArmChecksFail) {
    vehicle.arm_rejections = 3;
    run(15s);
    EXPECT_TRUE(vehicle.armed);
    EXPECT_EQ(test.summary().arm_attempts, 4);
}

TEST_F(FlightTestTest, FailsIfTheVehicleDisarmsBeforeReachingEveryItem) {
    start();
    reach_items(1, 3);
    vehicle.armed = false;
    run(5s);
    EXPECT_EQ(result, Result::Failed);
    EXPECT_EQ(test.summary().failure, "disarmed before reaching every mission item");
}

TEST_F(FlightTestTest, FailsIfACopterNeverReachedMissionAltitude) {
    start();
    vehicle.relative_altitude_m = 5.0F;
    reach_items(1, 6);
    vehicle.armed = false;
    run();
    EXPECT_EQ(result, Result::Failed);
    EXPECT_NE(test.summary().failure.find("never reached mission altitude"), std::string::npos);
}

TEST_F(FlightTestTest, FailsWhenTheVehicleRejectsTheMission) {
    vehicle.reject_upload = true;
    run();
    EXPECT_EQ(result, Result::Failed);
    EXPECT_NE(test.summary().failure.find("upload"), std::string::npos);
}

TEST_F(FlightTestTest, FailsAfterTheTimeout) {
    vehicle.gps_fix = GPS_FIX_TYPE_NO_FIX;
    run(2s);
    vehicle.now += 300s;
    run();
    EXPECT_EQ(result, Result::Failed);
    EXPECT_EQ(test.summary().failure, "timed out after 300 s");
}

TEST_F(FlightTestTest, SubmarineIsDisarmedOnceItHasSurfacedAndThenPasses) {
    make_submarine();
    start();
    vehicle.relative_altitude_m = -5.0F;
    reach_items(1, 4);
    vehicle.relative_altitude_m = 0.0F;
    reach_items(5, 5);
    run();
    EXPECT_FALSE(vehicle.armed);
    EXPECT_EQ(result, Result::Passed);
    EXPECT_EQ(test.summary().height_word, "depth");
}

TEST_F(FlightTestTest, SubmarineIsNotDisarmedWhileStillSubmerged) {
    make_submarine();
    start();
    vehicle.relative_altitude_m = -5.0F;
    reach_items(1, 5);
    run();
    EXPECT_TRUE(vehicle.armed);
    EXPECT_EQ(result, Result::Running);
}

TEST_F(FlightTestTest, FailsIfASubmarineNeverReachedDepth) {
    make_submarine();
    start();
    vehicle.relative_altitude_m = -2.0F;
    reach_items(1, 4);
    vehicle.relative_altitude_m = 0.0F;
    reach_items(5, 5);
    run();
    EXPECT_EQ(result, Result::Failed);
    EXPECT_NE(test.summary().failure.find("never reached mission depth"), std::string::npos);
}

}  // namespace
