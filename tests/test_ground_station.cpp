#include "gcs/ground_station.hpp"

#include "fake_vehicle.hpp"

#include <memory>
#include <gtest/gtest.h>

#include <algorithm>
#include <string>
#include <vector>

using namespace std::chrono_literals;

namespace {

class GroundStationTest : public ::testing::Test {
protected:
    gcs::test::FakeVehicle vehicle;
    std::vector<std::string> lines;
    const std::shared_ptr<gcs::VehicleSession> session_owner = gcs::make_vehicle_session(vehicle, gcs::ground_station_streams(), [this] { return vehicle.now; });
    gcs::VehicleSession& session = *session_owner;
    const std::shared_ptr<gcs::VehicleRegistry> vehicles_owner = gcs::make_vehicle_registry();
    gcs::VehicleRegistry& vehicles = *vehicles_owner;
    const std::shared_ptr<gcs::GroundStation> station_owner = gcs::make_ground_station(session, "sitl:5760", vehicles, [this](const std::string& line) { lines.push_back(line); },
                               [this] { return vehicle.now; });
    gcs::GroundStation& station = *station_owner;

    int logged(const std::string& text) const {
        return static_cast<int>(std::count_if(lines.begin(), lines.end(), [&](const std::string& line) {
            return line.find(text) != std::string::npos;
        }));
    }
};

TEST_F(GroundStationTest, AFailedConnectionAsksTheCallerToWait) {
    vehicle.refuse_connection = true;
    EXPECT_FALSE(station.step());
    EXPECT_EQ(logged("connect failed"), 1);
}

TEST_F(GroundStationTest, ReportsTheLinkComingUpAndGoingDown) {
    vehicle.heartbeat();
    station.step();
    vehicle.now += 4s;
    station.step();
    EXPECT_EQ(logged("LINK OK"), 1);
    EXPECT_EQ(logged("LINK LOST"), 1);
}

TEST_F(GroundStationTest, WarnsOnceWhenConnectedButTheVehicleIsSilent) {
    station.step();
    vehicle.now += 6s;
    station.step();
    station.step();
    EXPECT_EQ(logged("no vehicle heartbeat after 5 s"), 1);
}

TEST_F(GroundStationTest, LogsEachNewStatusTextAndReachedItemOnce) {
    vehicle.heartbeat();
    station.step();
    vehicle.status_text("PreArm: GPS");
    vehicle.reached(2);
    station.step();
    station.step();
    EXPECT_EQ(logged("vehicle: PreArm: GPS"), 1);
    EXPECT_EQ(logged("mission: reached item 2"), 1);
}

TEST_F(GroundStationTest, PrintsTheStatusLineEachSecondUnlessWatchIsOff) {
    vehicle.heartbeat();
    station.step();
    vehicle.now += 1s;
    station.step();
    EXPECT_EQ(logged("sys 1"), 1);
    station.execute("watch off");
    vehicle.now += 1s;
    station.step();
    EXPECT_EQ(logged("sys 1"), 1);
}

TEST_F(GroundStationTest, TypedCommandsReachTheVehicle) {
    vehicle.heartbeat();
    station.step();
    station.execute("arm");
    station.step();
    EXPECT_TRUE(vehicle.armed);
    EXPECT_EQ(logged("arm: accepted"), 1);
}

}  // namespace
