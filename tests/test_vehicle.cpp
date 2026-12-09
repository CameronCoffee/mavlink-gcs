#include "gcs/copter.hpp"
#include "gcs/submarine.hpp"

#include <gtest/gtest.h>

#include <sstream>
#include <string>

namespace {

bool makes_submarine(std::uint8_t mav_type) {
    const auto vehicle = gcs::VehicleFactoryGenerator{}.factory_for(mav_type)->make();
    return dynamic_cast<const gcs::Submarine*>(vehicle.get()) != nullptr;
}

gcs::Plan command(const gcs::Vehicle& vehicle, const std::string& verb, const std::string& rest = "") {
    std::istringstream args(rest);
    return vehicle.command(verb, args, gcs::VehicleState{});
}

TEST(Vehicle, OnlyASubmarineTypeGetsTheSubmarine) {
    EXPECT_TRUE(makes_submarine(MAV_TYPE_SUBMARINE));
    EXPECT_FALSE(makes_submarine(MAV_TYPE_QUADROTOR));
    EXPECT_FALSE(makes_submarine(MAV_TYPE_HEXAROTOR));
    EXPECT_FALSE(makes_submarine(0));  // type not known yet
}

TEST(Vehicle, TheGeneratorHandsOutTheSameFactoryForTheSameKind) {
    const gcs::VehicleFactoryGenerator vehicles;
    EXPECT_EQ(vehicles.factory_for(MAV_TYPE_QUADROTOR), vehicles.factory_for(MAV_TYPE_HEXAROTOR));
    EXPECT_NE(vehicles.factory_for(MAV_TYPE_QUADROTOR), vehicles.factory_for(MAV_TYPE_SUBMARINE));
}

TEST(Vehicle, EachFactoryCachesItsVehicle) {
    const gcs::VehicleFactoryGenerator vehicles;
    const auto copter = vehicles.factory_for(MAV_TYPE_QUADROTOR)->make();
    EXPECT_EQ(vehicles.factory_for(MAV_TYPE_QUADROTOR)->make(), copter);
    EXPECT_NE(vehicles.factory_for(MAV_TYPE_SUBMARINE)->make(), copter);
}

TEST(Vehicle, HeightIsAltitudeForACopterAndDepthForASubmarine) {
    EXPECT_STREQ(gcs::Copter{}.height_label(), "alt");
    EXPECT_FLOAT_EQ(gcs::Copter{}.height(12.0F), 12.0F);
    EXPECT_STREQ(gcs::Submarine{}.height_label(), "depth");
    EXPECT_FLOAT_EQ(gcs::Submarine{}.height(-5.0F), 5.0F);
}

TEST(Vehicle, LooksUpModesByNameForItsOwnNumbering) {
    EXPECT_EQ(gcs::Submarine{}.mode_from_name("manual"), 19U);
    EXPECT_FALSE(gcs::Copter{}.mode_from_name("manual").has_value());
}

TEST(Vehicle, EachRefusesTheOthersMovementCommands) {
    EXPECT_EQ(command(gcs::Copter{}, "surface").refusal, "surface is a submarine command");
    for (const auto* verb : {"takeoff", "land", "rtl"}) {
        EXPECT_TRUE(command(gcs::Submarine{}, verb).steps.empty()) << verb;
        EXPECT_FALSE(command(gcs::Submarine{}, verb).refusal.empty()) << verb;
    }
}

TEST(Vehicle, RefusesATakeoffAltitudeOutOfRange) {
    EXPECT_FALSE(command(gcs::Copter{}, "takeoff", "500").refusal.empty());
    EXPECT_TRUE(command(gcs::Copter{}, "takeoff", "20").refusal.empty());
}

TEST(Vehicle, OnlyASubmarineNeedsDisarmingAndOnlyAtTheSurface) {
    gcs::VehicleState s;
    EXPECT_FALSE(gcs::Copter{}.disarm_after_mission(s).has_value());
    EXPECT_TRUE(gcs::Submarine{}.disarm_after_mission(s).has_value());
    s.rel_alt_m = -3.0F;
    EXPECT_FALSE(gcs::Submarine{}.disarm_after_mission(s).has_value());
}

}  // namespace
