#include "gcs/copter.hpp"
#include "gcs/submarine.hpp"

#include <memory>
#include <gtest/gtest.h>

#include <sstream>
#include <string>

namespace {

bool gets_submarine(std::uint8_t mav_type) {
    const auto vehicle = gcs::make_vehicle_registry()->get(mav_type);
    return dynamic_cast<const gcs::Submarine*>(vehicle.get()) != nullptr;
}

gcs::Plan plan_for(const gcs::Vehicle& vehicle, const std::string& verb, const std::string& rest = "") {
    std::istringstream inSS(rest);
    return vehicle.plan_for(verb, inSS, gcs::VehicleState{});
}

TEST(Vehicle, OnlyASubmarineTypeGetsTheSubmarine) {
    EXPECT_TRUE(gets_submarine(MAV_TYPE_SUBMARINE));
    EXPECT_FALSE(gets_submarine(MAV_TYPE_QUADROTOR));
    EXPECT_FALSE(gets_submarine(MAV_TYPE_HEXAROTOR));
    EXPECT_FALSE(gets_submarine(0));  // type not known yet
}

TEST(Vehicle, TheRegistryKeepsOneVehicleOfEachKind) {
    const std::shared_ptr<gcs::VehicleRegistry> vehicles_owner = gcs::make_vehicle_registry();
    const gcs::VehicleRegistry& vehicles = *vehicles_owner;
    EXPECT_EQ(vehicles.get(MAV_TYPE_QUADROTOR), vehicles.get(MAV_TYPE_HEXAROTOR));
    EXPECT_NE(vehicles.get(MAV_TYPE_QUADROTOR), vehicles.get(MAV_TYPE_SUBMARINE));
}

gcs::MissionPlan plan_square(const gcs::Vehicle& vehicle, const std::string& typed,
                             std::uint8_t gps_fix = GPS_FIX_TYPE_3D_FIX) {
    std::istringstream inSS(typed);
    gcs::VehicleState state;
    state.gps_fix_type = gps_fix;
    return vehicle.plan_square(inSS, state);
}

TEST(Vehicle, PlansItsOwnDefaultSquare) {
    EXPECT_EQ(plan_square(gcs::Copter{}, "").description, "7 items, 40 m side, 15 m altitude");
    EXPECT_EQ(plan_square(gcs::Submarine{}, "").description, "6 items, 20 m side, 5 m depth");
}

TEST(Vehicle, RefusesASquareOutsideItsLimits) {
    EXPECT_EQ(plan_square(gcs::Copter{}, "4").refusal, "side must be 5-500 m and altitude 5-100 m");
    EXPECT_EQ(plan_square(gcs::Submarine{}, "20 90").refusal,
              "side must be 5-500 m and depth 1-50 m");
    EXPECT_TRUE(plan_square(gcs::Submarine{}, "20 90").items.empty());
}

TEST(Vehicle, NeedsA3dFixToPlaceASquare) {
    EXPECT_FALSE(plan_square(gcs::Copter{}, "", GPS_FIX_TYPE_NO_FIX).refusal.empty());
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
    EXPECT_EQ(plan_for(gcs::Copter{}, "surface").refusal, "surface is not a copter command");
    for (const auto* verb : {"takeoff", "land", "rtl"}) {
        EXPECT_TRUE(plan_for(gcs::Submarine{}, verb).steps.empty()) << verb;
        EXPECT_FALSE(plan_for(gcs::Submarine{}, verb).refusal.empty()) << verb;
    }
}

TEST(Vehicle, RefusesAModeItDoesNotHave) {
    EXPECT_EQ(plan_for(gcs::Copter{}, "mode", "manual").refusal, "unknown mode 'manual'");
    EXPECT_EQ(plan_for(gcs::Submarine{}, "mode", "manual").steps.size(), 1U);
}

TEST(Vehicle, BothArmAndRefuseAnUnknownCommand) {
    EXPECT_EQ(plan_for(gcs::Copter{}, "arm").steps.size(), 1U);
    EXPECT_EQ(plan_for(gcs::Submarine{}, "arm").steps.size(), 1U);
    EXPECT_FALSE(plan_for(gcs::Copter{}, "hover").refusal.empty());
    EXPECT_FALSE(plan_for(gcs::Submarine{}, "hover").refusal.empty());
}

TEST(Vehicle, RefusesATakeoffAltitudeOutOfRange) {
    EXPECT_FALSE(plan_for(gcs::Copter{}, "takeoff", "500").refusal.empty());
    EXPECT_TRUE(plan_for(gcs::Copter{}, "takeoff", "20").refusal.empty());
}

TEST(Vehicle, OnlyASubmarineNeedsDisarmingAndOnlyAtTheSurface) {
    gcs::VehicleState state;
    EXPECT_FALSE(gcs::Copter{}.disarm_after_mission(state).has_value());
    EXPECT_TRUE(gcs::Submarine{}.disarm_after_mission(state).has_value());
    state.relative_altitude_m = -3.0F;
    EXPECT_FALSE(gcs::Submarine{}.disarm_after_mission(state).has_value());
}

}  // namespace
