#include "gcs/plans.hpp"

#include <gtest/gtest.h>

#include <string>
#include <vector>

namespace mode = gcs::copter_mode;
using Steps = std::vector<std::string>;

namespace {

gcs::VehicleState vehicle(bool armed, std::uint32_t custom_mode) {
    gcs::VehicleState state;
    state.armed = armed;
    state.custom_mode = custom_mode;
    return state;
}

// Step labels, for readable expectations: {"mode GUIDED", "arm", "takeoff to 10 m"}.
Steps labels(const std::vector<gcs::Command>& steps) {
    Steps out;
    for (const auto& step : steps) {
        out.push_back(step.label);
    }
    return out;
}

}  // namespace

TEST(Plans, ArmFromAnotherModeSwitchesToGuidedFirst) {
    EXPECT_EQ(labels(gcs::plan::arm(vehicle(false, mode::kLoiter))), (Steps{"mode GUIDED", "arm"}));
}

TEST(Plans, ArmInGuidedIsJustArm) {
    EXPECT_EQ(labels(gcs::plan::arm(vehicle(false, mode::kGuided))), (Steps{"arm"}));
}

TEST(Plans, ArmWhenAlreadyArmedIsNothing) {
    EXPECT_TRUE(gcs::plan::arm(vehicle(true, mode::kLoiter)).empty());
}

TEST(Plans, TakeoffFromTheGroundInAnotherMode) {
    EXPECT_EQ(labels(gcs::plan::takeoff(vehicle(false, mode::kLoiter), 10)),
              (Steps{"mode GUIDED", "arm", "takeoff to 10 m"}));
}

TEST(Plans, TakeoffFromTheGroundInGuidedSkipsTheModeChange) {
    EXPECT_EQ(labels(gcs::plan::takeoff(vehicle(false, mode::kGuided), 10)),
              (Steps{"arm", "takeoff to 10 m"}));
}

TEST(Plans, TakeoffWhenArmedInAnotherModeChangesModeButDoesNotArmAgain) {
    EXPECT_EQ(labels(gcs::plan::takeoff(vehicle(true, mode::kLoiter), 10)),
              (Steps{"mode GUIDED", "takeoff to 10 m"}));
}

TEST(Plans, TakeoffWhenArmedInGuidedIsJustTakeoffToTheGivenAltitude) {
    const auto steps = gcs::plan::takeoff(vehicle(true, mode::kGuided), 25);
    EXPECT_EQ(labels(steps), (Steps{"takeoff to 25 m"}));
    EXPECT_FLOAT_EQ(steps[0].parameters[6], 25.0F);  // param7 = altitude
}

TEST(Plans, FlyMissionFromTheGroundArmsInGuidedThenSwitchesToAuto) {
    EXPECT_EQ(labels(gcs::plan::fly_mission(vehicle(false, mode::kLoiter))),
              (Steps{"mode GUIDED", "arm", "mode AUTO", "mission start"}));
}

TEST(Plans, FlyMissionWhenArmedGoesStraightToAuto) {
    EXPECT_EQ(labels(gcs::plan::fly_mission(vehicle(true, mode::kLoiter))),
              (Steps{"mode AUTO", "mission start"}));
}
