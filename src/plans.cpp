#include "gcs/plans.hpp"

namespace gcs::plan {

std::vector<Command> arm(const VehicleState& state) {
    std::vector<Command> steps;
    if (state.armed) {
        return steps;
    }
    if (state.custom_mode != ardupilot_mode::kGuided) {
        steps.push_back(cmd::set_mode(ardupilot_mode::kGuided, "GUIDED"));
    }
    steps.push_back(cmd::arm());
    return steps;
}

std::vector<Command> takeoff(const VehicleState& state, float altitude_m) {
    std::vector<Command> steps;
    if (state.custom_mode != ardupilot_mode::kGuided) {
        steps.push_back(cmd::set_mode(ardupilot_mode::kGuided, "GUIDED"));
    }
    if (!state.armed) {
        steps.push_back(cmd::arm());
    }
    steps.push_back(cmd::takeoff(altitude_m));
    return steps;
}

std::vector<Command> fly_mission(const VehicleState& state) {
    std::vector<Command> steps = arm(state);
    steps.push_back(cmd::set_mode(ardupilot_mode::kAuto, "AUTO"));
    steps.push_back(cmd::mission_start());
    return steps;
}

}  // namespace gcs::plan
