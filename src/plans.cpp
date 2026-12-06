#include "gcs/plans.hpp"

namespace gcs::plan {

std::vector<Command> arm(const VehicleState& s) {
    std::vector<Command> steps;
    if (s.armed) {
        return steps;
    }
    if (s.custom_mode != copter_mode::kGuided) {
        steps.push_back(cmd::set_mode(copter_mode::kGuided));
    }
    steps.push_back(cmd::arm());
    return steps;
}

std::vector<Command> takeoff(const VehicleState& s, float altitude_m) {
    std::vector<Command> steps;
    if (s.custom_mode != copter_mode::kGuided) {
        steps.push_back(cmd::set_mode(copter_mode::kGuided));
    }
    if (!s.armed) {
        steps.push_back(cmd::arm());
    }
    steps.push_back(cmd::takeoff(altitude_m));
    return steps;
}

std::vector<Command> fly_mission(const VehicleState& s) {
    std::vector<Command> steps = arm(s);
    steps.push_back(cmd::set_mode(copter_mode::kAuto));
    steps.push_back(cmd::mission_start());
    return steps;
}

}  // namespace gcs::plan
