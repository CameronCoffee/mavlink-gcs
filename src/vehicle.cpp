#include "gcs/vehicle.hpp"

#include "gcs/copter.hpp"
#include "gcs/plans.hpp"
#include "gcs/submarine.hpp"

#include <algorithm>
#include <cctype>

namespace gcs {

std::optional<std::uint32_t> Vehicle::mode_from_name(std::string_view name) const {
    std::string upper(name);
    std::transform(upper.begin(), upper.end(), upper.begin(),
                   [](unsigned char character) { return static_cast<char>(std::toupper(character)); });
    for (std::uint32_t mode = 0; mode <= 30; ++mode) {
        if (mode_name(mode) == upper) {
            return mode;
        }
    }
    return std::nullopt;
}

Command Vehicle::set_mode(std::uint32_t custom_mode) const {
    return cmd::set_mode(custom_mode, mode_name(custom_mode));
}

MissionPlan Vehicle::plan_square(std::istream& arguments, const VehicleState& state) const {
    constexpr float kMinSideM = 5.0F;
    constexpr float kMaxSideM = 500.0F;
    const SquareSettings settings = square_settings();
    float side_m = settings.side_m;
    float height_m = settings.height_m;
    arguments >> side_m >> height_m;

    const auto metres = [](float value) { return std::to_string(static_cast<int>(value)); };
    if (side_m < kMinSideM || side_m > kMaxSideM || height_m < settings.min_height_m ||
        height_m > settings.max_height_m) {
        return {.refusal = "side must be " + metres(kMinSideM) + "-" + metres(kMaxSideM) +
                           " m and " + settings.height_word + " " +
                           metres(settings.min_height_m) + "-" + metres(settings.max_height_m) + " m"};
    }
    if (state.gps_fix_type < GPS_FIX_TYPE_3D_FIX) {
        return {.refusal = "no 3D GPS fix: can't place a mission around the vehicle"};
    }
    MissionPlan plan{.items = square(state.latitude_deg, state.longitude_deg, side_m, height_m),
                     .name = settings.name,
                     .height_word = settings.height_word,
                     .height_m = height_m};
    plan.description = std::to_string(plan.items.size()) + " items, " + metres(side_m) +
                       " m side, " + metres(height_m) + " m " + settings.height_word;
    return plan;
}

Plan Vehicle::plan_for(std::string_view verb, std::istream& arguments,
                       const VehicleState& state) const {
    if (verb == "arm") {
        return {.steps = {cmd::arm()}};
    }
    if (verb == "disarm") {
        return {.steps = {cmd::disarm()}};
    }
    if (verb == "mission fly") {
        return {.steps = plan::fly_mission(state)};
    }
    if (verb == "mode") {
        std::string name;
        arguments >> name;
        if (const auto mode = mode_from_name(name)) {
            return {.steps = {set_mode(*mode)}};
        }
        return {.refusal = "unknown mode '" + name + "'"};
    }
    return plan_movement(verb, arguments, state);
}

namespace {

class VehicleRegistryImpl final : public VehicleRegistry {
public:
    VehicleRegistryImpl();

    std::shared_ptr<const Vehicle> get(std::uint8_t mav_type) const override;

private:
    std::shared_ptr<const Vehicle> copter_;
    std::shared_ptr<const Vehicle> submarine_;
};

}  // namespace

VehicleRegistryImpl::VehicleRegistryImpl()
    : copter_(std::make_shared<Copter>()), submarine_(std::make_shared<Submarine>()) {}

std::shared_ptr<const Vehicle> VehicleRegistryImpl::get(std::uint8_t mav_type) const {
    return mav_type == MAV_TYPE_SUBMARINE ? submarine_ : copter_;
}

std::shared_ptr<VehicleRegistry> make_vehicle_registry() {
    return std::make_shared<VehicleRegistryImpl>();
}

}  // namespace gcs
