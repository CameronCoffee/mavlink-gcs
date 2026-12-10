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
