#include "gcs/vehicle.hpp"

#include "gcs/copter.hpp"
#include "gcs/submarine.hpp"

#include <algorithm>
#include <cctype>

namespace gcs {

std::optional<std::uint32_t> Vehicle::mode_from_name(std::string_view name) const {
    std::string upper(name);
    std::transform(upper.begin(), upper.end(), upper.begin(),
                   [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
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

std::shared_ptr<const Vehicle> VehicleFactory::make() {
    if (!cached_) {
        cached_ = create();
    }
    return cached_;
}

VehicleFactoryGenerator::VehicleFactoryGenerator()
    : copter_(std::make_shared<CopterFactory>()),
      submarine_(std::make_shared<SubmarineFactory>()) {}

std::shared_ptr<VehicleFactory> VehicleFactoryGenerator::factory_for(std::uint8_t mav_type) const {
    return mav_type == MAV_TYPE_SUBMARINE ? submarine_ : copter_;
}

}  // namespace gcs
