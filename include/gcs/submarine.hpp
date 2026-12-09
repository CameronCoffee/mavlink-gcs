#pragma once

#include "gcs/vehicle.hpp"

namespace gcs {

// ArduSub: dives, surfaces, and stays armed until told otherwise.
class Submarine final : public Vehicle {
public:
    std::string mode_name(std::uint32_t custom_mode) const override;
    const char* height_label() const override;
    float height(float rel_alt_m) const override;
    Plan command(std::string_view verb, std::istream& args, const VehicleState& s) const override;
    SquareSpec square_spec() const override;
    std::vector<MissionItem> square(double lat_deg, double lon_deg, float side_m,
                                    float height_m) const override;
    std::optional<std::string> disarm_after_mission(const VehicleState& s) const override;
    std::optional<std::string> height_failure(float max_height_m, float target_m) const override;
};

class SubmarineFactory final : public VehicleFactory {
private:
    std::shared_ptr<const Vehicle> create() const override;
};

}  // namespace gcs
