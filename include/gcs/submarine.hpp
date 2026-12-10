#pragma once

#include "gcs/vehicle.hpp"

namespace gcs {

// ArduSub: dives, surfaces, and stays armed until told otherwise.
class Submarine final : public Vehicle {
public:
    std::string mode_name(std::uint32_t custom_mode) const override;
    const char* height_label() const override;
    float height(float relative_altitude_m) const override;
    std::optional<std::string> disarm_after_mission(const VehicleState& state) const override;
    std::optional<std::string> height_failure(float max_height_m, float target_m) const override;

private:
    Plan plan_movement(std::string_view verb, std::istream& arguments,
                       const VehicleState& state) const override;
    SquareSettings square_settings() const override;
    std::vector<MissionItem> square(double latitude_deg, double longitude_deg, float side_m,
                                    float height_m) const override;
};

}  // namespace gcs
