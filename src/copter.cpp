#include "gcs/copter.hpp"

#include "gcs/plans.hpp"

namespace gcs {

std::string Copter::mode_name(std::uint32_t custom_mode) const {
    switch (custom_mode) {
    case 0: return "STABILIZE";
    case 1: return "ACRO";
    case 2: return "ALT_HOLD";
    case 3: return "AUTO";
    case 4: return "GUIDED";
    case 5: return "LOITER";
    case 6: return "RTL";
    case 7: return "CIRCLE";
    case 9: return "LAND";
    case 11: return "DRIFT";
    case 13: return "SPORT";
    case 14: return "FLIP";
    case 15: return "AUTOTUNE";
    case 16: return "POSHOLD";
    case 17: return "BRAKE";
    case 18: return "THROW";
    case 21: return "SMART_RTL";
    default: return "MODE(" + std::to_string(custom_mode) + ")";
    }
}

const char* Copter::height_label() const { return "alt"; }

float Copter::height(float relative_altitude_m) const { return relative_altitude_m; }

Plan Copter::plan_movement(std::string_view verb, std::istream& arguments,
                           const VehicleState& state) const {
    if (verb == "takeoff") {
        float altitude = 10.0F;
        arguments >> altitude;
        if (altitude < 1.0F || altitude > 100.0F) {
            return {{}, "takeoff altitude must be 1-100 m"};
        }
        return {plan::takeoff(state, altitude), ""};
    }
    if (verb == "land") {
        return {{set_mode(copter_mode::kLand)}, ""};
    }
    if (verb == "rtl") {
        return {{set_mode(copter_mode::kRtl)}, ""};
    }
    return {{}, std::string(verb) + " is not a copter command"};
}

SquareSettings Copter::square_settings() const {
    return {"square mission", "altitude", 40.0F, 15.0F, 5.0F, 100.0F};
}

std::vector<MissionItem> Copter::square(double latitude_deg, double longitude_deg, float side_m,
                                        float height_m) const {
    return mission::square(latitude_deg, longitude_deg, side_m, height_m);
}

// A copter lands and disarms itself.
std::optional<std::string> Copter::disarm_after_mission(const VehicleState&) const {
    return std::nullopt;
}

std::optional<std::string> Copter::height_failure(float max_height_m, float target_m) const {
    if (max_height_m < target_m * 0.9F) {
        return "never reached mission altitude (max " + std::to_string(max_height_m) + " m)";
    }
    return std::nullopt;
}

}  // namespace gcs
