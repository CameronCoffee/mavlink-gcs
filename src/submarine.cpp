#include "gcs/submarine.hpp"

namespace gcs {

namespace {

constexpr float kDepthToleranceM = 1.0F;

}  // namespace

std::string Submarine::mode_name(std::uint32_t custom_mode) const {
    switch (custom_mode) {
    case 0: return "STABILIZE";
    case 1: return "ACRO";
    case 2: return "ALT_HOLD";  // depth hold
    case 3: return "AUTO";
    case 4: return "GUIDED";
    case 7: return "CIRCLE";
    case 9: return "SURFACE";
    case 16: return "POSHOLD";
    case 19: return "MANUAL";
    default: return "MODE(" + std::to_string(custom_mode) + ")";
    }
}

const char* Submarine::height_label() const { return "depth"; }

float Submarine::height(float rel_alt_m) const { return -rel_alt_m; }

Plan Submarine::command(std::string_view verb, std::istream&, const VehicleState&) const {
    if (verb == "surface") {
        return {{set_mode(sub_mode::kSurface)}, ""};
    }
    // Refused here, not left to the vehicle: mode 9 is LAND on a copter but SURFACE on a sub.
    return {{}, std::string(verb) +
                    " is a copter command; this vehicle is a submarine (use surface)"};
}

SquareSpec Submarine::square_spec() const {
    return {"dive square mission (submarine)", "depth", 20.0F, 5.0F, 1.0F, 50.0F};
}

std::vector<MissionItem> Submarine::square(double lat_deg, double lon_deg, float side_m,
                                           float height_m) const {
    return mission::dive_square(lat_deg, lon_deg, side_m, height_m);
}

// A submarine stays armed at the surface, so it is disarmed once it is back up.
std::optional<std::string> Submarine::disarm_after_mission(const VehicleState& s) const {
    if (height(s.rel_alt_m) < kDepthToleranceM) {
        return "surfaced; disarming";
    }
    return std::nullopt;
}

std::optional<std::string> Submarine::height_failure(float max_height_m, float target_m) const {
    if (max_height_m < target_m - kDepthToleranceM) {
        return "never reached mission depth (max " + std::to_string(max_height_m) + " m)";
    }
    return std::nullopt;
}

std::shared_ptr<const Vehicle> SubmarineFactory::create() const { return std::make_shared<Submarine>(); }

}  // namespace gcs
