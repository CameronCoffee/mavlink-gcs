#include "gcs/console.hpp"

#include "gcs/vehicle.hpp"

#include <cstdio>
#include <sstream>
#include <utility>

namespace gcs {

namespace {

const char* const kHelp =
    "commands:\n"
    "  status            print vehicle status now\n"
    "  watch on|off      print status every second (default on)\n"
    "  arm | disarm      arm or disarm the motors\n"
    "  mode <name>       set mode (copter: guided, loiter, rtl, ...; sub: manual, alt_hold, ...)\n"
    "  takeoff [m]       copter: GUIDED + arm if needed, then take off (default 10 m)\n"
    "  land | rtl        copter: land here / return to launch\n"
    "  surface           sub: come up to the surface\n"
    "  mission square [side m] [alt m]\n"
    "                    upload a square around the vehicle (default 40 m, 15 m), then read it\n"
    "                    back and verify it\n"
    "                    sub: [side m] [depth m], a dive square then surface (default 20 m, 5 m)\n"
    "  mission show      download and list the vehicle's mission\n"
    "  mission fly       GUIDED + arm if needed, then AUTO and start the mission\n"
    "  quit";

std::string battery_text(const VehicleState& state) {
    if (!state.battery_v) {
        return "?";
    }
    char text[32];
    if (state.battery_percent) {
        std::snprintf(text, sizeof text, "%.2f V %d%%", *state.battery_v, *state.battery_percent);
    } else {
        std::snprintf(text, sizeof text, "%.2f V", *state.battery_v);
    }
    return text;
}

std::string gps_text(const VehicleState& state) {
    std::string text = gps_fix_name(state.gps_fix_type);
    if (state.satellites) {
        text += " " + std::to_string(*state.satellites) + " sats";
    }
    return text;
}

}  // namespace

std::string status_line(const VehicleState& state, const Vehicle& vehicle) {
    const std::string mode = vehicle.mode_name(state.custom_mode);
    const std::string battery = battery_text(state);
    const std::string gps = gps_text(state);
    char line[320];
    std::snprintf(line, sizeof line,
                  "sys %u  %-9s %-8s pos %.6f,%.6f  %s %5.1f m  hdg %3d  gs %4.1f m/s  "
                  "climb %+4.1f  att r%+5.1f p%+5.1f  batt %s  gps %s",
                  state.system_id, mode.c_str(), state.armed ? "ARMED" : "disarmed", state.latitude_deg, state.longitude_deg,
                  vehicle.height_label(), vehicle.height(state.relative_altitude_m), state.heading_deg,
                  state.groundspeed_mps, state.climb_mps, state.roll_deg, state.pitch_deg, battery.c_str(), gps.c_str());
    std::string text = line;
    if (state.custom_mode == ardupilot_mode::kAuto && state.mission_current) {
        text += "  wp " + std::to_string(*state.mission_current) +
                (state.mission_total ? "/" + std::to_string(*state.mission_total - 1) : "");
    }
    return text;
}

namespace {

class ConsoleImpl final : public Console {
public:
    ConsoleImpl(const Telemetry& telemetry, PlanExecutor& executor, MissionService& missions,
                VehicleRegistry& vehicles, Log log, Now now);

    // The callbacks given to the clients capture this object, so it must not be copied.
    ConsoleImpl(const ConsoleImpl&) = delete;
    ConsoleImpl& operator=(const ConsoleImpl&) = delete;

    void execute(const std::string& line) override;
    bool watch() const override { return watch_; }
    bool quit_requested() const override { return quit_; }
    std::string status() const override;

private:
    void mission(std::istream& arguments);
    void upload_square(std::uint8_t target, std::istream& arguments);
    void show_mission(std::uint8_t target);
    void submit(std::string_view verb, std::istream& arguments);

    const Telemetry& telemetry_;
    PlanExecutor& executor_;
    MissionService& missions_;
    VehicleRegistry& vehicles_;
    Log log_;
    Now now_;
    bool watch_ = true;
    bool quit_ = false;
};

}  // namespace

ConsoleImpl::ConsoleImpl(const Telemetry& telemetry, PlanExecutor& executor,
                         MissionService& missions, VehicleRegistry& vehicles, Log log, Now now)
    : telemetry_(telemetry), executor_(executor), missions_(missions), vehicles_(vehicles),
      log_(std::move(log)), now_(std::move(now)) {}

std::string ConsoleImpl::status() const {
    const auto& state = telemetry_.state();
    return status_line(state, *vehicles_.get(state.mav_type));
}

void ConsoleImpl::execute(const std::string& line) {
    std::istringstream inSS(line);
    std::string verb;
    inSS >> verb;
    if (verb.empty()) {
        return;
    }
    if (verb == "help") {
        log_(kHelp);
    } else if (verb == "status") {
        log_(telemetry_.link_ok(now_()) ? status() : "no vehicle link");
    } else if (verb == "watch") {
        std::string argument;
        inSS >> argument;
        watch_ = argument != "off";
        log_(std::string("watch ") + (watch_ ? "on" : "off"));
    } else if (verb == "mission") {
        mission(inSS);
    } else if (verb == "quit" || verb == "exit") {
        quit_ = true;
    } else {
        submit(verb, inSS);
    }
}

void ConsoleImpl::mission(std::istream& arguments) {
    std::string subcommand;
    arguments >> subcommand;
    const auto target = telemetry_.target_system();
    if (!target || !telemetry_.link_ok(now_())) {
        log_("no vehicle link");
        return;
    }
    if (missions_.busy()) {
        log_("a mission transfer is already in progress");
        return;
    }
    if (subcommand == "square") {
        upload_square(*target, arguments);
    } else if (subcommand == "show") {
        show_mission(*target);
    } else if (subcommand == "fly") {
        submit("mission fly", arguments);
    } else {
        log_("mission square [side] [alt] | mission show | mission fly");
    }
}

void ConsoleImpl::upload_square(std::uint8_t target, std::istream& arguments) {
    const auto& state = telemetry_.state();
    MissionPlan plan = vehicles_.get(state.mav_type)->plan_square(arguments, state);
    if (!plan.refusal.empty()) {
        log_(plan.refusal);
        return;
    }
    log_("uploading square mission: " + plan.description);
    missions_.upload_and_verify(
        target, std::move(plan.items),
        [this](const MissionResult& result) { log_("mission upload: " + to_string(result)); },
        [this](const MissionService::Verification& verification) {
            if (verification.read_back.outcome != MissionOutcome::Success) {
                log_("mission verify: read-back " + to_string(verification.read_back));
            } else if (verification.mismatch) {
                log_("mission verify: MISMATCH - " + *verification.mismatch);
            } else {
                log_("mission verify: read back " + std::to_string(verification.item_count) +
                     " items, all match");
            }
        });
}

void ConsoleImpl::show_mission(std::uint8_t target) {
    missions_.download(
        target, [this](const MissionResult& result, const std::vector<MissionItem>& items) {
            log_("mission download: " + to_string(result));
            for (std::size_t index = 0; index < items.size(); ++index) {
                log_("  " + std::to_string(index) + (index == 0 ? " (home) " : "        ") +
                     mission::describe(items[index]));
            }
        });
}

void ConsoleImpl::submit(std::string_view verb, std::istream& arguments) {
    const auto& state = telemetry_.state();
    executor_.execute(vehicles_.get(state.mav_type)->plan_for(verb, arguments, state));
}

std::shared_ptr<Console> make_console(const Telemetry& telemetry, PlanExecutor& executor,
                                      MissionService& missions, VehicleRegistry& vehicles,
                                      Console::Log log, Console::Now now) {
    return std::make_shared<ConsoleImpl>(telemetry, executor, missions, vehicles, std::move(log),
                                         std::move(now));
}

}  // namespace gcs
