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
    ConsoleImpl(const Telemetry& telemetry, CommandClient& command_client,
                MissionClient& mission_client, VehicleRegistry& vehicles, Log log, Now now);

    // The callbacks given to the clients capture this object, so it must not be copied.
    ConsoleImpl(const ConsoleImpl&) = delete;
    ConsoleImpl& operator=(const ConsoleImpl&) = delete;

    void execute(const std::string& line) override;
    bool watch() const override { return watch_; }
    bool quit_requested() const override { return quit_; }
    std::string status() const override;

private:
    void mission(std::istream& arguments);
    void upload_square(std::uint8_t target, float side_m, float height_m);
    void show_mission(std::uint8_t target);
    void submit(std::string_view verb, std::istream& arguments);
    void report(const CommandResult& result) const;

    const Telemetry& telemetry_;
    CommandClient& command_client_;
    MissionClient& mission_client_;
    VehicleRegistry& vehicles_;
    Log log_;
    Now now_;
    bool watch_ = true;
    bool quit_ = false;
};

}  // namespace

ConsoleImpl::ConsoleImpl(const Telemetry& telemetry, CommandClient& command_client,
                 MissionClient& mission_client, VehicleRegistry& vehicles, Log log, Now now)
    : telemetry_(telemetry), command_client_(command_client), mission_client_(mission_client),
      vehicles_(vehicles),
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
    if (mission_client_.busy()) {
        log_("a mission transfer is already in progress");
        return;
    }
    if (subcommand == "square") {
        const SquareSpec specification =
            vehicles_.get(telemetry_.state().mav_type)->square_spec();
        float side = specification.side_m;
        float height = specification.height_m;
        arguments >> side >> height;
        if (side < 5.0F || side > 500.0F || height < specification.min_height_m ||
            height > specification.max_height_m) {
            log_("side must be 5-500 m and " + std::string(specification.height_word) + " " +
                 std::to_string(static_cast<int>(specification.min_height_m)) + "-" +
                 std::to_string(static_cast<int>(specification.max_height_m)) + " m");
            return;
        }
        if (telemetry_.state().gps_fix_type < GPS_FIX_TYPE_3D_FIX) {
            log_("no 3D GPS fix: can't place a mission around the vehicle");
            return;
        }
        upload_square(*target, side, height);
    } else if (subcommand == "show") {
        show_mission(*target);
    } else if (subcommand == "fly") {
        submit("mission fly", arguments);
    } else {
        log_("mission square [side] [alt] | mission show | mission fly");
    }
}

void ConsoleImpl::upload_square(std::uint8_t target, float side_m, float height_m) {
    const auto& state = telemetry_.state();
    const auto vehicle = vehicles_.get(state.mav_type);
    auto items = vehicle->square(state.latitude_deg, state.longitude_deg, side_m, height_m);
    log_("uploading square mission: " + std::to_string(items.size()) + " items, " +
         std::to_string(static_cast<int>(side_m)) + " m side, " +
         std::to_string(static_cast<int>(height_m)) + " m " + vehicle->square_spec().height_word);
    mission_client_.upload(target, MAV_COMP_ID_AUTOPILOT1, items,
        [this, target, items](const MissionResult& result) {
            log_("mission upload: " + to_string(result));
            if (result.outcome != MissionOutcome::Success) {
                return;
            }
            // Read it back and check the vehicle stored what we sent.
            mission_client_.download(target, MAV_COMP_ID_AUTOPILOT1,
                [this, items](const MissionResult& download_result, const std::vector<MissionItem>& back) {
                    if (download_result.outcome != MissionOutcome::Success) {
                        log_("mission verify: read-back " + to_string(download_result));
                    } else if (const auto difference = mission::compare(items, back)) {
                        log_("mission verify: MISMATCH - " + *difference);
                    } else {
                        log_("mission verify: read back " + std::to_string(back.size()) +
                             " items, all match");
                    }
                },
                now_());
        },
        now_());
}

void ConsoleImpl::show_mission(std::uint8_t target) {
    mission_client_.download(target, MAV_COMP_ID_AUTOPILOT1,
        [this](const MissionResult& result, const std::vector<MissionItem>& items) {
            log_("mission download: " + to_string(result));
            for (std::size_t index = 0; index < items.size(); ++index) {
                log_("  " + std::to_string(index) + (index == 0 ? " (home) " : "        ") +
                     mission::describe(items[index]));
            }
        },
        now_());
}

// Asks the vehicle for the plan, then logs why it was refused or sends it. Steps that depend on
// each other go as one sequence: CommandClient cancels the rest if a step fails (no arming after a
// failed mode change). Nothing is queued without a live link.
void ConsoleImpl::submit(std::string_view verb, std::istream& arguments) {
    const auto& state = telemetry_.state();
    Plan plan = vehicles_.get(state.mav_type)->plan_for(verb, arguments, state);
    if (!plan.refusal.empty()) {
        log_(plan.refusal);
        return;
    }
    auto& steps = plan.steps;
    std::string labels;
    for (const auto& step : steps) {
        labels += (labels.empty() ? "" : " -> ") + step.label;
    }
    const auto now = now_();
    const auto target = telemetry_.target_system();
    if (!target || !telemetry_.link_ok(now)) {
        log_("no vehicle link: " + labels + " not sent");
        return;
    }
    log_("sending " + labels);
    command_client_.submit_sequence(*target, MAV_COMP_ID_AUTOPILOT1, std::move(steps),
                                    [this](const CommandResult& result) { report(result); }, now);
}

void ConsoleImpl::report(const CommandResult& result) const {
    std::string text = result.command.label + ": " + to_string(result.outcome);
    if (result.attempts > 1) {
        text += " (" + std::to_string(result.attempts) + " attempts)";
    }
    log_(text);
}

std::shared_ptr<Console> make_console(const Telemetry& telemetry, CommandClient& command_client,
                                      MissionClient& mission_client, VehicleRegistry& vehicles,
                                      Console::Log log, Console::Now now) {
    return std::make_shared<ConsoleImpl>(telemetry, command_client, mission_client, vehicles,
                                         std::move(log), std::move(now));
}

}  // namespace gcs
