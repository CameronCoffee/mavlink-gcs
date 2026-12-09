#include "gcs/console.hpp"

#include "gcs/plans.hpp"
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

std::string battery_text(const VehicleState& s) {
    if (!s.battery_v) {
        return "?";
    }
    char text[32];
    if (s.battery_pct) {
        std::snprintf(text, sizeof text, "%.2f V %d%%", *s.battery_v, *s.battery_pct);
    } else {
        std::snprintf(text, sizeof text, "%.2f V", *s.battery_v);
    }
    return text;
}

std::string gps_text(const VehicleState& s) {
    std::string text = gps_fix_name(s.gps_fix_type);
    if (s.satellites) {
        text += " " + std::to_string(*s.satellites) + " sats";
    }
    return text;
}

}  // namespace

std::string status_line(const VehicleState& s, const Vehicle& vehicle) {
    const std::string mode = vehicle.mode_name(s.custom_mode);
    const std::string battery = battery_text(s);
    const std::string gps = gps_text(s);
    char line[320];
    std::snprintf(line, sizeof line,
                  "sys %u  %-9s %-8s pos %.6f,%.6f  %s %5.1f m  hdg %3d  gs %4.1f m/s  "
                  "climb %+4.1f  att r%+5.1f p%+5.1f  batt %s  gps %s",
                  s.system_id, mode.c_str(), s.armed ? "ARMED" : "disarmed", s.lat_deg, s.lon_deg,
                  vehicle.height_label(), vehicle.height(s.rel_alt_m), s.heading_deg,
                  s.groundspeed_mps, s.climb_mps, s.roll_deg, s.pitch_deg, battery.c_str(), gps.c_str());
    std::string text = line;
    if (s.custom_mode == ardupilot_mode::kAuto && s.mission_current) {
        text += "  wp " + std::to_string(*s.mission_current) +
                (s.mission_total ? "/" + std::to_string(*s.mission_total - 1) : "");
    }
    return text;
}

Console::Console(const Telemetry& telemetry, CommandClient& command_client,
                 MissionClient& mission_client, VehicleFactoryGenerator& vehicles, Log log, Now now)
    : telemetry_(telemetry), command_client_(command_client), mission_client_(mission_client),
      vehicles_(vehicles),
      log_(std::move(log)), now_(std::move(now)) {}

const char* Console::help() { return kHelp; }

std::string Console::status() const {
    const auto& s = telemetry_.state();
    return status_line(s, *vehicles_.factory_for(s.mav_type)->make());
}

void Console::execute(const std::string& line) {
    std::istringstream in(line);
    std::string verb;
    in >> verb;
    if (verb.empty()) {
        return;
    }
    const auto& s = telemetry_.state();
    if (verb == "help") {
        log_(kHelp);
    } else if (verb == "status") {
        log_(telemetry_.link_ok(now_()) ? status() : "no vehicle link");
    } else if (verb == "watch") {
        std::string arg;
        in >> arg;
        watch_ = arg != "off";
        log_(std::string("watch ") + (watch_ ? "on" : "off"));
    } else if (verb == "arm") {
        submit({cmd::arm()});
    } else if (verb == "disarm") {
        submit({cmd::disarm()});
    } else if (verb == "mode") {
        std::string name;
        in >> name;
        const auto vehicle = vehicles_.factory_for(s.mav_type)->make();
        if (const auto mode = vehicle->mode_from_name(name)) {
            submit({vehicle->set_mode(*mode)});
        } else {
            log_("unknown mode '" + name + "'");
        }
    } else if (verb == "takeoff" || verb == "land" || verb == "rtl" || verb == "surface") {
        auto plan = vehicles_.factory_for(s.mav_type)->make()->command(verb, in, s);
        if (plan.refusal.empty()) {
            submit(std::move(plan.steps));
        } else {
            log_(plan.refusal);
        }
    } else if (verb == "mission") {
        mission(in);
    } else if (verb == "quit" || verb == "exit") {
        quit_ = true;
    } else {
        log_("unknown command '" + verb + "' (type help)");
    }
}

void Console::mission(std::istream& args) {
    std::string sub;
    args >> sub;
    const auto target = telemetry_.target_system();
    if (!target || !telemetry_.link_ok(now_())) {
        log_("no vehicle link");
        return;
    }
    if (mission_client_.busy()) {
        log_("a mission transfer is already in progress");
        return;
    }
    if (sub == "square") {
        const SquareSpec spec =
            vehicles_.factory_for(telemetry_.state().mav_type)->make()->square_spec();
        float side = spec.side_m;
        float height = spec.height_m;
        args >> side >> height;
        if (side < 5.0F || side > 500.0F || height < spec.min_height_m ||
            height > spec.max_height_m) {
            log_("side must be 5-500 m and " + std::string(spec.height_word) + " " +
                 std::to_string(static_cast<int>(spec.min_height_m)) + "-" +
                 std::to_string(static_cast<int>(spec.max_height_m)) + " m");
            return;
        }
        if (telemetry_.state().gps_fix_type < GPS_FIX_TYPE_3D_FIX) {
            log_("no 3D GPS fix: can't place a mission around the vehicle");
            return;
        }
        upload_square(*target, side, height);
    } else if (sub == "show") {
        show_mission(*target);
    } else if (sub == "fly") {
        submit(plan::fly_mission(telemetry_.state()));
    } else {
        log_("mission square [side] [alt] | mission show | mission fly");
    }
}

void Console::upload_square(std::uint8_t target, float side_m, float height_m) {
    const auto& s = telemetry_.state();
    const auto vehicle = vehicles_.factory_for(s.mav_type)->make();
    auto items = vehicle->square(s.lat_deg, s.lon_deg, side_m, height_m);
    log_("uploading square mission: " + std::to_string(items.size()) + " items, " +
         std::to_string(static_cast<int>(side_m)) + " m side, " +
         std::to_string(static_cast<int>(height_m)) + " m " + vehicle->square_spec().height_word);
    mission_client_.upload(target, MAV_COMP_ID_AUTOPILOT1, items,
        [this, target, items](const MissionResult& r) {
            log_("mission upload: " + to_string(r));
            if (r.outcome != MissionOutcome::Success) {
                return;
            }
            // Read it back and check the vehicle stored what we sent.
            mission_client_.download(target, MAV_COMP_ID_AUTOPILOT1,
                [this, items](const MissionResult& d, const std::vector<MissionItem>& back) {
                    if (d.outcome != MissionOutcome::Success) {
                        log_("mission verify: read-back " + to_string(d));
                    } else if (const auto diff = mission::compare(items, back)) {
                        log_("mission verify: MISMATCH - " + *diff);
                    } else {
                        log_("mission verify: read back " + std::to_string(back.size()) +
                             " items, all match");
                    }
                },
                now_());
        },
        now_());
}

void Console::show_mission(std::uint8_t target) {
    mission_client_.download(target, MAV_COMP_ID_AUTOPILOT1,
        [this](const MissionResult& r, const std::vector<MissionItem>& items) {
            log_("mission download: " + to_string(r));
            for (std::size_t i = 0; i < items.size(); ++i) {
                log_("  " + std::to_string(i) + (i == 0 ? " (home) " : "        ") +
                     mission::describe(items[i]));
            }
        },
        now_());
}

// Sends steps that depend on each other as one sequence: CommandClient cancels the rest if a
// step fails (no arming after a failed mode change). Nothing is queued without a live link.
void Console::submit(std::vector<Command> steps) {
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
                                    [this](const CommandResult& r) { report(r); }, now);
}

void Console::report(const CommandResult& result) const {
    std::string text = result.command.label + ": " + to_string(result.outcome);
    if (result.attempts > 1) {
        text += " (" + std::to_string(result.attempts) + " attempts)";
    }
    log_(text);
}

}  // namespace gcs
