// Console ground control station: connects to a MAVLink vehicle over TCP, keeps a GCS
// heartbeat going, shows live telemetry and sends commands typed at the prompt.
//
//   gcs [host] [port]        default: sitl 5760
//
// Commands: help, status, watch on|off, arm, disarm, mode <name>, takeoff [m], land, rtl,
//           mission square [side] [alt], mission show, mission fly, quit

#include "gcs/commands.hpp"
#include "gcs/mavlink_link.hpp"
#include "gcs/mission.hpp"
#include "gcs/tcp_transport.hpp"
#include "gcs/telemetry.hpp"

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <ctime>
#include <deque>
#include <iostream>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace {

using Clock = gcs::Telemetry::Clock;
using namespace std::chrono_literals;

std::atomic<bool> g_stop{false};

void on_signal(int /*signal*/) { g_stop = true; }

void log(const std::string& text) {
    const std::time_t t = std::time(nullptr);
    char stamp[16];
    std::strftime(stamp, sizeof stamp, "%H:%M:%S", std::localtime(&t));
    std::printf("[%s] %s\n", stamp, text.c_str());
    std::fflush(stdout);
}

std::string battery_text(const gcs::VehicleState& s) {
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

std::string gps_text(const gcs::VehicleState& s) {
    std::string text = gcs::gps_fix_name(s.gps_fix_type);
    if (s.satellites) {
        text += " " + std::to_string(*s.satellites) + " sats";
    }
    return text;
}

std::string status_line(const gcs::VehicleState& s) {
    const std::string mode = gcs::copter_mode_name(s.custom_mode);
    const std::string battery = battery_text(s);
    const std::string gps = gps_text(s);
    char line[320];
    std::snprintf(line, sizeof line,
                  "sys %u  %-9s %-8s pos %.6f,%.6f  alt %5.1f m  hdg %3d  gs %4.1f m/s  "
                  "climb %+4.1f  att r%+5.1f p%+5.1f  batt %s  gps %s",
                  s.system_id, mode.c_str(), s.armed ? "ARMED" : "disarmed", s.lat_deg, s.lon_deg,
                  s.rel_alt_m, s.heading_deg, s.groundspeed_mps, s.climb_mps, s.roll_deg,
                  s.pitch_deg, battery.c_str(), gps.c_str());
    std::string text = line;
    constexpr std::uint32_t kAuto = 3;
    if (s.custom_mode == kAuto && s.mission_current) {
        text += "  wp " + std::to_string(*s.mission_current) +
                (s.mission_total ? "/" + std::to_string(*s.mission_total - 1) : "");
    }
    return text;
}

// Reads lines from stdin on its own thread so typing never blocks the MAVLink loop.
class ConsoleInput {
public:
    ConsoleInput() {
        std::thread([this] {
            std::string line;
            while (std::getline(std::cin, line)) {
                std::lock_guard lock(mutex_);
                lines_.push_back(line);
            }
            // EOF (e.g. no terminal attached): keep running, just stop reading.
        }).detach();  // getline can't be interrupted portably; the thread ends with the process
    }

    bool next(std::string& line) {
        std::lock_guard lock(mutex_);
        if (lines_.empty()) {
            return false;
        }
        line = std::move(lines_.front());
        lines_.pop_front();
        return true;
    }

private:
    std::mutex mutex_;
    std::deque<std::string> lines_;
};

const char* kHelp =
    "commands:\n"
    "  status            print vehicle status now\n"
    "  watch on|off      print status every second (default on)\n"
    "  arm | disarm      arm or disarm the motors\n"
    "  mode <name>       set flight mode (guided, loiter, alt_hold, land, rtl, ...)\n"
    "  takeoff [m]       GUIDED + arm if needed, then take off (default 10 m)\n"
    "  land | rtl        land here / return to launch\n"
    "  mission square [side m] [alt m]\n"
    "                    upload a square around the vehicle (default 40 m, 15 m), then read it\n"
    "                    back and verify it\n"
    "  mission show      download and list the vehicle's mission\n"
    "  mission fly       GUIDED + arm if needed, then AUTO and start the mission\n"
    "  quit";

}  // namespace

int main(int argc, char** argv) {
    const std::string host = argc > 1 ? argv[1] : "sitl";
    const auto port = static_cast<std::uint16_t>(argc > 2 ? std::stoi(argv[2]) : 5760);

    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);

    gcs::TcpTransport tcp(host, port);
    gcs::MavlinkLink link(tcp);
    gcs::Telemetry telemetry;
    gcs::CommandClient command_client([&link](const mavlink_command_long_t& c) { return link.send_command(c); });
    gcs::MissionClient mission_client(link.system_id(), link.component_id(), link.channel(),
                                [&link](const mavlink_message_t& m) { return link.send(m); });
    ConsoleInput input;
    std::optional<int> last_mission_current;
    std::optional<int> last_mission_reached;

    bool streams_requested = false;
    bool warned_silent = false;
    bool watch = true;
    bool link_was_ok = false;
    std::string last_text;
    auto connected_at = Clock::now();
    auto next_heartbeat = Clock::now();
    auto next_status = Clock::now() + 1s;

    // Logs each command's result.
    const auto report = [](const gcs::CommandResult& r) {
        std::string text = r.command.label + ": " + gcs::to_string(r.outcome);
        if (r.attempts > 1) {
            text += " (" + std::to_string(r.attempts) + " attempts)";
        }
        log(text);
    };

    // Sends steps that depend on each other as one sequence: CommandClient cancels the rest
    // if a step fails (no arming after a failed mode change).
    const auto submit = [&](std::vector<gcs::Command> steps) {
        // labels are for logging
        std::string labels;
        for (const auto& step : steps) {
            labels += (labels.empty() ? "" : " -> ") + step.label;
        }
        const auto target = telemetry.target_system();
        if (!target || !telemetry.link_ok(Clock::now())) {
            log("no vehicle link: " + labels + " not sent");
            return;
        }
        log("sending " + labels);
        command_client.submit_sequence(*target, MAV_COMP_ID_AUTOPILOT1, std::move(steps), report, Clock::now());
    };

    const auto execute = [&](const std::string& line) {
        std::istringstream in(line);
        std::string verb;
        in >> verb;
        const auto& s = telemetry.state();
        if (verb.empty()) {
            return;
        }
        if (verb == "help") {
            std::puts(kHelp);
        } else if (verb == "status") {
            log(telemetry.link_ok(Clock::now()) ? status_line(s) : "no vehicle link");
        } else if (verb == "watch") {
            std::string arg;
            in >> arg;
            watch = arg != "off";
            log(std::string("watch ") + (watch ? "on" : "off"));
        } else if (verb == "arm") {
            submit({gcs::cmd::arm()});
        } else if (verb == "disarm") {
            submit({gcs::cmd::disarm()});
        } else if (verb == "mode") {
            std::string name;
            in >> name;
            if (const auto mode = gcs::copter_mode_from_name(name)) {
                submit({gcs::cmd::set_mode(*mode)});
            } else {
                log("unknown mode '" + name + "'");
            }
        } else if (verb == "takeoff") {
            float altitude = 10.0F;
            in >> altitude;
            if (altitude < 1.0F || altitude > 100.0F) {
                log("takeoff altitude must be 1-100 m");
                return;
            }
            constexpr std::uint32_t kGuided = 4;
            std::vector<gcs::Command> steps;
            if (s.custom_mode != kGuided) {
                steps.push_back(gcs::cmd::set_mode(kGuided));
            }
            if (!s.armed) {
                steps.push_back(gcs::cmd::arm());
            }
            steps.push_back(gcs::cmd::takeoff(altitude));
            submit(std::move(steps));
        } else if (verb == "mission") {
            std::string sub;
            in >> sub;
            const auto target = telemetry.target_system();
            if (!target || !telemetry.link_ok(Clock::now())) {
                log("no vehicle link");
                return;
            }
            if (mission_client.busy()) {
                log("a mission transfer is already in progress");
                return;
            }
            if (sub == "square") {
                float side = 40.0F;
                float altitude = 15.0F;
                in >> side >> altitude;
                if (side < 5.0F || side > 500.0F || altitude < 5.0F || altitude > 100.0F) {
                    log("side must be 5-500 m and altitude 5-100 m");
                    return;
                }
                if (s.gps_fix_type < GPS_FIX_TYPE_3D_FIX) {
                    log("no 3D GPS fix: can't place a mission around the vehicle");
                    return;
                }
                auto items = gcs::mission::square(s.lat_deg, s.lon_deg, side, altitude);
                log("uploading square mission: " + std::to_string(items.size()) + " items, " +
                    std::to_string(static_cast<int>(side)) + " m side, " +
                    std::to_string(static_cast<int>(altitude)) + " m altitude");
                const std::uint8_t sys = *target;
                mission_client.upload(sys, MAV_COMP_ID_AUTOPILOT1, items,
                    [&mission_client, sys, items](const gcs::MissionResult& r) {
                        log("mission upload: " + gcs::to_string(r));
                        if (r.outcome != gcs::MissionOutcome::Success) {
                            return;
                        }
                        // Read it back and check the vehicle stored what we sent.
                        mission_client.download(sys, MAV_COMP_ID_AUTOPILOT1,
                            [items](const gcs::MissionResult& d, const std::vector<gcs::MissionItem>& back) {
                                if (d.outcome != gcs::MissionOutcome::Success) {
                                    log("mission verify: read-back " + gcs::to_string(d));
                                } else if (const auto diff = gcs::mission::compare(items, back)) {
                                    log("mission verify: MISMATCH - " + *diff);
                                } else {
                                    log("mission verify: read back " + std::to_string(back.size()) +
                                        " items, all match");
                                }
                            },
                            Clock::now());
                    },
                    Clock::now());
            } else if (sub == "show") {
                mission_client.download(*target, MAV_COMP_ID_AUTOPILOT1,
                    [](const gcs::MissionResult& r, const std::vector<gcs::MissionItem>& items) {
                        log("mission download: " + gcs::to_string(r));
                        for (std::size_t i = 0; i < items.size(); ++i) {
                            log("  " + std::to_string(i) + (i == 0 ? " (home) " : "        ") +
                                gcs::mission::describe(items[i]));
                        }
                    },
                    Clock::now());
            } else if (sub == "fly") {
                constexpr std::uint32_t kGuided = 4;
                constexpr std::uint32_t kAuto = 3;
                std::vector<gcs::Command> steps;
                if (!s.armed && s.custom_mode != kGuided) {
                    steps.push_back(gcs::cmd::set_mode(kGuided));  // arm in GUIDED: ArduCopter won't arm in AUTO
                }
                if (!s.armed) {
                    steps.push_back(gcs::cmd::arm());
                }
                steps.push_back(gcs::cmd::set_mode(kAuto));
                steps.push_back(gcs::cmd::mission_start());
                submit(std::move(steps));
            } else {
                log("mission square [side] [alt] | mission show | mission fly");
            }
        } else if (verb == "land") {
            submit({gcs::cmd::set_mode(9)});
        } else if (verb == "rtl") {
            submit({gcs::cmd::set_mode(6)});
        } else if (verb == "quit" || verb == "exit") {
            g_stop = true;
        } else {
            log("unknown command '" + verb + "' (type help)");
        }
    };

    log("type 'help' for commands");

    while (!g_stop) {
        if (!tcp.connected()) {
            log("connecting to " + host + ":" + std::to_string(port) + " ...");
            if (!tcp.connect()) {
                log("connect failed, retrying in 2 s");
                std::this_thread::sleep_for(2s);
                continue;
            }
            log("TCP connected");
            link.reset_parser();  // drop any half message from a previous connection
            streams_requested = false;
            connected_at = Clock::now();
            warned_silent = false;
        }

        // Connected but never heard the vehicle: usually another client holds this port
        // (ArduPilot SITL serves one client per TCP port).
        if (!telemetry.target_system() && !warned_silent && Clock::now() - connected_at > 5s) {
            log("connected but no vehicle heartbeat after 5 s - is another client using this port?");
            warned_silent = true;
        }

        const auto now = Clock::now();
        if (now >= next_heartbeat) {
            link.send_heartbeat();
            next_heartbeat = now + 1s;
        }

        if (!link.poll(50, [&](const mavlink_message_t& msg) {
                const auto t = Clock::now();
                telemetry.handle(msg, t);
                command_client.handle(msg, t);
                mission_client.handle(msg, t);
            })) {
            log("TCP connection lost");
            continue;
        }
        command_client.tick(Clock::now());
        mission_client.tick(Clock::now());

        const bool link_ok = telemetry.link_ok(Clock::now());
        if (link_ok != link_was_ok) {
            log(link_ok ? "LINK OK (vehicle heartbeat)" : "LINK LOST (no vehicle heartbeat for 3 s)");
            link_was_ok = link_ok;
            if (!link_ok) {
                streams_requested = false;  // re-request when the vehicle comes back
            }
        }

        // While the vehicle is talking to us, make sure it streams the telemetry we display.
        if (const auto target = telemetry.target_system(); link_ok && target && !streams_requested) {
            const std::uint8_t comp = MAV_COMP_ID_AUTOPILOT1;
            link.request_message_interval(*target, comp, MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 4);
            link.request_message_interval(*target, comp, MAVLINK_MSG_ID_ATTITUDE, 4);
            link.request_message_interval(*target, comp, MAVLINK_MSG_ID_VFR_HUD, 4);
            link.request_message_interval(*target, comp, MAVLINK_MSG_ID_SYS_STATUS, 1);
            link.request_message_interval(*target, comp, MAVLINK_MSG_ID_GPS_RAW_INT, 1);
            link.request_message_interval(*target, comp, MAVLINK_MSG_ID_MISSION_CURRENT, 1);
            streams_requested = true;
            log("telemetry requested from system " + std::to_string(*target));
        }

        const auto& state = telemetry.state();
        if (state.last_status_text != last_text) {
            last_text = state.last_status_text;
            log("vehicle: " + last_text);
        }
        constexpr std::uint32_t kAutoMode = 3;
        if (state.custom_mode == kAutoMode && state.mission_current != last_mission_current) {
            last_mission_current = state.mission_current;
            if (state.mission_current) {
                log("mission: now on item " + std::to_string(*state.mission_current));
            }
        }
        if (state.mission_last_reached != last_mission_reached) {
            last_mission_reached = state.mission_last_reached;
            if (state.mission_last_reached) {
                log("mission: reached item " + std::to_string(*state.mission_last_reached));
            }
        }

        std::string line;
        while (input.next(line)) {
            execute(line);
        }

        if (Clock::now() >= next_status) {
            next_status += 1s;
            if (link_ok && watch) {
                log(status_line(state));
            }
        }
    }

    log("stopped (parse errors: " + std::to_string(link.parse_errors()) + ")");
    return 0;
}
