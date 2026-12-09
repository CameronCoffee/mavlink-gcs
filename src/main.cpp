// Console ground control station: connects to a MAVLink vehicle over TCP, keeps a GCS
// heartbeat going, shows live telemetry and sends commands typed at the prompt.
//
//   gcs [host] [port]        default: sitl 5760
//
// Commands: help, status, watch on|off, arm, disarm, mode <name>, takeoff [m], land, rtl,
//           surface, mission square [side] [alt or depth], mission show, mission fly, quit
//
// This file is the I/O shell: socket, keyboard thread and event loop. What each command does
// is in gcs::Console (src/console.cpp), which is unit tested.

#include "gcs/command.hpp"
#include "gcs/console.hpp"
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
#include <string>
#include <thread>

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
    gcs::Console console(telemetry, command_client, mission_client,
                         [](const std::string& text) { log(text); });
    ConsoleInput input;
    std::optional<int> last_mission_current;
    std::optional<int> last_mission_reached;

    bool streams_requested = false;
    bool warned_silent = false;
    bool link_was_ok = false;
    std::string last_text;
    auto connected_at = Clock::now();
    auto next_heartbeat = Clock::now();
    auto next_status = Clock::now() + 1s;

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
        if (state.custom_mode == gcs::copter_mode::kAuto && state.mission_current != last_mission_current) {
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
            console.execute(line);
            if (console.quit_requested()) {
                g_stop = true;
            }
        }

        if (Clock::now() >= next_status) {
            next_status += 1s;
            if (link_ok && console.watch()) {
                log(gcs::status_line(state));
            }
        }
    }

    log("stopped (parse errors: " + std::to_string(link.parse_errors()) + ")");
    return 0;
}
