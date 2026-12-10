// Console ground control station: connects to a MAVLink vehicle over TCP, keeps a GCS
// heartbeat going, shows live telemetry and sends commands typed at the prompt.
//
//   gcs [host] [port]        default: sitl 5760
//
// Commands: help, status, watch on|off, arm, disarm, mode <name>, takeoff [m], land, rtl,
//           surface, mission square [side] [alt or depth], mission show, mission fly, quit
//
// This file is the I/O shell: socket, keyboard thread and terminal output. The event loop is
// gcs::GroundStation (src/ground_station.cpp) and each command is in gcs::Console
// (src/console.cpp), both unit tested.

#include "gcs/ground_station.hpp"
#include "gcs/tcp_transport.hpp"

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <ctime>
#include <deque>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>

namespace {

using namespace std::chrono_literals;

std::atomic<bool> g_stop{false};

void on_signal(int /*signal*/) { g_stop = true; }

void print_line(const std::string& text) {
    const std::time_t current_time = std::time(nullptr);
    char stamp[16];
    std::strftime(stamp, sizeof stamp, "%H:%M:%S", std::localtime(&current_time));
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

    const auto tcp = gcs::make_tcp_connection(host, port);
    const auto session = gcs::make_vehicle_session(*tcp, gcs::ground_station_streams());
    const auto vehicles = gcs::make_vehicle_registry();
    const auto station = gcs::make_ground_station(*session, host + ":" + std::to_string(port),
                                                  *vehicles, print_line);
    ConsoleInput input;

    print_line("type 'help' for commands");

    while (!g_stop && !station->quit_requested()) {
        if (!station->step()) {
            std::this_thread::sleep_for(2s);
            continue;
        }
        std::string line;
        while (!station->quit_requested() && input.next(line)) {
            station->execute(line);
        }
    }

    print_line("stopped (parse errors: " + std::to_string(session->parse_errors()) + ")");
    return 0;
}
