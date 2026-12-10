// Headless end-to-end test against a live vehicle (ArduPilot SITL in CI). What it checks is in
// gcs::FlightTest (src/flight_test.cpp); this file only connects it to TCP and the terminal.
// Exit code 0 = pass.
//
//   flight_test [host] [port] [timeout_s]      default: sitl 5760 300

#include "gcs/flight_test.hpp"
#include "gcs/tcp_transport.hpp"

#include <chrono>
#include <cstdio>
#include <string>
#include <thread>

namespace {

using Clock = gcs::FlightTest::Clock;

double seconds_since(Clock::time_point start) {
    return std::chrono::duration<double>(Clock::now() - start).count();
}

void print_line(double elapsed_s, const std::string& text) {
    std::printf("[%6.1f s] %s\n", elapsed_s, text.c_str());
    std::fflush(stdout);
}

void print_summary(const gcs::FlightTest::Summary& summary, std::uint32_t parse_errors, double elapsed_s,
                   bool passed) {
    std::printf("\n--------------------------------------------------\n");
    std::printf(" items reached : %d of %zu\n", summary.items_reached, summary.items_total);
    std::printf(" max %-10s: %.1f m\n", summary.height_word.c_str(), summary.max_height_m);
    std::printf(" arm attempts  : %d\n", summary.arm_attempts);
    std::printf(" parse errors  : %u\n", parse_errors);
    std::printf(" elapsed       : %.1f s\n", elapsed_s);
    if (passed) {
        std::printf(" RESULT        : PASS\n");
    } else {
        std::printf(" RESULT        : FAIL - %s\n", summary.failure.c_str());
    }
}

}  // namespace

int main(int argc, char** argv) {
    const std::string host = argc > 1 ? argv[1] : "sitl";
    const auto port = static_cast<std::uint16_t>(argc > 2 ? std::stoi(argv[2]) : 5760);
    const auto timeout = std::chrono::seconds(argc > 3 ? std::stoi(argv[3]) : 300);

    const auto start = Clock::now();
    const auto log = [start](const std::string& text) { print_line(seconds_since(start), text); };
    const auto tcp = gcs::make_tcp_connection(host, port);
    const auto session = gcs::make_vehicle_session(*tcp, gcs::flight_test_streams());
    const auto vehicles = gcs::make_vehicle_registry();
    const auto test = gcs::make_flight_test(*session, host + ":" + std::to_string(port), timeout,
                                            *vehicles, log);

    auto result = gcs::FlightTest::Result::Running;
    while (result == gcs::FlightTest::Result::Running) {
        result = test->step();
        if (test->retry_later()) {
            std::this_thread::sleep_for(std::chrono::seconds(1));
        }
    }

    const bool passed = result == gcs::FlightTest::Result::Passed;
    print_summary(test->summary(), session->parse_errors(), seconds_since(start), passed);
    return passed ? 0 : 1;
}
