// Headless end-to-end test against a live vehicle (ArduPilot SITL in CI).
//
// Connects, uploads a square mission, reads it back and verifies it, arms (retrying until the
// vehicle's pre-arm checks pass), flies it in AUTO, and checks that every mission item is reached
// and the vehicle lands and disarms. Exit code 0 = pass.
//
// With a submarine (ArduSub) the square is driven underwater: it must reach depth, surface at the
// end, and is then disarmed by this test (ArduSub stays armed after surfacing).
//
//   flight_test [host] [port] [timeout_s]      default: sitl 5760 300

#include "gcs/command.hpp"
#include "gcs/mavlink_link.hpp"
#include "gcs/mission.hpp"
#include "gcs/plans.hpp"
#include "gcs/tcp_transport.hpp"
#include "gcs/telemetry.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <vector>

namespace {

using Clock = gcs::Telemetry::Clock;
using namespace std::chrono_literals;

constexpr float kSideM = 40.0F;
constexpr float kAltM = 15.0F;
constexpr float kDiveSideM = 20.0F;
constexpr float kDepthM = 5.0F;
constexpr float kDepthToleranceM = 1.0F;
constexpr auto kArmRetryInterval = 3s;
constexpr auto kArmDeadline = 150s;  // fresh SITL: the EKF needs ~40 s before arming is allowed

const Clock::time_point g_start = Clock::now();

void log(const std::string& text) {
    const double t = std::chrono::duration<double>(Clock::now() - g_start).count();
    std::printf("[%6.1f s] %s\n", t, text.c_str());
    std::fflush(stdout);
}

enum class Stage { Connecting, WaitingForGps, Uploading, Arming, Starting, Flying, Passed, Failed };

}  // namespace

int main(int argc, char** argv) {
    const std::string host = argc > 1 ? argv[1] : "sitl";
    const auto port = static_cast<std::uint16_t>(argc > 2 ? std::stoi(argv[2]) : 5760);
    const auto timeout = std::chrono::seconds(argc > 3 ? std::stoi(argv[3]) : 300);

    gcs::TcpTransport tcp(host, port);
    gcs::MavlinkLink link(tcp);
    gcs::Telemetry telemetry;
    gcs::CommandClient command_client([&link](const mavlink_command_long_t& c) { return link.send_command(c); });
    gcs::MissionClient mission_client(link.system_id(), link.component_id(), link.channel(),
                                [&link](const mavlink_message_t& m) { return link.send(m); });

    Stage stage = Stage::Connecting;
    std::string failure;
    std::vector<gcs::MissionItem> mission;
    std::set<int> reached;
    std::optional<Clock::time_point> disarmed_at;
    float max_alt = 0.0F;
    float max_depth = 0.0F;
    bool submarine = false;
    bool disarm_sent = false;
    bool streams_requested = false;
    bool arm_in_flight = false;
    int arm_attempts = 0;
    Clock::time_point arming_since{};
    Clock::time_point next_arm_attempt{};
    auto next_heartbeat = Clock::now();
    std::string last_text;

    const auto fail = [&](const std::string& why) {
        if (stage != Stage::Failed && stage != Stage::Passed) {
            failure = why;
            stage = Stage::Failed;
        }
    };

    while (stage != Stage::Passed && stage != Stage::Failed) {
        const auto now = Clock::now();
        if (now - g_start > timeout) {
            fail("timed out after " + std::to_string(timeout.count()) + " s");
            break;
        }

        if (!tcp.connected()) {
            if (!tcp.connect()) {
                std::this_thread::sleep_for(1s);
                continue;
            }
            log("TCP connected to " + host + ":" + std::to_string(port));
            link.reset_parser();  // drop any half message from a previous connection
        }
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
            fail("TCP connection lost");
            break;
        }
        command_client.tick(Clock::now());
        mission_client.tick(Clock::now());

        const auto& s = telemetry.state();
        const bool link_ok = telemetry.link_ok(Clock::now());
        const auto target = telemetry.target_system();
        if (s.last_status_text != last_text) {
            last_text = s.last_status_text;
            log("vehicle: " + last_text);
        }
        if (s.mission_last_reached && reached.insert(*s.mission_last_reached).second) {
            log("reached mission item " + std::to_string(*s.mission_last_reached));
        }
        max_alt = std::max(max_alt, s.rel_alt_m);
        max_depth = std::max(max_depth, -s.rel_alt_m);

        if (link_ok && target && !streams_requested) {
            const std::uint8_t comp = MAV_COMP_ID_AUTOPILOT1;
            link.request_message_interval(*target, comp, MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 4);
            link.request_message_interval(*target, comp, MAVLINK_MSG_ID_GPS_RAW_INT, 1);
            link.request_message_interval(*target, comp, MAVLINK_MSG_ID_MISSION_CURRENT, 1);
            streams_requested = true;
        }

        switch (stage) {
        case Stage::Connecting:
            if (link_ok && target) {
                log("vehicle " + std::to_string(*target) + " found");
                stage = Stage::WaitingForGps;
            }
            break;

        case Stage::WaitingForGps:
            if (s.gps_fix_type >= GPS_FIX_TYPE_3D_FIX) {
                submarine = gcs::is_submarine(s.mav_type);
                mission = submarine
                              ? gcs::mission::dive_square(s.lat_deg, s.lon_deg, kDiveSideM, kDepthM)
                              : gcs::mission::square(s.lat_deg, s.lon_deg, kSideM, kAltM);
                log("3D fix; uploading " + std::to_string(mission.size()) + "-item " +
                    (submarine ? "dive square mission (submarine)" : "square mission"));
                stage = Stage::Uploading;
                mission_client.upload(*target, MAV_COMP_ID_AUTOPILOT1, mission,
                    [&, sys = *target](const gcs::MissionResult& r) {
                        if (r.outcome != gcs::MissionOutcome::Success) {
                            fail("upload " + gcs::to_string(r));
                            return;
                        }
                        log("upload: " + gcs::to_string(r));
                        mission_client.download(sys, MAV_COMP_ID_AUTOPILOT1,
                            [&](const gcs::MissionResult& d, const std::vector<gcs::MissionItem>& back) {
                                if (d.outcome != gcs::MissionOutcome::Success) {
                                    fail("read-back " + gcs::to_string(d));
                                } else if (const auto diff = gcs::mission::compare(mission, back)) {
                                    fail("read-back mismatch: " + *diff);
                                } else {
                                    log("read-back verified: " + std::to_string(back.size()) + " items match");
                                    stage = Stage::Arming;
                                    arming_since = Clock::now();
                                    next_arm_attempt = Clock::now();
                                }
                            },
                            Clock::now());
                    },
                    Clock::now());
            }
            break;

        case Stage::Uploading:
            break;  // callbacks move us on

        case Stage::Arming:
            if (s.armed) {
                log("armed; switching to AUTO and starting the mission");
                stage = Stage::Starting;
                const auto on_start_step = [&](const gcs::CommandResult& r) {
                    if (r.outcome != gcs::CommandOutcome::Accepted) {
                        fail(r.command.label + " " + gcs::to_string(r.outcome));
                    } else if (r.command.id == MAV_CMD_MISSION_START) {
                        log("mission started");
                        stage = Stage::Flying;
                    }
                };
                // One sequence (armed, so AUTO then MISSION_START): if AUTO is refused,
                // MISSION_START is never sent.
                command_client.submit_sequence(*target, MAV_COMP_ID_AUTOPILOT1,
                                               gcs::plan::fly_mission(s), on_start_step, Clock::now());
            } else if (Clock::now() - arming_since > kArmDeadline) {
                fail("could not arm within " + std::to_string(kArmDeadline.count()) + " s (last: " +
                     last_text + ")");
            } else if (!arm_in_flight && Clock::now() >= next_arm_attempt) {
                // Pre-arm checks fail until the EKF has converged: keep trying.
                arm_in_flight = true;
                ++arm_attempts;
                // One sequence (GUIDED if needed, then arm): if GUIDED is refused, arm is
                // cancelled (reported Cancelled) and the attempt ends either way.
                command_client.submit_sequence(*target, MAV_COMP_ID_AUTOPILOT1, gcs::plan::arm(s),
                    [&](const gcs::CommandResult& r) {
                        if (r.command.id != MAV_CMD_COMPONENT_ARM_DISARM) {
                            return;  // the mode step: its failure cancels arm, which ends the attempt
                        }
                        arm_in_flight = false;
                        next_arm_attempt = Clock::now() + kArmRetryInterval;
                        if (r.outcome != gcs::CommandOutcome::Accepted && arm_attempts % 5 == 1) {
                            log("arm attempt " + std::to_string(arm_attempts) + ": " +
                                gcs::to_string(r.outcome) + " (waiting for pre-arm checks)");
                        }
                    },
                    Clock::now());
            }
            break;

        case Stage::Starting:
            break;  // callbacks move us on

        case Stage::Flying: {
            if (!link_ok) {
                fail("lost the vehicle link in flight");
                break;
            }
            const int last_item = static_cast<int>(mission.size()) - 1;
            bool all = true;
            for (int i = 1; i <= last_item; ++i) {
                all = all && reached.contains(i);
            }
            if (s.armed) {
                disarmed_at.reset();
            } else if (!disarmed_at) {
                disarmed_at = Clock::now();  // the final MISSION_ITEM_REACHED can arrive just after disarm
            }
            // A copter disarms itself after landing; a submarine is disarmed from here once it
            // has finished the mission and is back at the surface.
            if (submarine && all && s.armed && !disarm_sent && s.rel_alt_m > -kDepthToleranceM) {
                disarm_sent = true;
                log("surfaced; disarming");
                command_client.submit(*target, MAV_COMP_ID_AUTOPILOT1, gcs::cmd::disarm(),
                    [&](const gcs::CommandResult& r) {
                        if (r.outcome != gcs::CommandOutcome::Accepted) {
                            fail("disarm " + gcs::to_string(r.outcome));
                        }
                    },
                    Clock::now());
            }
            if (disarmed_at && (all || Clock::now() - *disarmed_at > 3s)) {
                if (!all) {
                    fail("disarmed before reaching every mission item");
                } else if (submarine && max_depth < kDepthM - kDepthToleranceM) {
                    fail("never reached mission depth (max " + std::to_string(max_depth) + " m)");
                } else if (!submarine && max_alt < kAltM * 0.9F) {
                    fail("never reached mission altitude (max " + std::to_string(max_alt) + " m)");
                } else {
                    stage = Stage::Passed;
                }
            }
            break;
        }

        case Stage::Passed:
        case Stage::Failed:
            break;
        }
    }

    const double elapsed = std::chrono::duration<double>(Clock::now() - g_start).count();
    std::printf("\n--------------------------------------------------\n");
    const auto items_reached = std::count_if(reached.begin(), reached.end(), [](int i) { return i >= 1; });
    std::printf(" items reached : %td of %zu\n", items_reached, mission.empty() ? 0 : mission.size() - 1);
    if (submarine) {
        std::printf(" max depth     : %.1f m\n", max_depth);
    } else {
        std::printf(" max altitude  : %.1f m\n", max_alt);
    }
    std::printf(" arm attempts  : %d\n", arm_attempts);
    std::printf(" parse errors  : %u\n", link.parse_errors());
    std::printf(" elapsed       : %.1f s\n", elapsed);
    if (stage == Stage::Passed) {
        std::printf(" RESULT        : PASS\n");
        return 0;
    }
    std::printf(" RESULT        : FAIL - %s\n", failure.c_str());
    return 1;
}
