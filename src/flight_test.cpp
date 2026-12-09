#include "gcs/flight_test.hpp"

#include "gcs/plans.hpp"

#include <algorithm>
#include <utility>

namespace gcs {

using namespace std::chrono_literals;

namespace {

constexpr auto kArmRetryInterval = 3s;
constexpr auto kArmDeadline = 150s;  // fresh SITL: the EKF needs ~40 s before arming is allowed

}  // namespace

std::vector<StreamRequest> FlightTest::streams() {
    return {{MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 4},
            {MAVLINK_MSG_ID_GPS_RAW_INT, 1},
            {MAVLINK_MSG_ID_MISSION_CURRENT, 1}};
}

FlightTest::FlightTest(VehicleSession& session, std::string address, std::chrono::seconds timeout,
                       Log log, VehicleSession::Now now)
    : session_(session), address_(std::move(address)), timeout_(timeout), log_(std::move(log)),
      now_(std::move(now)), started_(now_()) {}

FlightTest::Result FlightTest::result() const {
    if (stage_ == Stage::Passed) {
        return Result::Passed;
    }
    return stage_ == Stage::Failed ? Result::Failed : Result::Running;
}

void FlightTest::fail(const std::string& why) {
    if (stage_ != Stage::Failed && stage_ != Stage::Passed) {
        failure_ = why;
        stage_ = Stage::Failed;
    }
}

FlightTest::Result FlightTest::step(int poll_ms) {
    retry_later_ = false;
    if (result() != Result::Running) {
        return result();
    }
    if (now_() - started_ > timeout_) {
        fail("timed out after " + std::to_string(timeout_.count()) + " s");
        return result();
    }

    const auto report = session_.step(poll_ms);
    if (report.connect_failed) {
        retry_later_ = true;
        return result();
    }
    if (report.connected) {
        log_("TCP connected to " + address_);
    }
    if (report.connection_lost) {
        fail("TCP connection lost");
        return result();
    }
    watch_vehicle();

    switch (stage_) {
    case Stage::Connecting: wait_for_vehicle(); break;
    case Stage::WaitingForGps: upload_when_gps_ready(); break;
    case Stage::Arming: arm_until_ready(); break;
    case Stage::Flying: check_progress(); break;
    case Stage::Uploading:  // callbacks move us on
    case Stage::Starting:
    case Stage::Passed:
    case Stage::Failed: break;
    }
    return result();
}

// Logs what the vehicle says and records how far it has got.
void FlightTest::watch_vehicle() {
    const auto& s = session_.telemetry().state();
    if (s.last_status_text != last_text_) {
        last_text_ = s.last_status_text;
        log_("vehicle: " + last_text_);
    }
    if (s.mission_last_reached && reached_.insert(*s.mission_last_reached).second) {
        log_("reached mission item " + std::to_string(*s.mission_last_reached));
    }
    max_alt_ = std::max(max_alt_, s.rel_alt_m);
    max_depth_ = std::max(max_depth_, -s.rel_alt_m);
}

void FlightTest::wait_for_vehicle() {
    const auto target = session_.telemetry().target_system();
    if (session_.link_ok() && target) {
        log_("vehicle " + std::to_string(*target) + " found");
        stage_ = Stage::WaitingForGps;
    }
}

void FlightTest::upload_when_gps_ready() {
    const auto& s = session_.telemetry().state();
    if (s.gps_fix_type < GPS_FIX_TYPE_3D_FIX) {
        return;
    }
    submarine_ = is_submarine(s.mav_type);
    mission_ = submarine_ ? mission::dive_square(s.lat_deg, s.lon_deg, kDiveSideM, kDepthM)
                          : mission::square(s.lat_deg, s.lon_deg, kSideM, kAltM);
    log_("3D fix; uploading " + std::to_string(mission_.size()) + "-item " +
         (submarine_ ? "dive square mission (submarine)" : "square mission"));
    stage_ = Stage::Uploading;
    session_.missions().upload(*session_.telemetry().target_system(), MAV_COMP_ID_AUTOPILOT1, mission_,
                               [this](const MissionResult& r) { verify_upload(r); }, now_());
}

// Reads the mission back and checks the vehicle stored what we sent.
void FlightTest::verify_upload(const MissionResult& uploaded) {
    if (uploaded.outcome != MissionOutcome::Success) {
        fail("upload " + to_string(uploaded));
        return;
    }
    log_("upload: " + to_string(uploaded));
    session_.missions().download(*session_.telemetry().target_system(), MAV_COMP_ID_AUTOPILOT1,
        [this](const MissionResult& d, const std::vector<MissionItem>& back) {
            if (d.outcome != MissionOutcome::Success) {
                fail("read-back " + to_string(d));
            } else if (const auto diff = mission::compare(mission_, back)) {
                fail("read-back mismatch: " + *diff);
            } else {
                log_("read-back verified: " + std::to_string(back.size()) + " items match");
                stage_ = Stage::Arming;
                arming_since_ = now_();
                next_arm_attempt_ = now_();
            }
        },
        now_());
}

void FlightTest::arm_until_ready() {
    const auto& s = session_.telemetry().state();
    if (s.armed) {
        start_mission();
        return;
    }
    if (now_() - arming_since_ > kArmDeadline) {
        fail("could not arm within " + std::to_string(kArmDeadline.count()) + " s (last: " +
             last_text_ + ")");
        return;
    }
    if (arm_in_flight_ || now_() < next_arm_attempt_) {
        return;
    }
    // Pre-arm checks fail until the EKF has converged: keep trying.
    arm_in_flight_ = true;
    ++arm_attempts_;
    // One sequence (GUIDED if needed, then arm): if GUIDED is refused, arm is cancelled
    // (reported Cancelled) and the attempt ends either way.
    session_.commands().submit_sequence(
        *session_.telemetry().target_system(), MAV_COMP_ID_AUTOPILOT1, plan::arm(s),
        [this](const CommandResult& r) {
            if (r.command.id != MAV_CMD_COMPONENT_ARM_DISARM) {
                return;  // the mode step: its failure cancels arm, which ends the attempt
            }
            arm_in_flight_ = false;
            next_arm_attempt_ = now_() + kArmRetryInterval;
            if (r.outcome != CommandOutcome::Accepted && arm_attempts_ % 5 == 1) {
                log_("arm attempt " + std::to_string(arm_attempts_) + ": " + to_string(r.outcome) +
                     " (waiting for pre-arm checks)");
            }
        },
        now_());
}

void FlightTest::start_mission() {
    log_("armed; switching to AUTO and starting the mission");
    stage_ = Stage::Starting;
    // One sequence (armed, so AUTO then MISSION_START): if AUTO is refused, MISSION_START is
    // never sent.
    session_.commands().submit_sequence(
        *session_.telemetry().target_system(), MAV_COMP_ID_AUTOPILOT1,
        plan::fly_mission(session_.telemetry().state()),
        [this](const CommandResult& r) {
            if (r.outcome != CommandOutcome::Accepted) {
                fail(r.command.label + " " + to_string(r.outcome));
            } else if (r.command.id == MAV_CMD_MISSION_START) {
                log_("mission started");
                stage_ = Stage::Flying;
            }
        },
        now_());
}

void FlightTest::check_progress() {
    if (!session_.link_ok()) {
        fail("lost the vehicle link in flight");
        return;
    }
    const auto& s = session_.telemetry().state();
    const int last_item = static_cast<int>(mission_.size()) - 1;
    bool all = true;
    for (int i = 1; i <= last_item; ++i) {
        all = all && reached_.contains(i);
    }
    if (s.armed) {
        disarmed_at_.reset();
    } else if (!disarmed_at_) {
        disarmed_at_ = now_();  // the final MISSION_ITEM_REACHED can arrive just after disarm
    }
    // A copter disarms itself after landing; a submarine is disarmed from here once it has
    // finished the mission and is back at the surface.
    if (submarine_ && all && s.armed && !disarm_sent_ && s.rel_alt_m > -kDepthToleranceM) {
        disarm_submarine();
    }
    if (!disarmed_at_ || (!all && now_() - *disarmed_at_ <= 3s)) {
        return;
    }
    if (!all) {
        fail("disarmed before reaching every mission item");
    } else if (submarine_ && max_depth_ < kDepthM - kDepthToleranceM) {
        fail("never reached mission depth (max " + std::to_string(max_depth_) + " m)");
    } else if (!submarine_ && max_alt_ < kAltM * 0.9F) {
        fail("never reached mission altitude (max " + std::to_string(max_alt_) + " m)");
    } else {
        stage_ = Stage::Passed;
    }
}

void FlightTest::disarm_submarine() {
    disarm_sent_ = true;
    log_("surfaced; disarming");
    session_.commands().submit(*session_.telemetry().target_system(), MAV_COMP_ID_AUTOPILOT1,
        cmd::disarm(),
        [this](const CommandResult& r) {
            if (r.outcome != CommandOutcome::Accepted) {
                fail("disarm " + to_string(r.outcome));
            }
        },
        now_());
}

FlightTest::Summary FlightTest::summary() const {
    Summary out;
    out.submarine = submarine_;
    out.items_reached = static_cast<int>(
        std::count_if(reached_.begin(), reached_.end(), [](int i) { return i >= 1; }));
    out.items_total = mission_.empty() ? 0 : mission_.size() - 1;
    out.max_alt_m = max_alt_;
    out.max_depth_m = max_depth_;
    out.arm_attempts = arm_attempts_;
    out.failure = failure_;
    return out;
}

}  // namespace gcs
