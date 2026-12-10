#include "gcs/flight_test.hpp"

#include "gcs/mission_service.hpp"
#include "gcs/plans.hpp"

#include <algorithm>
#include <set>
#include <sstream>
#include <utility>

namespace gcs {

using namespace std::chrono_literals;

namespace {

constexpr auto kArmRetryInterval = 3s;
constexpr auto kArmDeadline = 150s;  // fresh SITL: the EKF needs ~40 s before arming is allowed

}  // namespace

std::vector<StreamRequest> flight_test_streams() {
    return {{MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 4},
            {MAVLINK_MSG_ID_GPS_RAW_INT, 1},
            {MAVLINK_MSG_ID_MISSION_CURRENT, 1}};
}

namespace {

class FlightTestImpl final : public FlightTest {
public:
    FlightTestImpl(VehicleSession& session, std::string address, std::chrono::seconds timeout,
                   VehicleRegistry& vehicles, Log log, VehicleSession::Now now);

    // The callbacks given to the clients capture this object, so it must not be copied.
    FlightTestImpl(const FlightTestImpl&) = delete;
    FlightTestImpl& operator=(const FlightTestImpl&) = delete;

    Result step(int poll_ms) override;
    bool retry_later() const override { return retry_later_; }
    Summary summary() const override;

private:
    enum class Stage { Connecting, WaitingForGps, Uploading, Arming, Starting, Flying, Passed, Failed };

    void watch_vehicle();
    void wait_for_vehicle();
    void upload_when_gps_ready();
    void on_uploaded(const MissionResult& result);
    void on_verified(const MissionService::Verification& verification);
    void arm_until_ready();
    void start_mission();
    void check_progress();
    void disarm(const std::string& why);
    void fail(const std::string& why);
    Result result() const;

    VehicleSession& session_;
    VehicleRegistry& vehicles_;
    std::string address_;
    std::chrono::seconds timeout_;
    Log log_;
    VehicleSession::Now now_;
    Clock::time_point started_;
    std::shared_ptr<MissionService> missions_;

    Stage stage_ = Stage::Connecting;
    std::string failure_;
    MissionPlan square_;  // the mission being flown
    std::set<int> reached_;
    std::optional<Clock::time_point> disarmed_at_;
    std::shared_ptr<const Vehicle> vehicle_;  // set when the mission is built
    float max_height_ = 0.0F;
    bool disarm_sent_ = false;
    bool arm_in_flight_ = false;
    bool retry_later_ = false;
    int arm_attempts_ = 0;
    Clock::time_point arming_since_{};
    Clock::time_point next_arm_attempt_{};
    std::string last_text_;
};

}  // namespace

FlightTestImpl::FlightTestImpl(VehicleSession& session, std::string address, std::chrono::seconds timeout,
                       VehicleRegistry& vehicles, Log log, VehicleSession::Now now)
    : session_(session), vehicles_(vehicles), address_(std::move(address)), timeout_(timeout), log_(std::move(log)),
      now_(std::move(now)), started_(now_()),
      missions_(make_mission_service(session_.missions(), now_)) {}

FlightTestImpl::Result FlightTestImpl::result() const {
    if (stage_ == Stage::Passed) {
        return Result::Passed;
    }
    return stage_ == Stage::Failed ? Result::Failed : Result::Running;
}

void FlightTestImpl::fail(const std::string& why) {
    if (stage_ != Stage::Failed && stage_ != Stage::Passed) {
        failure_ = why;
        stage_ = Stage::Failed;
    }
}

FlightTestImpl::Result FlightTestImpl::step(int poll_ms) {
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
void FlightTestImpl::watch_vehicle() {
    const auto& state = session_.telemetry().state();
    if (state.last_status_text != last_text_) {
        last_text_ = state.last_status_text;
        log_("vehicle: " + last_text_);
    }
    if (state.mission_last_reached && reached_.insert(*state.mission_last_reached).second) {
        log_("reached mission item " + std::to_string(*state.mission_last_reached));
    }
    max_height_ =
        std::max(max_height_, vehicles_.get(state.mav_type)->height(state.relative_altitude_m));
}

void FlightTestImpl::wait_for_vehicle() {
    const auto target = session_.telemetry().target_system();
    if (session_.link_ok() && target) {
        log_("vehicle " + std::to_string(*target) + " found");
        stage_ = Stage::WaitingForGps;
    }
}

void FlightTestImpl::upload_when_gps_ready() {
    const auto& state = session_.telemetry().state();
    if (state.gps_fix_type < GPS_FIX_TYPE_3D_FIX) {
        return;
    }
    vehicle_ = vehicles_.get(state.mav_type);
    std::istringstream no_arguments;  // the vehicle's default square
    square_ = vehicle_->plan_square(no_arguments, state);
    if (!square_.refusal.empty()) {
        fail(square_.refusal);
        return;
    }
    log_("3D fix; uploading " + std::to_string(square_.items.size()) + "-item " + square_.name);
    stage_ = Stage::Uploading;
    missions_->upload_and_verify(
        *session_.telemetry().target_system(), square_.items,
        [this](const MissionResult& result) { on_uploaded(result); },
        [this](const MissionService::Verification& verification) { on_verified(verification); });
}

void FlightTestImpl::on_uploaded(const MissionResult& result) {
    if (result.outcome != MissionOutcome::Success) {
        fail("upload " + to_string(result));
    } else {
        log_("upload: " + to_string(result));
    }
}

void FlightTestImpl::on_verified(const MissionService::Verification& verification) {
    if (verification.read_back.outcome != MissionOutcome::Success) {
        fail("read-back " + to_string(verification.read_back));
    } else if (verification.mismatch) {
        fail("read-back mismatch: " + *verification.mismatch);
    } else {
        log_("read-back verified: " + std::to_string(verification.item_count) + " items match");
        stage_ = Stage::Arming;
        arming_since_ = now_();
        next_arm_attempt_ = now_();
    }
}

void FlightTestImpl::arm_until_ready() {
    const auto& state = session_.telemetry().state();
    if (state.armed) {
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
        *session_.telemetry().target_system(), MAV_COMP_ID_AUTOPILOT1, plan::arm(state),
        [this](const CommandResult& result) {
            if (result.command.id != MAV_CMD_COMPONENT_ARM_DISARM) {
                return;  // the mode step: its failure cancels arm, which ends the attempt
            }
            arm_in_flight_ = false;
            next_arm_attempt_ = now_() + kArmRetryInterval;
            if (result.outcome != CommandOutcome::Accepted && arm_attempts_ % 5 == 1) {
                log_("arm attempt " + std::to_string(arm_attempts_) + ": " + to_string(result.outcome) +
                     " (waiting for pre-arm checks)");
            }
        },
        now_());
}

void FlightTestImpl::start_mission() {
    log_("armed; switching to AUTO and starting the mission");
    stage_ = Stage::Starting;
    // One sequence (armed, so AUTO then MISSION_START): if AUTO is refused, MISSION_START is
    // never sent.
    session_.commands().submit_sequence(
        *session_.telemetry().target_system(), MAV_COMP_ID_AUTOPILOT1,
        plan::fly_mission(session_.telemetry().state()),
        [this](const CommandResult& result) {
            if (result.outcome != CommandOutcome::Accepted) {
                fail(result.command.label + " " + to_string(result.outcome));
            } else if (result.command.id == MAV_CMD_MISSION_START) {
                log_("mission started");
                stage_ = Stage::Flying;
            }
        },
        now_());
}

void FlightTestImpl::check_progress() {
    if (!session_.link_ok()) {
        fail("lost the vehicle link in flight");
        return;
    }
    const auto& state = session_.telemetry().state();
    const int last_item = static_cast<int>(square_.items.size()) - 1;
    bool all = true;
    for (int index = 1; index <= last_item; ++index) {
        all = all && reached_.contains(index);
    }
    if (state.armed) {
        disarmed_at_.reset();
    } else if (!disarmed_at_) {
        disarmed_at_ = now_();  // the final MISSION_ITEM_REACHED can arrive just after disarm
    }
    // Some vehicles disarm themselves; others are disarmed from here once the mission is done.
    if (all && state.armed && !disarm_sent_) {
        if (const auto why = vehicle_->disarm_after_mission(state)) {
            disarm(*why);
        }
    }
    if (!disarmed_at_ || (!all && now_() - *disarmed_at_ <= 3s)) {
        return;
    }
    if (!all) {
        fail("disarmed before reaching every mission item");
    } else if (const auto why = vehicle_->height_failure(max_height_,
                                                         square_.height_m)) {
        fail(*why);
    } else {
        stage_ = Stage::Passed;
    }
}

void FlightTestImpl::disarm(const std::string& why) {
    disarm_sent_ = true;
    log_(why);
    session_.commands().submit(*session_.telemetry().target_system(), MAV_COMP_ID_AUTOPILOT1,
        cmd::disarm(),
        [this](const CommandResult& result) {
            if (result.outcome != CommandOutcome::Accepted) {
                fail("disarm " + to_string(result.outcome));
            }
        },
        now_());
}

FlightTestImpl::Summary FlightTestImpl::summary() const {
    Summary out;
    if (!square_.height_word.empty()) {
        out.height_word = square_.height_word;
    }
    out.items_reached = static_cast<int>(
        std::count_if(reached_.begin(), reached_.end(), [](int item) { return item >= 1; }));
    out.items_total = square_.items.empty() ? 0 : square_.items.size() - 1;
    out.max_height_m = max_height_;
    out.arm_attempts = arm_attempts_;
    out.failure = failure_;
    return out;
}

std::shared_ptr<FlightTest> make_flight_test(VehicleSession& session, std::string address,
                                             std::chrono::seconds timeout,
                                             VehicleRegistry& vehicles, FlightTest::Log log,
                                             VehicleSession::Now now) {
    return std::make_shared<FlightTestImpl>(session, std::move(address), timeout, vehicles,
                                            std::move(log), std::move(now));
}

}  // namespace gcs
