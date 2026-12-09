#include "gcs/command.hpp"

#include "gcs/telemetry.hpp"

#include <algorithm>
#include <cctype>
#include <iterator>
#include <utility>

namespace gcs {

namespace cmd {

Command arm() { return {MAV_CMD_COMPONENT_ARM_DISARM, {1, 0, 0, 0, 0, 0, 0}, "arm"}; }

Command disarm() { return {MAV_CMD_COMPONENT_ARM_DISARM, {0, 0, 0, 0, 0, 0, 0}, "disarm"}; }

Command takeoff(float altitude_m) {
    // param7 = altitude (m, relative to home for ArduCopter in GUIDED)
    return {MAV_CMD_NAV_TAKEOFF, {0, 0, 0, 0, 0, 0, altitude_m},
            "takeoff to " + std::to_string(static_cast<int>(altitude_m)) + " m"};
}

Command set_mode(std::uint32_t custom_mode, std::uint8_t mav_type) {
    return {MAV_CMD_DO_SET_MODE,
            {static_cast<float>(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED), static_cast<float>(custom_mode),
             0, 0, 0, 0, 0},
            "mode " + mode_name(mav_type, custom_mode)};
}

Command mission_start() {
    // param1/param2 = first/last item; 0/0 = the whole mission
    return {MAV_CMD_MISSION_START, {0, 0, 0, 0, 0, 0, 0}, "mission start"};
}

}  // namespace cmd

std::optional<std::uint32_t> mode_from_name(std::uint8_t mav_type, std::string_view name) {
    std::string upper(name);
    std::transform(upper.begin(), upper.end(), upper.begin(),
                   [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
    for (std::uint32_t mode = 0; mode <= 30; ++mode) {
        if (mode_name(mav_type, mode) == upper) {
            return mode;
        }
    }
    return std::nullopt;
}

std::optional<std::uint32_t> copter_mode_from_name(std::string_view name) {
    return mode_from_name(MAV_TYPE_QUADROTOR, name);
}

std::string to_string(CommandOutcome outcome) {
    switch (outcome) {
    case CommandOutcome::Accepted: return "accepted";
    case CommandOutcome::TemporarilyRejected: return "temporarily rejected";
    case CommandOutcome::Denied: return "denied";
    case CommandOutcome::Unsupported: return "unsupported";
    case CommandOutcome::Failed: return "failed";
    case CommandOutcome::Cancelled: return "cancelled";
    // No ACK doesn't mean not executed: the command (or a resend) may still have been acted
    // on, e.g. after a delay on the link. The vehicle's telemetry is the source of truth.
    case CommandOutcome::TimedOut: return "timed out (no ACK - may still have been executed, check vehicle state)";
    }
    return "unknown";
}

CommandClient::CommandClient(Sender sender, Options options)
    : sender_(std::move(sender)), options_(options) {}

void CommandClient::submit(std::uint8_t target_system, std::uint8_t target_component, Command command,
                           Callback on_done, Clock::time_point now) {
    std::vector<Command> steps;
    steps.push_back(std::move(command));
    submit_sequence(target_system, target_component, std::move(steps), std::move(on_done), now);
}

void CommandClient::submit_sequence(std::uint8_t target_system, std::uint8_t target_component,
                                    std::vector<Command> steps, Callback on_done, Clock::time_point now) {
    if (steps.empty()) {
        return;
    }
    const bool was_idle = queue_.empty();
    const std::uint64_t sequence = next_sequence_++;
    for (auto& step : steps) {
        queue_.push_back({target_system, target_component, std::move(step), on_done, sequence});
    }
    if (was_idle) {
        transmit(queue_.front(), now);
    }
}

void CommandClient::transmit(Pending& p, Clock::time_point now) {
    mavlink_command_long_t c{};
    c.target_system = p.target_system;
    c.target_component = p.target_component;
    c.command = p.command.id;
    // confirmation: 0 on first transmission, incremented on each resend so the vehicle
    // can tell a retry from a new command
    c.confirmation = static_cast<std::uint8_t>(p.attempts);
    c.param1 = p.command.params[0];
    c.param2 = p.command.params[1];
    c.param3 = p.command.params[2];
    c.param4 = p.command.params[3];
    c.param5 = p.command.params[4];
    c.param6 = p.command.params[5];
    c.param7 = p.command.params[6];
    ++p.attempts;
    p.deadline = now + options_.ack_timeout;
    sender_(c);  // a failed send is treated like a lost packet: the timeout resends it
}

void CommandClient::handle(const mavlink_message_t& msg, Clock::time_point now) {
    if (msg.msgid != MAVLINK_MSG_ID_COMMAND_ACK || queue_.empty()) {
        return;
    }
    const Pending& p = queue_.front();
    mavlink_command_ack_t ack{};
    mavlink_msg_command_ack_decode(&msg, &ack);
    if (msg.sysid != p.target_system || ack.command != p.command.id) {
        return;  // an ACK for something else
    }

    switch (ack.result) {
    case MAV_RESULT_IN_PROGRESS:
        queue_.front().deadline = now + options_.in_progress_timeout;
        return;
    case MAV_RESULT_ACCEPTED: finish(CommandOutcome::Accepted, now); return;
    case MAV_RESULT_TEMPORARILY_REJECTED: finish(CommandOutcome::TemporarilyRejected, now); return;
    case MAV_RESULT_DENIED: finish(CommandOutcome::Denied, now); return;
    case MAV_RESULT_UNSUPPORTED: finish(CommandOutcome::Unsupported, now); return;
    case MAV_RESULT_CANCELLED: finish(CommandOutcome::Cancelled, now); return;
    default: finish(CommandOutcome::Failed, now); return;
    }
}

void CommandClient::tick(Clock::time_point now) {
    if (queue_.empty() || now < queue_.front().deadline) {
        return;
    }
    if (queue_.front().attempts < options_.max_attempts) {
        transmit(queue_.front(), now);
    } else {
        finish(CommandOutcome::TimedOut, now);
    }
}

void CommandClient::finish(CommandOutcome outcome, Clock::time_point now) {
    Pending done = std::move(queue_.front());
    queue_.pop_front();

    // Fail-safe: a step that wasn't accepted takes the rest of its sequence with it. They are
    // removed from the queue before anything else happens, so they can never be transmitted.
    std::vector<Pending> cancelled;
    if (outcome != CommandOutcome::Accepted) {
        const auto rest = std::stable_partition(queue_.begin(), queue_.end(), [&](const Pending& p) {
            return p.sequence != done.sequence;
        });
        std::move(rest, queue_.end(), std::back_inserter(cancelled));
        queue_.erase(rest, queue_.end());
    }

    // Report before sending anything else: callbacks may submit or cancel_all().
    if (done.on_done) {
        done.on_done({std::move(done.command), outcome, done.attempts});
    }
    for (auto& p : cancelled) {
        if (p.on_done) {
            p.on_done({std::move(p.command), CommandOutcome::Cancelled, p.attempts});
        }
    }
    if (!queue_.empty() && queue_.front().attempts == 0) {
        transmit(queue_.front(), now);
    }
}

void CommandClient::cancel_all() {
    std::deque<Pending> cancelled;
    cancelled.swap(queue_);
    for (auto& p : cancelled) {
        if (p.on_done) {
            p.on_done({std::move(p.command), CommandOutcome::Cancelled, p.attempts});
        }
    }
}

}  // namespace gcs
