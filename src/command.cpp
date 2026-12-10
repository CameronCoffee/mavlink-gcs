#include "gcs/command.hpp"


#include <algorithm>
#include <deque>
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

Command set_mode(std::uint32_t custom_mode, std::string_view name) {
    return {MAV_CMD_DO_SET_MODE,
            {static_cast<float>(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED), static_cast<float>(custom_mode),
             0, 0, 0, 0, 0},
            "mode " + std::string(name)};
}

Command mission_start() {
    // param1/param2 = first/last item; 0/0 = the whole mission
    return {MAV_CMD_MISSION_START, {0, 0, 0, 0, 0, 0, 0}, "mission start"};
}

}  // namespace cmd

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

namespace {

class CommandClientImpl final : public CommandClient {
public:
    CommandClientImpl(Sender sender, Options options);

    void submit(std::uint8_t target_system, std::uint8_t target_component, Command command,
                Callback on_done, Clock::time_point now) override;
    void submit_sequence(std::uint8_t target_system, std::uint8_t target_component,
                         std::vector<Command> steps, Callback on_done,
                         Clock::time_point now) override;
    void handle(const mavlink_message_t& message, Clock::time_point now) override;
    void tick(Clock::time_point now) override;
    void cancel_all() override;
    bool busy() const override { return !queue_.empty(); }
    std::size_t pending() const override { return queue_.size(); }

private:
    struct Pending {
        std::uint8_t target_system;
        std::uint8_t target_component;
        Command command;
        Callback on_done;
        std::uint64_t sequence = 0;  // steps of one submit_sequence() share this
        int attempts = 0;
        Clock::time_point deadline{};
    };

    void transmit(Pending& pending_command, Clock::time_point now);
    void finish(CommandOutcome outcome, Clock::time_point now);

    Sender sender_;
    Options options_;
    std::deque<Pending> queue_;  // front() is in flight
    std::uint64_t next_sequence_ = 1;
};

}  // namespace

CommandClientImpl::CommandClientImpl(Sender sender, Options options)
    : sender_(std::move(sender)), options_(options) {}

void CommandClientImpl::submit(std::uint8_t target_system, std::uint8_t target_component, Command command,
                           Callback on_done, Clock::time_point now) {
    std::vector<Command> steps;
    steps.push_back(std::move(command));
    submit_sequence(target_system, target_component, std::move(steps), std::move(on_done), now);
}

void CommandClientImpl::submit_sequence(std::uint8_t target_system, std::uint8_t target_component,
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

void CommandClientImpl::transmit(Pending& pending_command, Clock::time_point now) {
    mavlink_command_long_t command{};
    command.target_system = pending_command.target_system;
    command.target_component = pending_command.target_component;
    command.command = pending_command.command.id;
    // confirmation: 0 on first transmission, incremented on each resend so the vehicle
    // can tell a retry from a new command
    command.confirmation = static_cast<std::uint8_t>(pending_command.attempts);
    command.param1 = pending_command.command.parameters[0];
    command.param2 = pending_command.command.parameters[1];
    command.param3 = pending_command.command.parameters[2];
    command.param4 = pending_command.command.parameters[3];
    command.param5 = pending_command.command.parameters[4];
    command.param6 = pending_command.command.parameters[5];
    command.param7 = pending_command.command.parameters[6];
    ++pending_command.attempts;
    pending_command.deadline = now + options_.ack_timeout;
    sender_(command);  // a failed send is treated like a lost packet: the timeout resends it
}

void CommandClientImpl::handle(const mavlink_message_t& message, Clock::time_point now) {
    if (message.msgid != MAVLINK_MSG_ID_COMMAND_ACK || queue_.empty()) {
        return;
    }
    const Pending& pending_command = queue_.front();
    mavlink_command_ack_t acknowledgement{};
    mavlink_msg_command_ack_decode(&message, &acknowledgement);
    if (message.sysid != pending_command.target_system || acknowledgement.command != pending_command.command.id) {
        return;  // an ACK for something else
    }

    switch (acknowledgement.result) {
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

void CommandClientImpl::tick(Clock::time_point now) {
    if (queue_.empty() || now < queue_.front().deadline) {
        return;
    }
    if (queue_.front().attempts < options_.max_attempts) {
        transmit(queue_.front(), now);
    } else {
        finish(CommandOutcome::TimedOut, now);
    }
}

void CommandClientImpl::finish(CommandOutcome outcome, Clock::time_point now) {
    Pending done = std::move(queue_.front());
    queue_.pop_front();

    // Fail-safe: a step that wasn't accepted takes the rest of its sequence with it. They are
    // removed from the queue before anything else happens, so they can never be transmitted.
    std::vector<Pending> cancelled;
    if (outcome != CommandOutcome::Accepted) {
        const auto rest = std::stable_partition(queue_.begin(), queue_.end(), [&](const Pending& pending_command) {
            return pending_command.sequence != done.sequence;
        });
        std::move(rest, queue_.end(), std::back_inserter(cancelled));
        queue_.erase(rest, queue_.end());
    }

    // Report before sending anything else: callbacks may submit or cancel_all().
    if (done.on_done) {
        done.on_done({std::move(done.command), outcome, done.attempts});
    }
    for (auto& pending_command : cancelled) {
        if (pending_command.on_done) {
            pending_command.on_done({std::move(pending_command.command), CommandOutcome::Cancelled, pending_command.attempts});
        }
    }
    if (!queue_.empty() && queue_.front().attempts == 0) {
        transmit(queue_.front(), now);
    }
}

void CommandClientImpl::cancel_all() {
    std::deque<Pending> cancelled;
    cancelled.swap(queue_);
    for (auto& pending_command : cancelled) {
        if (pending_command.on_done) {
            pending_command.on_done({std::move(pending_command.command), CommandOutcome::Cancelled, pending_command.attempts});
        }
    }
}

std::shared_ptr<CommandClient> make_command_client(CommandClient::Sender sender,
                                                   CommandClient::Options options) {
    return std::make_shared<CommandClientImpl>(std::move(sender), options);
}

}  // namespace gcs
