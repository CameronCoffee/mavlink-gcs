#pragma once

#include "gcs/mavlink.hpp"

#include <array>
#include <chrono>
#include <cstdint>
#include <deque>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace gcs {

// A COMMAND_LONG to send: command id, its 7 parameters, and a label for logs.
struct Command {
    std::uint16_t id = 0;
    std::array<float, 7> params{};
    std::string label;
};

// Builders for the commands the ground station uses.
namespace cmd {
Command arm();
Command disarm();
Command takeoff(float altitude_m);
// ArduPilot custom mode via MAV_CMD_DO_SET_MODE. mav_type only affects the label.
Command set_mode(std::uint32_t custom_mode, std::uint8_t mav_type = MAV_TYPE_QUADROTOR);
Command mission_start();                      // start the uploaded mission from the first item (AUTO)
}  // namespace cmd

// Custom mode number for a name such as "guided" (case-insensitive), for that kind of vehicle.
std::optional<std::uint32_t> mode_from_name(std::uint8_t mav_type, std::string_view name);

// The same for ArduCopter.
std::optional<std::uint32_t> copter_mode_from_name(std::string_view name);

enum class CommandOutcome {
    Accepted,
    TemporarilyRejected,
    Denied,
    Unsupported,
    Failed,
    Cancelled,
    TimedOut,
};

std::string to_string(CommandOutcome outcome);

struct CommandResult {
    Command command;
    CommandOutcome outcome = CommandOutcome::TimedOut;
    int attempts = 0;
};

// Sends COMMAND_LONGs one at a time and tracks each until its COMMAND_ACK, following the
// MAVLink command protocol:
//   - no ACK within ack_timeout: resend with confirmation incremented, up to max_attempts
//   - MAV_RESULT_IN_PROGRESS: the vehicle is working on it; wait (in_progress_timeout), don't resend
//   - any other result finishes the command
// Commands submitted while one is in flight are queued in order.
//
// Sequences are fail-safe: if any step of a submit_sequence() doesn't end Accepted, its
// remaining steps are cancelled and never transmitted (e.g. no arming after a failed mode
// change). Only that sequence is affected; commands submitted separately still run.
// No I/O: sending goes through the Sender, and time is passed in.
class CommandClient {
public:
    using Clock = std::chrono::steady_clock;
    using Sender = std::function<bool(const mavlink_command_long_t&)>;
    using Callback = std::function<void(const CommandResult&)>;

    struct Options {
        std::chrono::milliseconds ack_timeout{1500};
        int max_attempts = 3;
        std::chrono::milliseconds in_progress_timeout{10000};
    };

    explicit CommandClient(Sender sender) : CommandClient(std::move(sender), Options{}) {}
    CommandClient(Sender sender, Options options);

    // Queues one command (a sequence of one). on_done is called once with its result.
    void submit(std::uint8_t target_system, std::uint8_t target_component, Command command,
                Callback on_done, Clock::time_point now);

    // Queues steps that depend on each other, run in order. on_done is called once per step.
    // A step that ends with any outcome other than Accepted cancels the steps after it:
    // they are reported Cancelled (attempts 0) and never sent.
    void submit_sequence(std::uint8_t target_system, std::uint8_t target_component,
                         std::vector<Command> steps, Callback on_done, Clock::time_point now);

    // Feed every received message; COMMAND_ACKs for the in-flight command complete it.
    void handle(const mavlink_message_t& msg, Clock::time_point now);

    // Call regularly: resends or times out the in-flight command.
    void tick(Clock::time_point now);

    // Ends the in-flight command and everything queued, of every sequence, with
    // CommandOutcome::Cancelled. For an explicit "stop everything".
    void cancel_all();

    bool busy() const { return !queue_.empty(); }
    std::size_t pending() const { return queue_.size(); }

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

    void transmit(Pending& p, Clock::time_point now);
    void finish(CommandOutcome outcome, Clock::time_point now);

    Sender sender_;
    Options options_;
    std::deque<Pending> queue_;  // front() is in flight
    std::uint64_t next_sequence_ = 1;
};

}  // namespace gcs
