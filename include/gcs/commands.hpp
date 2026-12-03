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
Command set_mode(std::uint32_t custom_mode);  // ArduPilot custom mode via MAV_CMD_DO_SET_MODE
Command mission_start();                      // start the uploaded mission from the first item (AUTO)
}  // namespace cmd

// ArduCopter custom mode number for a name such as "guided" (case-insensitive).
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

    void submit(std::uint8_t target_system, std::uint8_t target_component, Command command,
                Callback on_done, Clock::time_point now);

    // Feed every received message; COMMAND_ACKs for the in-flight command complete it.
    void handle(const mavlink_message_t& msg, Clock::time_point now);

    // Call regularly: resends or times out the in-flight command.
    void tick(Clock::time_point now);

    // Ends the in-flight command and everything queued with CommandOutcome::Cancelled.
    void cancel_all();

    bool busy() const { return !queue_.empty(); }
    std::size_t pending() const { return queue_.size(); }

private:
    struct Pending {
        std::uint8_t target_system;
        std::uint8_t target_component;
        Command command;
        Callback on_done;
        int attempts = 0;
        Clock::time_point deadline{};
    };

    void transmit(Pending& p, Clock::time_point now);
    void finish(CommandOutcome outcome, Clock::time_point now);

    Sender sender_;
    Options options_;
    std::deque<Pending> queue_;  // front() is in flight
};

}  // namespace gcs
