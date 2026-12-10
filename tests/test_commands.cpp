#include "gcs/command.hpp"
#include "gcs/copter.hpp"
#include "test_support.hpp"

#include <memory>
#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <cctype>
#include <chrono>
#include <string>
#include <vector>

using gcs::CommandClient;
using gcs::CommandOutcome;
using gcs::CommandResult;
using Clock = CommandClient::Clock;
using ::testing::_;
using ::testing::Return;
using namespace std::chrono_literals;

namespace {

constexpr std::uint8_t kVehicle = 1;
constexpr std::uint8_t kAutopilot = MAV_COMP_ID_AUTOPILOT1;

// Records what the client sends and what it reports, with a controllable clock.
class CommandClientTest : public ::testing::Test {
protected:
    std::vector<mavlink_command_long_t> sent;
    std::vector<CommandResult> results;
    Clock::time_point now = Clock::now();
    const std::shared_ptr<CommandClient> client_owner = gcs::make_command_client([this](const mavlink_command_long_t& command) {
                             sent.push_back(command);
                             return true;
                         },
                         CommandClient::Options{1500ms, 3, 10000ms});
    CommandClient& client = *client_owner;

    void submit(gcs::Command command) {
        client.submit(kVehicle, kAutopilot, std::move(command),
                      [this](const CommandResult& result) { results.push_back(result); }, now);
    }

    void submit_sequence(std::vector<gcs::Command> steps) {
        client.submit_sequence(kVehicle, kAutopilot, std::move(steps),
                               [this](const CommandResult& result) { results.push_back(result); }, now);
    }

    void ack(std::uint16_t command, std::uint8_t result, std::uint8_t from = kVehicle) {
        mavlink_message_t message{};
        mavlink_msg_command_ack_pack_chan(from, kAutopilot, MAVLINK_COMM_1, &message, command, result,
                                          0, 0, 255, MAV_COMP_ID_MISSIONPLANNER);
        client.handle(message, now);
    }

    void advance(std::chrono::milliseconds duration) {
        now += duration;
        client.tick(now);
    }

    // Copies out of the packed struct (see test_support.hpp).
    std::uint16_t sent_command(std::size_t index) const { return sent.at(index).command; }
    int sent_confirmation(std::size_t index) const { return sent.at(index).confirmation; }
};

}  // namespace

TEST_F(CommandClientTest, AcceptedCommandCompletesAfterOneTransmission) {
    submit(gcs::cmd::arm());
    ASSERT_EQ(sent.size(), 1U);
    EXPECT_EQ(sent_command(0), MAV_CMD_COMPONENT_ARM_DISARM);
    EXPECT_EQ(+sent[0].target_system, kVehicle);
    EXPECT_EQ(sent_confirmation(0), 0);

    ack(MAV_CMD_COMPONENT_ARM_DISARM, MAV_RESULT_ACCEPTED);
    ASSERT_EQ(results.size(), 1U);
    EXPECT_EQ(results[0].outcome, CommandOutcome::Accepted);
    EXPECT_EQ(results[0].attempts, 1);
    EXPECT_FALSE(client.busy());
}

TEST_F(CommandClientTest, LostCommandIsResentWithIncreasingConfirmationThenTimesOut) {
    submit(gcs::cmd::arm());

    advance(1499ms);
    EXPECT_EQ(sent.size(), 1U) << "not yet";
    advance(1ms);
    ASSERT_EQ(sent.size(), 2U);
    EXPECT_EQ(sent_confirmation(1), 1);
    advance(1500ms);
    ASSERT_EQ(sent.size(), 3U);
    EXPECT_EQ(sent_confirmation(2), 2);
    EXPECT_TRUE(results.empty());

    advance(1500ms);  // third attempt unanswered
    EXPECT_EQ(sent.size(), 3U);
    ASSERT_EQ(results.size(), 1U);
    EXPECT_EQ(results[0].outcome, CommandOutcome::TimedOut);
    EXPECT_EQ(results[0].attempts, 3);
}

TEST_F(CommandClientTest, LateAckAfterAResendStillCompletesTheCommand) {
    submit(gcs::cmd::takeoff(10));
    advance(1500ms);
    ASSERT_EQ(sent.size(), 2U);
    ack(MAV_CMD_NAV_TAKEOFF, MAV_RESULT_ACCEPTED);
    ASSERT_EQ(results.size(), 1U);
    EXPECT_EQ(results[0].outcome, CommandOutcome::Accepted);
    EXPECT_EQ(results[0].attempts, 2);
}

TEST_F(CommandClientTest, AcksForOtherCommandsOrFromOtherSystemsAreIgnored) {
    submit(gcs::cmd::arm());
    ack(MAV_CMD_NAV_TAKEOFF, MAV_RESULT_ACCEPTED);                // wrong command
    ack(MAV_CMD_COMPONENT_ARM_DISARM, MAV_RESULT_ACCEPTED, 2);    // wrong vehicle
    EXPECT_TRUE(results.empty());
    EXPECT_TRUE(client.busy());
}

TEST_F(CommandClientTest, InProgressStopsResendsUntilTheFinalResultArrives) {
    submit(gcs::cmd::arm());
    ack(MAV_CMD_COMPONENT_ARM_DISARM, MAV_RESULT_IN_PROGRESS);
    advance(5000ms);  // well past the ACK timeout
    EXPECT_EQ(sent.size(), 1U);
    EXPECT_TRUE(results.empty());
    ack(MAV_CMD_COMPONENT_ARM_DISARM, MAV_RESULT_ACCEPTED);
    ASSERT_EQ(results.size(), 1U);
    EXPECT_EQ(results[0].outcome, CommandOutcome::Accepted);
}

TEST_F(CommandClientTest, InProgressWithNoFinalResultResendsAfterTheLongerTimeout) {
    submit(gcs::cmd::arm());
    ack(MAV_CMD_COMPONENT_ARM_DISARM, MAV_RESULT_IN_PROGRESS);
    advance(9999ms);
    EXPECT_EQ(sent.size(), 1U);
    advance(1ms);
    EXPECT_EQ(sent.size(), 2U);
}

TEST_F(CommandClientTest, QueuedCommandsAreSentInOrderEachAfterThePreviousCompletes) {
    submit(gcs::cmd::set_mode(4, "GUIDED"));
    submit(gcs::cmd::arm());
    submit(gcs::cmd::takeoff(10));
    ASSERT_EQ(sent.size(), 1U);
    EXPECT_EQ(sent_command(0), MAV_CMD_DO_SET_MODE);

    ack(MAV_CMD_DO_SET_MODE, MAV_RESULT_ACCEPTED);
    ASSERT_EQ(sent.size(), 2U);
    EXPECT_EQ(sent_command(1), MAV_CMD_COMPONENT_ARM_DISARM);

    ack(MAV_CMD_COMPONENT_ARM_DISARM, MAV_RESULT_ACCEPTED);
    ASSERT_EQ(sent.size(), 3U);
    EXPECT_EQ(sent_command(2), MAV_CMD_NAV_TAKEOFF);
    EXPECT_FLOAT_EQ(+sent[2].param7, 10.0F);
}

TEST_F(CommandClientTest, CancellingFromAFailureCallbackStopsTheRestOfASequenceBeingSent) {
    client.submit(kVehicle, kAutopilot, gcs::cmd::set_mode(4, "GUIDED"),
                  [this](const CommandResult& result) {
                      results.push_back(result);
                      if (result.outcome != CommandOutcome::Accepted) {
                          client.cancel_all();
                      }
                  },
                  now);
    submit(gcs::cmd::arm());
    submit(gcs::cmd::takeoff(10));

    ack(MAV_CMD_DO_SET_MODE, MAV_RESULT_FAILED);
    EXPECT_EQ(sent.size(), 1U) << "arm and takeoff must never be transmitted";
    ASSERT_EQ(results.size(), 3U);
    EXPECT_EQ(results[0].outcome, CommandOutcome::Failed);
    EXPECT_EQ(results[1].outcome, CommandOutcome::Cancelled);
    EXPECT_EQ(results[1].attempts, 0);
    EXPECT_EQ(results[2].outcome, CommandOutcome::Cancelled);
    EXPECT_FALSE(client.busy());
}

TEST_F(CommandClientTest, SequenceSendsEachStepAfterThePreviousIsAccepted) {
    submit_sequence({gcs::cmd::set_mode(4, "GUIDED"), gcs::cmd::arm(), gcs::cmd::takeoff(10)});
    ASSERT_EQ(sent.size(), 1U);
    EXPECT_EQ(sent_command(0), MAV_CMD_DO_SET_MODE);

    ack(MAV_CMD_DO_SET_MODE, MAV_RESULT_ACCEPTED);
    ASSERT_EQ(sent.size(), 2U);
    EXPECT_EQ(sent_command(1), MAV_CMD_COMPONENT_ARM_DISARM);

    ack(MAV_CMD_COMPONENT_ARM_DISARM, MAV_RESULT_ACCEPTED);
    ASSERT_EQ(sent.size(), 3U);
    EXPECT_EQ(sent_command(2), MAV_CMD_NAV_TAKEOFF);

    ack(MAV_CMD_NAV_TAKEOFF, MAV_RESULT_ACCEPTED);
    ASSERT_EQ(results.size(), 3U);
    for (const auto& result : results) {
        EXPECT_EQ(result.outcome, CommandOutcome::Accepted) << result.command.label;
    }
    EXPECT_FALSE(client.busy());
}

TEST_F(CommandClientTest, FailedStepCancelsTheRestOfItsSequenceWithoutSendingThem) {
    submit_sequence({gcs::cmd::set_mode(4, "GUIDED"), gcs::cmd::arm(), gcs::cmd::takeoff(10)});

    ack(MAV_CMD_DO_SET_MODE, MAV_RESULT_DENIED);
    EXPECT_EQ(sent.size(), 1U) << "arm and takeoff must never be transmitted";
    ASSERT_EQ(results.size(), 3U);
    EXPECT_EQ(results[0].outcome, CommandOutcome::Denied);
    EXPECT_EQ(results[1].command.id, MAV_CMD_COMPONENT_ARM_DISARM);
    EXPECT_EQ(results[1].outcome, CommandOutcome::Cancelled);
    EXPECT_EQ(results[1].attempts, 0);
    EXPECT_EQ(results[2].command.id, MAV_CMD_NAV_TAKEOFF);
    EXPECT_EQ(results[2].outcome, CommandOutcome::Cancelled);
    EXPECT_FALSE(client.busy());
}

TEST_F(CommandClientTest, TimedOutStepAlsoCancelsTheRestOfItsSequence) {
    submit_sequence({gcs::cmd::set_mode(4, "GUIDED"), gcs::cmd::arm()});
    advance(1500ms);
    advance(1500ms);
    advance(1500ms);  // three unanswered attempts
    EXPECT_EQ(sent.size(), 3U) << "only the mode change, three times";
    ASSERT_EQ(results.size(), 2U);
    EXPECT_EQ(results[0].outcome, CommandOutcome::TimedOut);
    EXPECT_EQ(results[1].outcome, CommandOutcome::Cancelled);
}

TEST_F(CommandClientTest, FailureDoesNotCancelCommandsSubmittedSeparately) {
    submit_sequence({gcs::cmd::set_mode(4, "GUIDED"), gcs::cmd::arm()});
    submit(gcs::cmd::set_mode(5, "LOITER"));  // typed separately: not part of the sequence

    ack(MAV_CMD_DO_SET_MODE, MAV_RESULT_FAILED);
    ASSERT_EQ(results.size(), 2U) << "the failed step and its own cancelled arm only";
    EXPECT_EQ(results[1].command.id, MAV_CMD_COMPONENT_ARM_DISARM);
    EXPECT_EQ(results[1].outcome, CommandOutcome::Cancelled);

    ASSERT_EQ(sent.size(), 2U) << "the separate command is sent next";
    EXPECT_FLOAT_EQ(+sent[1].param2, 5.0F);
    EXPECT_TRUE(client.busy());
}

TEST_F(CommandClientTest, SeparateSingleCommandsAreIndependent) {
    submit(gcs::cmd::arm());
    submit(gcs::cmd::set_mode(5, "LOITER"));

    ack(MAV_CMD_COMPONENT_ARM_DISARM, MAV_RESULT_TEMPORARILY_REJECTED);
    ASSERT_EQ(sent.size(), 2U);
    EXPECT_EQ(sent_command(1), MAV_CMD_DO_SET_MODE);
    ack(MAV_CMD_DO_SET_MODE, MAV_RESULT_ACCEPTED);
    ASSERT_EQ(results.size(), 2U);
    EXPECT_EQ(results[0].outcome, CommandOutcome::TemporarilyRejected);
    EXPECT_EQ(results[1].outcome, CommandOutcome::Accepted);
}

TEST_F(CommandClientTest, CancelAllStopsEverySequence) {
    submit_sequence({gcs::cmd::set_mode(4, "GUIDED"), gcs::cmd::arm()});
    submit(gcs::cmd::set_mode(5, "LOITER"));
    client.cancel_all();
    EXPECT_EQ(sent.size(), 1U);
    ASSERT_EQ(results.size(), 3U);
    for (const auto& result : results) {
        EXPECT_EQ(result.outcome, CommandOutcome::Cancelled) << result.command.label;
    }
    EXPECT_FALSE(client.busy());
}

TEST_F(CommandClientTest, EmptySequenceDoesNothing) {
    submit_sequence({});
    EXPECT_TRUE(sent.empty());
    EXPECT_TRUE(results.empty());
    EXPECT_FALSE(client.busy());
}

// Each vehicle MAV_RESULT maps to one outcome: one parameterised test per case.
class CommandResultMapping
    : public CommandClientTest,
      public ::testing::WithParamInterface<std::pair<std::uint8_t, CommandOutcome>> {};

TEST_P(CommandResultMapping, VehicleResultMapsToOutcome) {
    const auto [result, outcome] = GetParam();
    submit(gcs::cmd::arm());
    ack(MAV_CMD_COMPONENT_ARM_DISARM, result);
    ASSERT_EQ(results.size(), 1U);
    EXPECT_EQ(results[0].outcome, outcome);
}

INSTANTIATE_TEST_SUITE_P(
    AllResults, CommandResultMapping,
    ::testing::Values(std::pair{std::uint8_t{MAV_RESULT_DENIED}, CommandOutcome::Denied},
                      std::pair{std::uint8_t{MAV_RESULT_FAILED}, CommandOutcome::Failed},
                      std::pair{std::uint8_t{MAV_RESULT_UNSUPPORTED}, CommandOutcome::Unsupported},
                      std::pair{std::uint8_t{MAV_RESULT_TEMPORARILY_REJECTED},
                                CommandOutcome::TemporarilyRejected}),
    // Readable test names: .../Denied, .../TemporarilyRejected
    [](const ::testing::TestParamInfo<CommandResultMapping::ParamType>& param_info) {
        std::string name;
        bool upper = true;
        for (const char command : gcs::to_string(param_info.param.second)) {
            if (std::isalnum(static_cast<unsigned char>(command)) == 0) {
                upper = true;
                continue;
            }
            name += upper ? static_cast<char>(std::toupper(static_cast<unsigned char>(command))) : command;
            upper = false;
        }
        return name;
    });

// The sender is a plain std::function, so gMock's MockFunction can stand in for the link.
TEST(CommandClientSender, FailedSendIsTreatedAsALostPacketAndRetried) {
    ::testing::MockFunction<bool(const mavlink_command_long_t&)> sender;
    EXPECT_CALL(sender, Call(_)).Times(2).WillOnce(Return(false)).WillOnce(Return(true));

    const std::shared_ptr<CommandClient> client_owner = gcs::make_command_client(sender.AsStdFunction(), CommandClient::Options{1500ms, 3, 10000ms});
    CommandClient& client = *client_owner;
    auto now = Clock::now();
    client.submit(kVehicle, kAutopilot, gcs::cmd::arm(), nullptr, now);
    client.tick(now + 1500ms);  // the failed first send is resent on timeout
    EXPECT_TRUE(client.busy());
}

TEST(CommandBuilders, SetTheDocumentedParameters) {
    EXPECT_EQ(gcs::cmd::arm().parameters[0], 1.0F);
    EXPECT_EQ(gcs::cmd::disarm().parameters[0], 0.0F);
    const auto takeoff = gcs::cmd::takeoff(15);
    EXPECT_EQ(takeoff.id, MAV_CMD_NAV_TAKEOFF);
    EXPECT_EQ(takeoff.parameters[6], 15.0F);
    const auto mode = gcs::cmd::set_mode(6, "RTL");
    EXPECT_EQ(mode.id, MAV_CMD_DO_SET_MODE);
    EXPECT_EQ(mode.parameters[0], static_cast<float>(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED));
    EXPECT_EQ(mode.parameters[1], 6.0F);
    EXPECT_EQ(mode.label, "mode RTL");
    EXPECT_EQ(gcs::cmd::mission_start().id, MAV_CMD_MISSION_START);
}

TEST(CommandBuilders, FlightModesCanBeLookedUpByNameIgnoringCase) {
    EXPECT_EQ(gcs::Copter{}.mode_from_name("guided"), 4U);
    EXPECT_EQ(gcs::Copter{}.mode_from_name("RTL"), 6U);
    EXPECT_EQ(gcs::Copter{}.mode_from_name("Smart_RTL"), 21U);
    EXPECT_FALSE(gcs::Copter{}.mode_from_name("hover").has_value());
}
