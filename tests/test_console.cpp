#include "gcs/console.hpp"
#include "test_support.hpp"

#include <memory>
#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <string>
#include <vector>

using ::testing::HasSubstr;
using Clock = gcs::Console::Clock;
using namespace std::chrono_literals;
namespace mode = gcs::copter_mode;

namespace {

constexpr std::uint8_t kGcs = 255;
constexpr std::uint8_t kGcsComponent = MAV_COMP_ID_MISSIONPLANNER;
constexpr std::uint8_t kVehicle = 1;
constexpr std::uint8_t kAutopilot = MAV_COMP_ID_AUTOPILOT1;
constexpr mavlink_channel_t kGcsChannel = MAVLINK_COMM_0;
constexpr mavlink_channel_t kVehicleChannel = MAVLINK_COMM_1;

// The console wired to the real Telemetry, CommandClient and MissionClient, with everything
// they send captured. The test plays the vehicle by feeding messages to all three, as main's
// loop does, and controls the clock.
class ConsoleTest : public ::testing::Test {
protected:
    Clock::time_point now = Clock::now();
    std::vector<mavlink_command_long_t> commands;  // COMMAND_LONGs sent
    std::vector<mavlink_message_t> mission_messages;   // mission protocol messages sent
    std::vector<std::string> lines;                // console output
    std::uint8_t vehicle_type = MAV_TYPE_QUADROTOR;  // HEARTBEAT.type of the played vehicle

    const std::shared_ptr<gcs::Telemetry> telemetry_owner = gcs::make_telemetry();
    gcs::Telemetry& telemetry = *telemetry_owner;
    const std::shared_ptr<gcs::CommandClient> command_client_owner = gcs::make_command_client([this](const mavlink_command_long_t& command) {
        commands.push_back(command);
        return true;
    });
    gcs::CommandClient& command_client = *command_client_owner;
    const std::shared_ptr<gcs::MissionClient> mission_client_owner = gcs::make_mission_client(kGcs, kGcsComponent, kGcsChannel, [this](const mavlink_message_t& message) {
                                          mission_messages.push_back(message);
                                          return true;
                                      });
    gcs::MissionClient& mission_client = *mission_client_owner;
    const std::shared_ptr<gcs::VehicleRegistry> vehicles_owner = gcs::make_vehicle_registry();
    gcs::VehicleRegistry& vehicles = *vehicles_owner;
    const std::shared_ptr<gcs::PlanExecutor> executor = gcs::make_plan_executor(
        telemetry, command_client, [this](const std::string& line) { lines.push_back(line); },
        [this] { return now; });
    const std::shared_ptr<gcs::MissionService> missions =
        gcs::make_mission_service(mission_client, [this] { return now; });
    const std::shared_ptr<gcs::Console> console_owner = gcs::make_console(telemetry, *executor, *missions, vehicles,
                         [this](const std::string& line) { lines.push_back(line); },
                         [this] { return now; });
    gcs::Console& console = *console_owner;

    void run(const std::string& line) { console.execute(line); }

    bool logged(const std::string& text) const {
        return std::any_of(lines.begin(), lines.end(),
                           [&](const std::string& line) { return line.find(text) != std::string::npos; });
    }

    static std::uint32_t mode_of(const mavlink_command_long_t& command) {
        return static_cast<std::uint32_t>(command.param2);  // DO_SET_MODE: param2 = custom mode
    }

    std::uint32_t last_mission_msgid() const { return mission_messages.back().msgid; }

    // --- the vehicle's side ---

    void receive(const mavlink_message_t& message) {
        telemetry.handle(message, now);
        command_client.handle(message, now);
        mission_client.handle(message, now);
    }

    void vehicle_heartbeat(bool armed, std::uint32_t custom_mode) {
        mavlink_heartbeat_t heartbeat{};
        heartbeat.type = vehicle_type;
        heartbeat.autopilot = MAV_AUTOPILOT_ARDUPILOTMEGA;
        heartbeat.base_mode = static_cast<std::uint8_t>(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED |
                                                 (armed ? MAV_MODE_FLAG_SAFETY_ARMED : 0));
        heartbeat.custom_mode = custom_mode;
        heartbeat.system_status = MAV_STATE_ACTIVE;
        mavlink_message_t message{};
        mavlink_msg_heartbeat_encode_chan(kVehicle, kAutopilot, kVehicleChannel, &message, &heartbeat);
        receive(message);
    }

    void vehicle_gps(std::uint8_t fix_type) {
        mavlink_gps_raw_int_t gps_raw{};
        gps_raw.fix_type = fix_type;
        gps_raw.satellites_visible = 10;
        mavlink_message_t message{};
        mavlink_msg_gps_raw_int_encode_chan(kVehicle, kAutopilot, kVehicleChannel, &message, &gps_raw);
        receive(message);
        mavlink_global_position_int_t position{};
        position.lat = -353632621;  // ArduPilot SITL's default location
        position.lon = 1491652374;
        mavlink_msg_global_position_int_encode_chan(kVehicle, kAutopilot, kVehicleChannel, &message, &position);
        receive(message);
    }

    void vehicle_acks_command(std::uint16_t command, std::uint8_t result) {
        mavlink_command_ack_t acknowledgement{};
        acknowledgement.command = command;
        acknowledgement.result = result;
        acknowledgement.target_system = kGcs;
        acknowledgement.target_component = kGcsComponent;
        mavlink_message_t message{};
        mavlink_msg_command_ack_encode_chan(kVehicle, kAutopilot, kVehicleChannel, &message, &acknowledgement);
        receive(message);
    }

    // Upload: requests every item the GCS announced, then accepts. Returns the items received.
    std::vector<mavlink_mission_item_int_t> vehicle_accepts_upload() {
        mavlink_mission_count_t mission_count{};
        mavlink_msg_mission_count_decode(&mission_messages.back(), &mission_count);
        std::vector<mavlink_mission_item_int_t> items;
        for (std::uint16_t sequence_number = 0; sequence_number < mission_count.count; ++sequence_number) {
            mavlink_mission_request_int_t request{};
            request.target_system = kGcs;
            request.target_component = kGcsComponent;
            request.seq = sequence_number;
            request.mission_type = MAV_MISSION_TYPE_MISSION;
            mavlink_message_t message{};
            mavlink_msg_mission_request_int_encode_chan(kVehicle, kAutopilot, kVehicleChannel, &message, &request);
            receive(message);
            mavlink_mission_item_int_t item{};
            mavlink_msg_mission_item_int_decode(&mission_messages.back(), &item);
            items.push_back(item);
        }
        mavlink_mission_ack_t acknowledgement{};
        acknowledgement.target_system = kGcs;
        acknowledgement.target_component = kGcsComponent;
        acknowledgement.type = MAV_MISSION_ACCEPTED;
        acknowledgement.mission_type = MAV_MISSION_TYPE_MISSION;
        mavlink_message_t message{};
        mavlink_msg_mission_ack_encode_chan(kVehicle, kAutopilot, kVehicleChannel, &message, &acknowledgement);
        receive(message);
        return items;
    }

    // Download: announces these items, then sends each one as the GCS requests it in turn.
    void vehicle_sends_mission(const std::vector<mavlink_mission_item_int_t>& items) {
        mavlink_mission_count_t mission_count{};
        mission_count.target_system = kGcs;
        mission_count.target_component = kGcsComponent;
        mission_count.count = static_cast<std::uint16_t>(items.size());
        mission_count.mission_type = MAV_MISSION_TYPE_MISSION;
        mavlink_message_t message{};
        mavlink_msg_mission_count_encode_chan(kVehicle, kAutopilot, kVehicleChannel, &message, &mission_count);
        receive(message);
        for (auto item : items) {
            item.target_system = kGcs;
            item.target_component = kGcsComponent;
            mavlink_msg_mission_item_int_encode_chan(kVehicle, kAutopilot, kVehicleChannel, &message, &item);
            receive(message);
        }
    }
};

}  // namespace

// --- general ---

TEST_F(ConsoleTest, BlankLineDoesNothing) {
    run("");
    run("   ");
    EXPECT_TRUE(lines.empty());
    EXPECT_TRUE(commands.empty());
}

TEST_F(ConsoleTest, UnknownCommandIsReported) {
    run("barrel-roll");
    EXPECT_TRUE(logged("barrel-roll is not a copter command"));
}

TEST_F(ConsoleTest, HelpListsTheCommands) {
    run("help");
    EXPECT_TRUE(logged("takeoff [m]"));
    EXPECT_TRUE(logged("mission fly"));
}

TEST_F(ConsoleTest, WatchCanBeTurnedOffAndOn) {
    EXPECT_TRUE(console.watch());
    run("watch off");
    EXPECT_FALSE(console.watch());
    run("watch on");
    EXPECT_TRUE(console.watch());
}

TEST_F(ConsoleTest, QuitRequestsStop) {
    EXPECT_FALSE(console.quit_requested());
    run("quit");
    EXPECT_TRUE(console.quit_requested());
}

TEST_F(ConsoleTest, ExitAlsoRequestsStop) {
    run("exit");
    EXPECT_TRUE(console.quit_requested());
}

TEST_F(ConsoleTest, StatusShowsTheVehicleOnlyWhileTheLinkIsUp) {
    run("status");
    EXPECT_EQ(lines.back(), "no vehicle link");

    vehicle_heartbeat(true, mode::kGuided);
    vehicle_gps(GPS_FIX_TYPE_3D_FIX);
    run("status");
    EXPECT_THAT(lines.back(), HasSubstr("GUIDED"));
    EXPECT_THAT(lines.back(), HasSubstr("ARMED"));
    EXPECT_THAT(lines.back(), HasSubstr("pos -35.363262,149.165237"));
    EXPECT_THAT(lines.back(), HasSubstr("gps 3D 10 sats"));
}

// --- commands ---

TEST_F(ConsoleTest, CommandsAreNotSentBeforeAVehicleIsHeard) {
    run("arm");
    EXPECT_TRUE(commands.empty());
    EXPECT_FALSE(command_client.busy());  // not queued for later either
    EXPECT_TRUE(logged("no vehicle link: arm not sent"));
}

TEST_F(ConsoleTest, CommandsAreNotSentAfterTheLinkIsLost) {
    vehicle_heartbeat(false, mode::kLoiter);
    now += 4s;  // link timeout is 3 s
    run("disarm");
    EXPECT_TRUE(commands.empty());
    EXPECT_TRUE(logged("no vehicle link: disarm not sent"));
}

TEST_F(ConsoleTest, ArmIsSentToTheVehicleAutopilot) {
    vehicle_heartbeat(false, mode::kGuided);
    run("arm");
    ASSERT_EQ(commands.size(), 1U);
    EXPECT_EQ(+commands[0].command, MAV_CMD_COMPONENT_ARM_DISARM);
    EXPECT_EQ(+commands[0].target_system, kVehicle);
    EXPECT_EQ(+commands[0].target_component, kAutopilot);
    EXPECT_FLOAT_EQ(+commands[0].param1, 1.0F);
    EXPECT_TRUE(logged("sending arm"));
}

TEST_F(ConsoleTest, CommandResultsAreLogged) {
    vehicle_heartbeat(false, mode::kGuided);
    run("arm");
    vehicle_acks_command(MAV_CMD_COMPONENT_ARM_DISARM, MAV_RESULT_ACCEPTED);
    EXPECT_EQ(lines.back(), "arm: accepted");
}

TEST_F(ConsoleTest, ModeIsSetByName) {
    vehicle_heartbeat(false, mode::kGuided);
    run("mode Loiter");
    ASSERT_EQ(commands.size(), 1U);
    EXPECT_EQ(+commands[0].command, MAV_CMD_DO_SET_MODE);
    EXPECT_EQ(mode_of(commands[0]), mode::kLoiter);
}

TEST_F(ConsoleTest, UnknownModeIsNotSent) {
    vehicle_heartbeat(false, mode::kGuided);
    run("mode warp");
    EXPECT_TRUE(commands.empty());
    EXPECT_TRUE(logged("unknown mode 'warp'"));
}

TEST_F(ConsoleTest, LandAndRtlAreModeChanges) {
    vehicle_heartbeat(true, mode::kGuided);
    run("land");
    ASSERT_EQ(commands.size(), 1U);
    EXPECT_EQ(mode_of(commands[0]), mode::kLand);
    vehicle_acks_command(MAV_CMD_DO_SET_MODE, MAV_RESULT_ACCEPTED);
    run("rtl");
    ASSERT_EQ(commands.size(), 2U);
    EXPECT_EQ(mode_of(commands[1]), mode::kRtl);
}

TEST_F(ConsoleTest, TakeoffAltitudeMustBe1To100m) {
    vehicle_heartbeat(true, mode::kGuided);
    run("takeoff 0.5");
    run("takeoff 101");
    run("takeoff high");
    EXPECT_TRUE(commands.empty());
    EXPECT_EQ(std::count(lines.begin(), lines.end(), "takeoff altitude must be 1-100 m"), 3);
}

TEST_F(ConsoleTest, TakeoffDefaultsTo10m) {
    vehicle_heartbeat(true, mode::kGuided);
    run("takeoff");
    ASSERT_EQ(commands.size(), 1U);
    EXPECT_EQ(+commands[0].command, MAV_CMD_NAV_TAKEOFF);
    EXPECT_FLOAT_EQ(+commands[0].param7, 10.0F);
}

TEST_F(ConsoleTest, TakeoffFromTheGroundIsOneFailSafeSequence) {
    vehicle_heartbeat(false, mode::kLoiter);
    run("takeoff 20");
    EXPECT_TRUE(logged("sending mode GUIDED -> arm -> takeoff to 20 m"));
    ASSERT_EQ(commands.size(), 1U);  // one step at a time: GUIDED first
    EXPECT_EQ(mode_of(commands[0]), mode::kGuided);

    vehicle_acks_command(MAV_CMD_DO_SET_MODE, MAV_RESULT_DENIED);
    EXPECT_EQ(commands.size(), 1U);  // arm and takeoff were never sent
    EXPECT_TRUE(logged("mode GUIDED: denied"));
    EXPECT_TRUE(logged("arm: cancelled"));
    EXPECT_TRUE(logged("takeoff to 20 m: cancelled"));
}

// --- missions ---

TEST_F(ConsoleTest, MissionCommandsNeedAVehicleLink) {
    run("mission show");
    EXPECT_TRUE(mission_messages.empty());
    EXPECT_TRUE(logged("no vehicle link"));
}

TEST_F(ConsoleTest, UnknownMissionSubcommandShowsUsage) {
    vehicle_heartbeat(false, mode::kLoiter);
    run("mission dance");
    EXPECT_TRUE(logged("mission square [side] [alt] | mission show | mission fly"));
}

TEST_F(ConsoleTest, MissionSquareNeedsA3dFix) {
    vehicle_heartbeat(false, mode::kLoiter);
    vehicle_gps(GPS_FIX_TYPE_2D_FIX);
    run("mission square");
    EXPECT_TRUE(mission_messages.empty());
    EXPECT_TRUE(logged("no 3D GPS fix"));
}

TEST_F(ConsoleTest, MissionSquareSizeAndAltitudeAreChecked) {
    vehicle_heartbeat(false, mode::kLoiter);
    vehicle_gps(GPS_FIX_TYPE_3D_FIX);
    run("mission square 3");
    run("mission square 40 200");
    EXPECT_TRUE(mission_messages.empty());
    EXPECT_TRUE(logged("side must be 5-500 m and altitude 5-100 m"));
}

TEST_F(ConsoleTest, MissionSquareIsUploadedThenReadBackAndVerified) {
    vehicle_heartbeat(false, mode::kLoiter);
    vehicle_gps(GPS_FIX_TYPE_3D_FIX);
    run("mission square");
    ASSERT_FALSE(mission_messages.empty());
    EXPECT_EQ(last_mission_msgid(), MAVLINK_MSG_ID_MISSION_COUNT);

    const auto stored = vehicle_accepts_upload();
    EXPECT_EQ(stored.size(), 7U);
    EXPECT_TRUE(logged("mission upload: success"));
    EXPECT_EQ(last_mission_msgid(), MAVLINK_MSG_ID_MISSION_REQUEST_LIST);  // read-back started itself

    vehicle_sends_mission(stored);
    EXPECT_EQ(lines.back(), "mission verify: read back 7 items, all match");
}

TEST_F(ConsoleTest, MissionReadBackMismatchIsReported) {
    vehicle_heartbeat(false, mode::kLoiter);
    vehicle_gps(GPS_FIX_TYPE_3D_FIX);
    run("mission square");
    auto stored = vehicle_accepts_upload();
    stored[3].x += 100;  // the vehicle stored a corner ~1 m off
    vehicle_sends_mission(stored);
    EXPECT_THAT(lines.back(), HasSubstr("mission verify: MISMATCH - item 3"));
}

TEST_F(ConsoleTest, OnlyOneMissionTransferAtATime) {
    vehicle_heartbeat(false, mode::kLoiter);
    vehicle_gps(GPS_FIX_TYPE_3D_FIX);
    run("mission show");
    run("mission square");
    EXPECT_EQ(mission_messages.size(), 1U);  // just the first REQUEST_LIST
    EXPECT_TRUE(logged("a mission transfer is already in progress"));
}

TEST_F(ConsoleTest, MissionShowListsTheVehiclesMissionWithHomeFirst) {
    vehicle_heartbeat(false, mode::kLoiter);
    run("mission show");
    EXPECT_EQ(last_mission_msgid(), MAVLINK_MSG_ID_MISSION_REQUEST_LIST);

    mavlink_mission_item_int_t home{};
    home.command = MAV_CMD_NAV_WAYPOINT;
    home.frame = MAV_FRAME_GLOBAL;
    home.mission_type = MAV_MISSION_TYPE_MISSION;
    mavlink_mission_item_int_t takeoff = home;
    takeoff.seq = 1;
    takeoff.command = MAV_CMD_NAV_TAKEOFF;
    takeoff.z = 15.0F;
    vehicle_sends_mission({home, takeoff});

    EXPECT_TRUE(logged("mission download: success: 2 items read"));
    EXPECT_TRUE(logged("0 (home) WAYPOINT"));
    EXPECT_TRUE(logged("1        TAKEOFF alt 15.0 m"));
}

TEST_F(ConsoleTest, MissionFlyWhenArmedSwitchesToAutoThenStarts) {
    vehicle_heartbeat(true, mode::kGuided);
    run("mission fly");
    EXPECT_TRUE(logged("sending mode AUTO -> mission start"));
    ASSERT_EQ(commands.size(), 1U);
    EXPECT_EQ(mode_of(commands[0]), mode::kAuto);
    EXPECT_EQ(command_client.pending(), 2U);  // MISSION_START waits for AUTO to be accepted
}

// --- submarine (ArduSub) ---

TEST_F(ConsoleTest, SubmarineStatusShowsItsModeAndDepth) {
    vehicle_type = MAV_TYPE_SUBMARINE;
    vehicle_heartbeat(false, gcs::sub_mode::kManual);
    run("status");
    EXPECT_TRUE(logged("MANUAL"));
    EXPECT_TRUE(logged("depth"));
}

TEST_F(ConsoleTest, SubmarineRefusesCopterCommands) {
    vehicle_type = MAV_TYPE_SUBMARINE;
    vehicle_heartbeat(false, gcs::sub_mode::kManual);
    run("takeoff 10");
    run("land");
    run("rtl");
    EXPECT_TRUE(commands.empty());
    EXPECT_TRUE(logged("this vehicle is a submarine"));
}

TEST_F(ConsoleTest, SurfaceSetsTheSubmarineSurfaceMode) {
    vehicle_type = MAV_TYPE_SUBMARINE;
    vehicle_heartbeat(true, mode::kGuided);
    run("surface");
    ASSERT_EQ(commands.size(), 1U);
    EXPECT_EQ(mode_of(commands[0]), gcs::sub_mode::kSurface);
    EXPECT_TRUE(logged("mode SURFACE"));
}

TEST_F(ConsoleTest, SurfaceIsNotSentToACopter) {
    vehicle_heartbeat(true, mode::kGuided);
    run("surface");
    EXPECT_TRUE(commands.empty());
}

TEST_F(ConsoleTest, SubmarineModesAreSetByTheirOwnNames) {
    vehicle_type = MAV_TYPE_SUBMARINE;
    vehicle_heartbeat(false, mode::kGuided);
    run("mode manual");
    ASSERT_EQ(commands.size(), 1U);
    EXPECT_EQ(mode_of(commands[0]), gcs::sub_mode::kManual);
    run("mode loiter");  // copter only
    EXPECT_EQ(commands.size(), 1U);
}

TEST_F(ConsoleTest, SubmarineMissionSquareIsADiveSquareEndingAtTheSurface) {
    vehicle_type = MAV_TYPE_SUBMARINE;
    vehicle_heartbeat(false, gcs::sub_mode::kManual);
    vehicle_gps(GPS_FIX_TYPE_3D_FIX);
    run("mission square");
    const auto items = vehicle_accepts_upload();
    ASSERT_EQ(items.size(), 6U);
    EXPECT_EQ(+items[1].command, MAV_CMD_NAV_WAYPOINT);
    EXPECT_EQ(+items[1].z, -5.0F);
    EXPECT_EQ(+items[5].command, MAV_CMD_NAV_LAND);
    EXPECT_EQ(+items[5].z, 0.0F);
}

TEST_F(ConsoleTest, SubmarineDepthIsChecked) {
    vehicle_type = MAV_TYPE_SUBMARINE;
    vehicle_heartbeat(false, gcs::sub_mode::kManual);
    vehicle_gps(GPS_FIX_TYPE_3D_FIX);
    run("mission square 20 60");
    EXPECT_TRUE(mission_messages.empty());
    EXPECT_TRUE(logged("depth 1-50 m"));
}
