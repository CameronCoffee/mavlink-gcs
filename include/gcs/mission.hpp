#pragma once

#include "gcs/mavlink.hpp"

#include <memory>
#include <array>
#include <chrono>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

namespace gcs {

// One mission item, as carried by MISSION_ITEM_INT (lat/lon in degrees * 1e7).
struct MissionItem {
    std::uint16_t command = MAV_CMD_NAV_WAYPOINT;
    std::uint8_t frame = MAV_FRAME_GLOBAL_RELATIVE_ALT_INT;
    std::array<float, 4> parameters{};
    std::int32_t latitude_e7 = 0;
    std::int32_t longitude_e7 = 0;
    float altitude_m = 0.0F;
    std::uint8_t autocontinue = 1;
};

namespace mission {
MissionItem waypoint(double latitude_deg, double longitude_deg, float altitude_m, float hold_s = 0.0F);
MissionItem takeoff(float altitude_m);
MissionItem return_to_launch();

// A square of side_m metres around (lat, lon): ArduPilot home placeholder (item 0),
// takeoff, the four corners, then return to launch.
std::vector<MissionItem> square(double latitude_deg, double longitude_deg, float side_m, float altitude_m);

// The underwater square for ArduSub: home placeholder (item 0), the four corners at depth_m
// below the surface, then surface at the last corner. No takeoff or return-to-launch items.
std::vector<MissionItem> dive_square(double latitude_deg, double longitude_deg, float side_m, float depth_m);

// Compares an uploaded mission with one read back from the vehicle. Item 0 is skipped
// (ArduPilot replaces it with the actual home position) and INT/non-INT frames are treated
// as equal. Returns a description of the first difference, or nullopt if they match.
std::optional<std::string> compare(const std::vector<MissionItem>& sent,
                                   const std::vector<MissionItem>& read_back);

std::string describe(const MissionItem& item);
}  // namespace mission

enum class MissionOutcome { Success, Rejected, TimedOut, ProtocolError, Cancelled };

struct MissionResult {
    MissionOutcome outcome = MissionOutcome::TimedOut;
    std::uint8_t vehicle_result = MAV_MISSION_ACCEPTED;  // MAV_MISSION_RESULT when Rejected
    std::string detail;
};

std::string to_string(const MissionResult& result);

// Client side of the MAVLink mission protocol (mission_type MISSION), upload and download.
//
// Upload:    GCS MISSION_COUNT -> vehicle MISSION_REQUEST_INT(seq) -> GCS MISSION_ITEM_INT(seq)
//            ... repeated for each seq the vehicle asks for ... -> vehicle MISSION_ACK
// Download:  GCS MISSION_REQUEST_LIST -> vehicle MISSION_COUNT -> GCS MISSION_REQUEST_INT(seq)
//            -> vehicle MISSION_ITEM_INT(seq) ... -> GCS MISSION_ACK
//
// The vehicle drives an upload, so repeated or out-of-order requests are answered as asked.
// If the other side goes quiet for `timeout`, the last message is resent, up to `max_retries`.
// No I/O: messages go out through the Sender, and time is passed in.
class MissionClient {
public:
    using Clock = std::chrono::steady_clock;
    using Sender = std::function<bool(const mavlink_message_t&)>;
    using UploadCallback = std::function<void(const MissionResult&)>;
    using DownloadCallback = std::function<void(const MissionResult&, const std::vector<MissionItem>&)>;

    struct Options {
        std::chrono::milliseconds timeout{1500};
        int max_retries = 4;
    };

    virtual ~MissionClient() = default;

    // Return false (and do nothing) if a transfer is already in progress.
    virtual bool upload(std::uint8_t target_system, std::uint8_t target_component,
                        std::vector<MissionItem> items, UploadCallback on_done,
                        Clock::time_point now) = 0;
    virtual bool download(std::uint8_t target_system, std::uint8_t target_component,
                          DownloadCallback on_done, Clock::time_point now) = 0;

    virtual void handle(const mavlink_message_t& message, Clock::time_point now) = 0;
    virtual void tick(Clock::time_point now) = 0;
    virtual void cancel() = 0;

    virtual bool busy() const = 0;
};

std::shared_ptr<MissionClient> make_mission_client(std::uint8_t system_id, std::uint8_t component_id,
                                                   mavlink_channel_t channel,
                                                   MissionClient::Sender sender,
                                                   MissionClient::Options options = {});

}  // namespace gcs
