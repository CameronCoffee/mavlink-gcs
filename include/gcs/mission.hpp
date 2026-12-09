#pragma once

#include "gcs/mavlink.hpp"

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
    std::array<float, 4> params{};
    std::int32_t lat_e7 = 0;
    std::int32_t lon_e7 = 0;
    float alt_m = 0.0F;
    std::uint8_t autocontinue = 1;
};

namespace mission {
MissionItem waypoint(double lat_deg, double lon_deg, float alt_m, float hold_s = 0.0F);
MissionItem takeoff(float alt_m);
MissionItem return_to_launch();

// A square of side_m metres around (lat, lon): ArduPilot home placeholder (item 0),
// takeoff, the four corners, then return to launch.
std::vector<MissionItem> square(double lat_deg, double lon_deg, float side_m, float alt_m);

// The underwater square for ArduSub: home placeholder (item 0), the four corners at depth_m
// below the surface, then surface at the last corner. No takeoff or return-to-launch items.
std::vector<MissionItem> dive_square(double lat_deg, double lon_deg, float side_m, float depth_m);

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

    MissionClient(std::uint8_t system_id, std::uint8_t component_id, mavlink_channel_t channel,
                  Sender sender)
        : MissionClient(system_id, component_id, channel, std::move(sender), Options{}) {}
    MissionClient(std::uint8_t system_id, std::uint8_t component_id, mavlink_channel_t channel,
                  Sender sender, Options options);

    // Return false (and do nothing) if a transfer is already in progress.
    bool upload(std::uint8_t target_system, std::uint8_t target_component,
                std::vector<MissionItem> items, UploadCallback on_done, Clock::time_point now);
    bool download(std::uint8_t target_system, std::uint8_t target_component,
                  DownloadCallback on_done, Clock::time_point now);

    void handle(const mavlink_message_t& msg, Clock::time_point now);
    void tick(Clock::time_point now);
    void cancel();

    bool busy() const { return state_ != State::Idle; }

private:
    enum class State { Idle, Uploading, Downloading };

    void on_request(const mavlink_message_t& msg, std::uint16_t seq, std::uint8_t mission_type,
                    Clock::time_point now);
    void on_ack(const mavlink_mission_ack_t& ack);
    void on_count(const mavlink_mission_count_t& count, Clock::time_point now);
    void on_item(const mavlink_mission_item_int_t& item, Clock::time_point now);

    void send_count();
    void send_item(std::uint16_t seq);
    void send_request_list();
    void send_request(std::uint16_t seq);
    void send_ack(std::uint8_t result);
    void resend_last();
    void arm_timer(Clock::time_point now);
    void finish(MissionResult result);

    std::uint8_t system_id_;
    std::uint8_t component_id_;
    mavlink_channel_t channel_;
    Sender sender_;
    Options options_;

    State state_ = State::Idle;
    std::uint8_t target_system_ = 0;
    std::uint8_t target_component_ = 0;
    std::vector<MissionItem> items_;
    std::optional<std::uint16_t> download_count_;  // set once the vehicle has told us
    std::uint16_t next_seq_ = 0;                   // download: next item we need
    mavlink_message_t last_sent_{};
    int retries_ = 0;
    Clock::time_point deadline_{};
    UploadCallback on_upload_;
    DownloadCallback on_download_;
};

}  // namespace gcs
