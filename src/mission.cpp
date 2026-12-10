#include "gcs/mission.hpp"

#include <cmath>
#include <cstdio>
#include <numbers>
#include <utility>

namespace gcs {

namespace mission {

namespace {

std::int32_t to_e7(double degrees) { return static_cast<std::int32_t>(std::lround(degrees * 1e7)); }

// INT and float variants of a global frame describe the same reference.
std::uint8_t normalise_frame(std::uint8_t frame) {
    switch (frame) {
    case MAV_FRAME_GLOBAL_INT: return MAV_FRAME_GLOBAL;
    case MAV_FRAME_GLOBAL_RELATIVE_ALT_INT: return MAV_FRAME_GLOBAL_RELATIVE_ALT;
    case MAV_FRAME_GLOBAL_TERRAIN_ALT_INT: return MAV_FRAME_GLOBAL_TERRAIN_ALT;
    default: return frame;
    }
}

}  // namespace

MissionItem waypoint(double latitude_deg, double longitude_deg, float altitude_m, float hold_s) {
    MissionItem item;
    item.command = MAV_CMD_NAV_WAYPOINT;
    item.parameters = {hold_s, 0, 0, 0};
    item.latitude_e7 = to_e7(latitude_deg);
    item.longitude_e7 = to_e7(longitude_deg);
    item.altitude_m = altitude_m;
    return item;
}

MissionItem takeoff(float altitude_m) {
    MissionItem item;
    item.command = MAV_CMD_NAV_TAKEOFF;
    item.altitude_m = altitude_m;
    return item;
}

MissionItem return_to_launch() {
    MissionItem item;
    item.command = MAV_CMD_NAV_RETURN_TO_LAUNCH;
    return item;
}

std::vector<MissionItem> square(double latitude_deg, double longitude_deg, float side_m, float altitude_m) {
    constexpr double kMetresPerDegreeLatitude = 111'320.0;
    const double half = side_m / 2.0;
    const double delta_latitude_deg = half / kMetresPerDegreeLatitude;
    const double delta_longitude_deg = half / (kMetresPerDegreeLatitude * std::cos(latitude_deg * std::numbers::pi / 180.0));

    std::vector<MissionItem> items;
    items.push_back(waypoint(latitude_deg, longitude_deg, 0));  // item 0: home, replaced by ArduPilot
    items.push_back(takeoff(altitude_m));
    items.push_back(waypoint(latitude_deg + delta_latitude_deg, longitude_deg - delta_longitude_deg, altitude_m));  // NW
    items.push_back(waypoint(latitude_deg + delta_latitude_deg, longitude_deg + delta_longitude_deg, altitude_m));  // NE
    items.push_back(waypoint(latitude_deg - delta_latitude_deg, longitude_deg + delta_longitude_deg, altitude_m));  // SE
    items.push_back(waypoint(latitude_deg - delta_latitude_deg, longitude_deg - delta_longitude_deg, altitude_m));  // SW
    items.push_back(return_to_launch());
    return items;
}

std::vector<MissionItem> dive_square(double latitude_deg, double longitude_deg, float side_m, float depth_m) {
    // The same corners as square(), with depth as a negative altitude.
    const auto level = square(latitude_deg, longitude_deg, side_m, -depth_m);
    std::vector<MissionItem> items{level[0], level[2], level[3], level[4], level[5]};
    // ArduSub treats NAV_LAND as "come up here": surface under the last corner.
    MissionItem surface = level[5];
    surface.command = MAV_CMD_NAV_LAND;
    surface.altitude_m = 0.0F;
    items.push_back(surface);
    return items;
}

std::optional<std::string> compare(const std::vector<MissionItem>& sent,
                                   const std::vector<MissionItem>& read_back) {
    if (sent.size() != read_back.size()) {
        return "item count " + std::to_string(read_back.size()) + " read back, " +
               std::to_string(sent.size()) + " sent";
    }
    for (std::size_t index = 1; index < sent.size(); ++index) {
        const auto& sent_item = sent[index];
        const auto& read_item = read_back[index];
        bool same = sent_item.command == read_item.command;
        // Return-to-launch has no position: the vehicle may store its frame and
        // coordinates however it likes, so only the command itself is compared.
        if (same && sent_item.command != MAV_CMD_NAV_RETURN_TO_LAUNCH) {
            same = normalise_frame(sent_item.frame) == normalise_frame(read_item.frame) && sent_item.latitude_e7 == read_item.latitude_e7 &&
                   sent_item.longitude_e7 == read_item.longitude_e7 && std::fabs(sent_item.altitude_m - read_item.altitude_m) < 0.01F;
        }
        if (!same) {
            const auto raw = [](const MissionItem& item) {
                return describe(item) + " [frame " + std::to_string(item.frame) + "]";
            };
            return "item " + std::to_string(index) + ": sent " + raw(sent_item) + ", read back " + raw(read_item);
        }
    }
    return std::nullopt;
}

std::string describe(const MissionItem& item) {
    char text[128];
    switch (item.command) {
    case MAV_CMD_NAV_WAYPOINT:
        std::snprintf(text, sizeof text, "WAYPOINT %.6f,%.6f alt %.1f m", item.latitude_e7 / 1e7,
                      item.longitude_e7 / 1e7, item.altitude_m);
        break;
    case MAV_CMD_NAV_TAKEOFF:
        std::snprintf(text, sizeof text, "TAKEOFF alt %.1f m", item.altitude_m);
        break;
    case MAV_CMD_NAV_RETURN_TO_LAUNCH:
        std::snprintf(text, sizeof text, "RETURN_TO_LAUNCH");
        break;
    case MAV_CMD_NAV_LAND:
        std::snprintf(text, sizeof text, "LAND");
        break;
    default:
        std::snprintf(text, sizeof text, "CMD %u %.6f,%.6f alt %.1f m", item.command,
                      item.latitude_e7 / 1e7, item.longitude_e7 / 1e7, item.altitude_m);
        break;
    }
    return text;
}

}  // namespace mission

std::string to_string(const MissionResult& result) {
    std::string text;
    switch (result.outcome) {
    case MissionOutcome::Success: text = "success"; break;
    case MissionOutcome::Rejected:
        text = "rejected by vehicle (MAV_MISSION_RESULT " + std::to_string(result.vehicle_result) + ")";
        break;
    case MissionOutcome::TimedOut: text = "timed out"; break;
    case MissionOutcome::ProtocolError: text = "protocol error"; break;
    case MissionOutcome::Cancelled: text = "cancelled"; break;
    }
    if (!result.detail.empty()) {
        text += ": " + result.detail;
    }
    return text;
}

namespace {

class MissionClientImpl final : public MissionClient {
public:
    MissionClientImpl(std::uint8_t system_id, std::uint8_t component_id, mavlink_channel_t channel,
                      Sender sender, Options options);

    bool upload(std::uint8_t target_system, std::uint8_t target_component,
                std::vector<MissionItem> items, UploadCallback on_done,
                Clock::time_point now) override;
    bool download(std::uint8_t target_system, std::uint8_t target_component,
                  DownloadCallback on_done, Clock::time_point now) override;
    void handle(const mavlink_message_t& message, Clock::time_point now) override;
    void tick(Clock::time_point now) override;
    void cancel() override;
    bool busy() const override { return state_ != State::Idle; }

private:
    enum class State { Idle, Uploading, Downloading };

    void on_request(const mavlink_message_t& message, std::uint16_t sequence_number,
                    std::uint8_t mission_type, Clock::time_point now);
    void on_ack(const mavlink_mission_ack_t& acknowledgement);
    void on_count(const mavlink_mission_count_t& count, Clock::time_point now);
    void on_item(const mavlink_mission_item_int_t& item, Clock::time_point now);

    void send_count();
    void send_item(std::uint16_t sequence_number);
    void send_request_list();
    void send_request(std::uint16_t sequence_number);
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
    std::uint16_t next_sequence_number_ = 0;       // download: next item we need
    mavlink_message_t last_sent_{};
    int retries_ = 0;
    Clock::time_point deadline_{};
    UploadCallback on_upload_;
    DownloadCallback on_download_;
};

}  // namespace

MissionClientImpl::MissionClientImpl(std::uint8_t system_id, std::uint8_t component_id,
                             mavlink_channel_t channel, Sender sender, Options options)
    : system_id_(system_id), component_id_(component_id), channel_(channel),
      sender_(std::move(sender)), options_(options) {}

bool MissionClientImpl::upload(std::uint8_t target_system, std::uint8_t target_component,
                           std::vector<MissionItem> items, UploadCallback on_done,
                           Clock::time_point now) {
    if (busy()) {
        return false;
    }
    state_ = State::Uploading;
    target_system_ = target_system;
    target_component_ = target_component;
    items_ = std::move(items);
    on_upload_ = std::move(on_done);
    retries_ = 0;
    send_count();
    arm_timer(now);
    return true;
}

bool MissionClientImpl::download(std::uint8_t target_system, std::uint8_t target_component,
                             DownloadCallback on_done, Clock::time_point now) {
    if (busy()) {
        return false;
    }
    state_ = State::Downloading;
    target_system_ = target_system;
    target_component_ = target_component;
    items_.clear();
    download_count_.reset();
    next_sequence_number_ = 0;
    on_download_ = std::move(on_done);
    retries_ = 0;
    send_request_list();
    arm_timer(now);
    return true;
}

void MissionClientImpl::handle(const mavlink_message_t& message, Clock::time_point now) {
    if (state_ == State::Idle || message.sysid != target_system_) {
        return;
    }
    switch (message.msgid) {
    case MAVLINK_MSG_ID_MISSION_REQUEST_INT: {
        mavlink_mission_request_int_t request{};
        mavlink_msg_mission_request_int_decode(&message, &request);
        on_request(message, request.seq, request.mission_type, now);
        break;
    }
    case MAVLINK_MSG_ID_MISSION_REQUEST: {  // deprecated float form: answered the same way
        mavlink_mission_request_t request{};
        mavlink_msg_mission_request_decode(&message, &request);
        on_request(message, request.seq, request.mission_type, now);
        break;
    }
    case MAVLINK_MSG_ID_MISSION_ACK: {
        mavlink_mission_ack_t acknowledgement{};
        mavlink_msg_mission_ack_decode(&message, &acknowledgement);
        if (acknowledgement.mission_type == MAV_MISSION_TYPE_MISSION) {
            on_ack(acknowledgement);
        }
        break;
    }
    case MAVLINK_MSG_ID_MISSION_COUNT: {
        mavlink_mission_count_t mission_count{};
        mavlink_msg_mission_count_decode(&message, &mission_count);
        if (mission_count.mission_type == MAV_MISSION_TYPE_MISSION) {
            on_count(mission_count, now);
        }
        break;
    }
    case MAVLINK_MSG_ID_MISSION_ITEM_INT: {
        mavlink_mission_item_int_t item{};
        mavlink_msg_mission_item_int_decode(&message, &item);
        if (item.mission_type == MAV_MISSION_TYPE_MISSION) {
            on_item(item, now);
        }
        break;
    }
    default:
        break;
    }
}

void MissionClientImpl::on_request(const mavlink_message_t& /*message*/, std::uint16_t sequence_number,
                               std::uint8_t mission_type, Clock::time_point now) {
    if (state_ != State::Uploading || mission_type != MAV_MISSION_TYPE_MISSION) {
        return;
    }
    if (sequence_number >= items_.size()) {
        send_ack(MAV_MISSION_INVALID_SEQUENCE);
        finish({MissionOutcome::ProtocolError, MAV_MISSION_INVALID_SEQUENCE,
                "vehicle requested item " + std::to_string(sequence_number) + " of " +
                    std::to_string(items_.size())});
        return;
    }
    send_item(sequence_number);
    retries_ = 0;
    arm_timer(now);
}

void MissionClientImpl::on_ack(const mavlink_mission_ack_t& acknowledgement) {
    if (state_ != State::Uploading) {
        return;
    }
    if (acknowledgement.type == MAV_MISSION_ACCEPTED) {
        finish({MissionOutcome::Success, acknowledgement.type,
                std::to_string(items_.size()) + " items accepted"});
    } else {
        finish({MissionOutcome::Rejected, acknowledgement.type, ""});
    }
}

void MissionClientImpl::on_count(const mavlink_mission_count_t& count, Clock::time_point now) {
    if (state_ != State::Downloading || download_count_) {
        return;  // a repeated COUNT (our REQUEST_LIST was resent) is ignored
    }
    download_count_ = count.count;
    items_.assign(count.count, MissionItem{});
    if (count.count == 0) {
        send_ack(MAV_MISSION_ACCEPTED);
        finish({MissionOutcome::Success, MAV_MISSION_ACCEPTED, "vehicle has no mission"});
        return;
    }
    next_sequence_number_ = 0;
    send_request(next_sequence_number_);
    retries_ = 0;
    arm_timer(now);
}

void MissionClientImpl::on_item(const mavlink_mission_item_int_t& received_item, Clock::time_point now) {
    if (state_ != State::Downloading || !download_count_ || received_item.seq != next_sequence_number_) {
        return;  // duplicate or unexpected item: our timer re-requests what we need
    }
    MissionItem& item = items_[next_sequence_number_];
    item.command = received_item.command;
    item.frame = received_item.frame;
    item.parameters = {received_item.param1, received_item.param2, received_item.param3, received_item.param4};
    item.latitude_e7 = received_item.x;
    item.longitude_e7 = received_item.y;
    item.altitude_m = received_item.z;
    item.autocontinue = received_item.autocontinue;

    ++next_sequence_number_;
    retries_ = 0;
    if (next_sequence_number_ == *download_count_) {
        send_ack(MAV_MISSION_ACCEPTED);
        finish({MissionOutcome::Success, MAV_MISSION_ACCEPTED,
                std::to_string(items_.size()) + " items read"});
        return;
    }
    send_request(next_sequence_number_);
    arm_timer(now);
}

void MissionClientImpl::tick(Clock::time_point now) {
    if (state_ == State::Idle || now < deadline_) {
        return;
    }
    if (retries_ >= options_.max_retries) {
        finish({MissionOutcome::TimedOut, MAV_MISSION_ACCEPTED,
                state_ == State::Uploading ? "no response from vehicle during upload"
                                           : "no response from vehicle during download"});
        return;
    }
    ++retries_;
    resend_last();
    arm_timer(now);
}

void MissionClientImpl::cancel() {
    if (state_ == State::Idle) {
        return;
    }
    if (state_ == State::Uploading) {
        // Tell the vehicle we're abandoning the transfer so it stops waiting for items.
        send_ack(MAV_MISSION_OPERATION_CANCELLED);
    }
    finish({MissionOutcome::Cancelled, MAV_MISSION_OPERATION_CANCELLED, ""});
}

void MissionClientImpl::send_count() {
    mavlink_mission_count_t mission_count{};
    mission_count.target_system = target_system_;
    mission_count.target_component = target_component_;
    mission_count.count = static_cast<std::uint16_t>(items_.size());
    mission_count.mission_type = MAV_MISSION_TYPE_MISSION;
    mavlink_msg_mission_count_encode_chan(system_id_, component_id_, channel_, &last_sent_, &mission_count);
    sender_(last_sent_);
}

void MissionClientImpl::send_item(std::uint16_t sequence_number) {
    const MissionItem& item = items_[sequence_number];
    mavlink_mission_item_int_t wire_item{};
    wire_item.target_system = target_system_;
    wire_item.target_component = target_component_;
    wire_item.seq = sequence_number;
    wire_item.frame = item.frame;
    wire_item.command = item.command;
    wire_item.current = 0;
    wire_item.autocontinue = item.autocontinue;
    wire_item.param1 = item.parameters[0];
    wire_item.param2 = item.parameters[1];
    wire_item.param3 = item.parameters[2];
    wire_item.param4 = item.parameters[3];
    wire_item.x = item.latitude_e7;
    wire_item.y = item.longitude_e7;
    wire_item.z = item.altitude_m;
    wire_item.mission_type = MAV_MISSION_TYPE_MISSION;
    mavlink_msg_mission_item_int_encode_chan(system_id_, component_id_, channel_, &last_sent_, &wire_item);
    sender_(last_sent_);
}

void MissionClientImpl::send_request_list() {
    mavlink_mission_request_list_t request{};
    request.target_system = target_system_;
    request.target_component = target_component_;
    request.mission_type = MAV_MISSION_TYPE_MISSION;
    mavlink_msg_mission_request_list_encode_chan(system_id_, component_id_, channel_, &last_sent_, &request);
    sender_(last_sent_);
}

void MissionClientImpl::send_request(std::uint16_t sequence_number) {
    mavlink_mission_request_int_t request{};
    request.target_system = target_system_;
    request.target_component = target_component_;
    request.seq = sequence_number;
    request.mission_type = MAV_MISSION_TYPE_MISSION;
    mavlink_msg_mission_request_int_encode_chan(system_id_, component_id_, channel_, &last_sent_, &request);
    sender_(last_sent_);
}

void MissionClientImpl::send_ack(std::uint8_t result) {
    mavlink_mission_ack_t acknowledgement{};
    acknowledgement.target_system = target_system_;
    acknowledgement.target_component = target_component_;
    acknowledgement.type = result;
    acknowledgement.mission_type = MAV_MISSION_TYPE_MISSION;
    mavlink_message_t message{};
    mavlink_msg_mission_ack_encode_chan(system_id_, component_id_, channel_, &message, &acknowledgement);
    sender_(message);
}

void MissionClientImpl::resend_last() {
    // Resend the exact same packet. Its sequence number is reused; receivers don't require
    // MAVLink sequence numbers to be unique, they only use them for loss statistics.
    sender_(last_sent_);
}

void MissionClientImpl::arm_timer(Clock::time_point now) { deadline_ = now + options_.timeout; }

void MissionClientImpl::finish(MissionResult result) {
    const State finished = state_;
    state_ = State::Idle;
    auto upload_callback = std::move(on_upload_);
    auto download_callback = std::move(on_download_);
    on_upload_ = nullptr;
    on_download_ = nullptr;
    if (finished == State::Uploading && upload_callback) {
        upload_callback(result);
    } else if (finished == State::Downloading && download_callback) {
        download_callback(result, items_);
    }
}

std::shared_ptr<MissionClient> make_mission_client(std::uint8_t system_id, std::uint8_t component_id,
                                                   mavlink_channel_t channel,
                                                   MissionClient::Sender sender,
                                                   MissionClient::Options options) {
    return std::make_shared<MissionClientImpl>(system_id, component_id, channel, std::move(sender),
                                               options);
}

}  // namespace gcs
