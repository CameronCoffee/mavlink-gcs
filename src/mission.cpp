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

MissionItem waypoint(double lat_deg, double lon_deg, float alt_m, float hold_s) {
    MissionItem item;
    item.command = MAV_CMD_NAV_WAYPOINT;
    item.params = {hold_s, 0, 0, 0};
    item.lat_e7 = to_e7(lat_deg);
    item.lon_e7 = to_e7(lon_deg);
    item.alt_m = alt_m;
    return item;
}

MissionItem takeoff(float alt_m) {
    MissionItem item;
    item.command = MAV_CMD_NAV_TAKEOFF;
    item.alt_m = alt_m;
    return item;
}

MissionItem return_to_launch() {
    MissionItem item;
    item.command = MAV_CMD_NAV_RETURN_TO_LAUNCH;
    return item;
}

std::vector<MissionItem> square(double lat_deg, double lon_deg, float side_m, float alt_m) {
    constexpr double kMetresPerDegreeLat = 111'320.0;
    const double half = side_m / 2.0;
    const double dlat = half / kMetresPerDegreeLat;
    const double dlon = half / (kMetresPerDegreeLat * std::cos(lat_deg * std::numbers::pi / 180.0));

    std::vector<MissionItem> items;
    items.push_back(waypoint(lat_deg, lon_deg, 0));  // item 0: home, replaced by ArduPilot
    items.push_back(takeoff(alt_m));
    items.push_back(waypoint(lat_deg + dlat, lon_deg - dlon, alt_m));  // NW
    items.push_back(waypoint(lat_deg + dlat, lon_deg + dlon, alt_m));  // NE
    items.push_back(waypoint(lat_deg - dlat, lon_deg + dlon, alt_m));  // SE
    items.push_back(waypoint(lat_deg - dlat, lon_deg - dlon, alt_m));  // SW
    items.push_back(return_to_launch());
    return items;
}

std::vector<MissionItem> dive_square(double lat_deg, double lon_deg, float side_m, float depth_m) {
    // The same corners as square(), with depth as a negative altitude.
    const auto level = square(lat_deg, lon_deg, side_m, -depth_m);
    std::vector<MissionItem> items{level[0], level[2], level[3], level[4], level[5]};
    // ArduSub treats NAV_LAND as "come up here": surface under the last corner.
    MissionItem surface = level[5];
    surface.command = MAV_CMD_NAV_LAND;
    surface.alt_m = 0.0F;
    items.push_back(surface);
    return items;
}

std::optional<std::string> compare(const std::vector<MissionItem>& sent,
                                   const std::vector<MissionItem>& read_back) {
    if (sent.size() != read_back.size()) {
        return "item count " + std::to_string(read_back.size()) + " read back, " +
               std::to_string(sent.size()) + " sent";
    }
    for (std::size_t i = 1; i < sent.size(); ++i) {
        const auto& a = sent[i];
        const auto& b = read_back[i];
        bool same = a.command == b.command;
        // Return-to-launch has no position: the vehicle may store its frame and
        // coordinates however it likes, so only the command itself is compared.
        if (same && a.command != MAV_CMD_NAV_RETURN_TO_LAUNCH) {
            same = normalise_frame(a.frame) == normalise_frame(b.frame) && a.lat_e7 == b.lat_e7 &&
                   a.lon_e7 == b.lon_e7 && std::fabs(a.alt_m - b.alt_m) < 0.01F;
        }
        if (!same) {
            const auto raw = [](const MissionItem& m) {
                return describe(m) + " [frame " + std::to_string(m.frame) + "]";
            };
            return "item " + std::to_string(i) + ": sent " + raw(a) + ", read back " + raw(b);
        }
    }
    return std::nullopt;
}

std::string describe(const MissionItem& item) {
    char text[128];
    switch (item.command) {
    case MAV_CMD_NAV_WAYPOINT:
        std::snprintf(text, sizeof text, "WAYPOINT %.6f,%.6f alt %.1f m", item.lat_e7 / 1e7,
                      item.lon_e7 / 1e7, item.alt_m);
        break;
    case MAV_CMD_NAV_TAKEOFF:
        std::snprintf(text, sizeof text, "TAKEOFF alt %.1f m", item.alt_m);
        break;
    case MAV_CMD_NAV_RETURN_TO_LAUNCH:
        std::snprintf(text, sizeof text, "RETURN_TO_LAUNCH");
        break;
    case MAV_CMD_NAV_LAND:
        std::snprintf(text, sizeof text, "LAND");
        break;
    default:
        std::snprintf(text, sizeof text, "CMD %u %.6f,%.6f alt %.1f m", item.command,
                      item.lat_e7 / 1e7, item.lon_e7 / 1e7, item.alt_m);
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

MissionClient::MissionClient(std::uint8_t system_id, std::uint8_t component_id,
                             mavlink_channel_t channel, Sender sender, Options options)
    : system_id_(system_id), component_id_(component_id), channel_(channel),
      sender_(std::move(sender)), options_(options) {}

bool MissionClient::upload(std::uint8_t target_system, std::uint8_t target_component,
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

bool MissionClient::download(std::uint8_t target_system, std::uint8_t target_component,
                             DownloadCallback on_done, Clock::time_point now) {
    if (busy()) {
        return false;
    }
    state_ = State::Downloading;
    target_system_ = target_system;
    target_component_ = target_component;
    items_.clear();
    download_count_.reset();
    next_seq_ = 0;
    on_download_ = std::move(on_done);
    retries_ = 0;
    send_request_list();
    arm_timer(now);
    return true;
}

void MissionClient::handle(const mavlink_message_t& msg, Clock::time_point now) {
    if (state_ == State::Idle || msg.sysid != target_system_) {
        return;
    }
    switch (msg.msgid) {
    case MAVLINK_MSG_ID_MISSION_REQUEST_INT: {
        mavlink_mission_request_int_t r{};
        mavlink_msg_mission_request_int_decode(&msg, &r);
        on_request(msg, r.seq, r.mission_type, now);
        break;
    }
    case MAVLINK_MSG_ID_MISSION_REQUEST: {  // deprecated float form: answered the same way
        mavlink_mission_request_t r{};
        mavlink_msg_mission_request_decode(&msg, &r);
        on_request(msg, r.seq, r.mission_type, now);
        break;
    }
    case MAVLINK_MSG_ID_MISSION_ACK: {
        mavlink_mission_ack_t ack{};
        mavlink_msg_mission_ack_decode(&msg, &ack);
        if (ack.mission_type == MAV_MISSION_TYPE_MISSION) {
            on_ack(ack);
        }
        break;
    }
    case MAVLINK_MSG_ID_MISSION_COUNT: {
        mavlink_mission_count_t c{};
        mavlink_msg_mission_count_decode(&msg, &c);
        if (c.mission_type == MAV_MISSION_TYPE_MISSION) {
            on_count(c, now);
        }
        break;
    }
    case MAVLINK_MSG_ID_MISSION_ITEM_INT: {
        mavlink_mission_item_int_t item{};
        mavlink_msg_mission_item_int_decode(&msg, &item);
        if (item.mission_type == MAV_MISSION_TYPE_MISSION) {
            on_item(item, now);
        }
        break;
    }
    default:
        break;
    }
}

void MissionClient::on_request(const mavlink_message_t& /*msg*/, std::uint16_t seq,
                               std::uint8_t mission_type, Clock::time_point now) {
    if (state_ != State::Uploading || mission_type != MAV_MISSION_TYPE_MISSION) {
        return;
    }
    if (seq >= items_.size()) {
        send_ack(MAV_MISSION_INVALID_SEQUENCE);
        finish({MissionOutcome::ProtocolError, MAV_MISSION_INVALID_SEQUENCE,
                "vehicle requested item " + std::to_string(seq) + " of " +
                    std::to_string(items_.size())});
        return;
    }
    send_item(seq);
    retries_ = 0;
    arm_timer(now);
}

void MissionClient::on_ack(const mavlink_mission_ack_t& ack) {
    if (state_ != State::Uploading) {
        return;
    }
    if (ack.type == MAV_MISSION_ACCEPTED) {
        finish({MissionOutcome::Success, ack.type,
                std::to_string(items_.size()) + " items accepted"});
    } else {
        finish({MissionOutcome::Rejected, ack.type, ""});
    }
}

void MissionClient::on_count(const mavlink_mission_count_t& count, Clock::time_point now) {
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
    next_seq_ = 0;
    send_request(next_seq_);
    retries_ = 0;
    arm_timer(now);
}

void MissionClient::on_item(const mavlink_mission_item_int_t& in, Clock::time_point now) {
    if (state_ != State::Downloading || !download_count_ || in.seq != next_seq_) {
        return;  // duplicate or unexpected item: our timer re-requests what we need
    }
    MissionItem& item = items_[next_seq_];
    item.command = in.command;
    item.frame = in.frame;
    item.params = {in.param1, in.param2, in.param3, in.param4};
    item.lat_e7 = in.x;
    item.lon_e7 = in.y;
    item.alt_m = in.z;
    item.autocontinue = in.autocontinue;

    ++next_seq_;
    retries_ = 0;
    if (next_seq_ == *download_count_) {
        send_ack(MAV_MISSION_ACCEPTED);
        finish({MissionOutcome::Success, MAV_MISSION_ACCEPTED,
                std::to_string(items_.size()) + " items read"});
        return;
    }
    send_request(next_seq_);
    arm_timer(now);
}

void MissionClient::tick(Clock::time_point now) {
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

void MissionClient::cancel() {
    if (state_ == State::Idle) {
        return;
    }
    if (state_ == State::Uploading) {
        // Tell the vehicle we're abandoning the transfer so it stops waiting for items.
        send_ack(MAV_MISSION_OPERATION_CANCELLED);
    }
    finish({MissionOutcome::Cancelled, MAV_MISSION_OPERATION_CANCELLED, ""});
}

void MissionClient::send_count() {
    mavlink_mission_count_t c{};
    c.target_system = target_system_;
    c.target_component = target_component_;
    c.count = static_cast<std::uint16_t>(items_.size());
    c.mission_type = MAV_MISSION_TYPE_MISSION;
    mavlink_msg_mission_count_encode_chan(system_id_, component_id_, channel_, &last_sent_, &c);
    sender_(last_sent_);
}

void MissionClient::send_item(std::uint16_t seq) {
    const MissionItem& item = items_[seq];
    mavlink_mission_item_int_t m{};
    m.target_system = target_system_;
    m.target_component = target_component_;
    m.seq = seq;
    m.frame = item.frame;
    m.command = item.command;
    m.current = 0;
    m.autocontinue = item.autocontinue;
    m.param1 = item.params[0];
    m.param2 = item.params[1];
    m.param3 = item.params[2];
    m.param4 = item.params[3];
    m.x = item.lat_e7;
    m.y = item.lon_e7;
    m.z = item.alt_m;
    m.mission_type = MAV_MISSION_TYPE_MISSION;
    mavlink_msg_mission_item_int_encode_chan(system_id_, component_id_, channel_, &last_sent_, &m);
    sender_(last_sent_);
}

void MissionClient::send_request_list() {
    mavlink_mission_request_list_t r{};
    r.target_system = target_system_;
    r.target_component = target_component_;
    r.mission_type = MAV_MISSION_TYPE_MISSION;
    mavlink_msg_mission_request_list_encode_chan(system_id_, component_id_, channel_, &last_sent_, &r);
    sender_(last_sent_);
}

void MissionClient::send_request(std::uint16_t seq) {
    mavlink_mission_request_int_t r{};
    r.target_system = target_system_;
    r.target_component = target_component_;
    r.seq = seq;
    r.mission_type = MAV_MISSION_TYPE_MISSION;
    mavlink_msg_mission_request_int_encode_chan(system_id_, component_id_, channel_, &last_sent_, &r);
    sender_(last_sent_);
}

void MissionClient::send_ack(std::uint8_t result) {
    mavlink_mission_ack_t a{};
    a.target_system = target_system_;
    a.target_component = target_component_;
    a.type = result;
    a.mission_type = MAV_MISSION_TYPE_MISSION;
    mavlink_message_t msg{};
    mavlink_msg_mission_ack_encode_chan(system_id_, component_id_, channel_, &msg, &a);
    sender_(msg);
}

void MissionClient::resend_last() {
    // Resend the exact same packet. Its sequence number is reused; receivers don't require
    // MAVLink sequence numbers to be unique, they only use them for loss statistics.
    sender_(last_sent_);
}

void MissionClient::arm_timer(Clock::time_point now) { deadline_ = now + options_.timeout; }

void MissionClient::finish(MissionResult result) {
    const State finished = state_;
    state_ = State::Idle;
    auto upload_cb = std::move(on_upload_);
    auto download_cb = std::move(on_download_);
    on_upload_ = nullptr;
    on_download_ = nullptr;
    if (finished == State::Uploading && upload_cb) {
        upload_cb(result);
    } else if (finished == State::Downloading && download_cb) {
        download_cb(result, items_);
    }
}

}  // namespace gcs
