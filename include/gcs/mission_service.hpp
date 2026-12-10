#pragma once

#include "gcs/mission.hpp"

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace gcs {

// Whole mission jobs, built on the transfers of MissionClient.
class MissionService {
public:
    using Clock = std::chrono::steady_clock;
    using Now = std::function<Clock::time_point()>;

    // The result of reading an uploaded mission back.
    struct Verification {
        MissionResult read_back;
        std::size_t item_count = 0;           // items the vehicle returned
        std::optional<std::string> mismatch;  // the first difference from what was sent
    };

    using Uploaded = std::function<void(const MissionResult&)>;
    using Verified = std::function<void(const Verification&)>;

    virtual ~MissionService() = default;

    // Uploads the mission, then reads it back and compares it with what was sent. on_verified is
    // only called if the upload succeeded. Both return false (and do nothing) if a transfer is
    // already in progress.
    virtual bool upload_and_verify(std::uint8_t target_system, std::vector<MissionItem> items,
                                   Uploaded on_uploaded, Verified on_verified) = 0;
    virtual bool download(std::uint8_t target_system,
                          MissionClient::DownloadCallback on_done) = 0;

    virtual bool busy() const = 0;
};

std::shared_ptr<MissionService> make_mission_service(
    MissionClient& mission_client, MissionService::Now now = MissionService::Clock::now);

}  // namespace gcs
