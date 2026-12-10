#include "gcs/mission_service.hpp"

#include <utility>

namespace gcs {

namespace {

class MissionServiceImpl final : public MissionService {
public:
    MissionServiceImpl(MissionClient& mission_client, Now now)
        : mission_client_(mission_client), now_(std::move(now)) {}

    // The callbacks given to the mission client capture this object, so it must not be copied.
    MissionServiceImpl(const MissionServiceImpl&) = delete;
    MissionServiceImpl& operator=(const MissionServiceImpl&) = delete;

    bool upload_and_verify(std::uint8_t target_system, std::vector<MissionItem> items,
                           Uploaded on_uploaded, Verified on_verified) override;
    bool download(std::uint8_t target_system, MissionClient::DownloadCallback on_done) override;
    bool busy() const override { return mission_client_.busy(); }

private:
    void read_back(std::uint8_t target_system, std::vector<MissionItem> sent, Verified on_verified);

    MissionClient& mission_client_;
    Now now_;
};

bool MissionServiceImpl::upload_and_verify(std::uint8_t target_system,
                                           std::vector<MissionItem> items, Uploaded on_uploaded,
                                           Verified on_verified) {
    return mission_client_.upload(
        target_system, MAV_COMP_ID_AUTOPILOT1, items,
        [this, target_system, items, on_uploaded = std::move(on_uploaded),
         on_verified = std::move(on_verified)](const MissionResult& result) {
            on_uploaded(result);
            if (result.outcome == MissionOutcome::Success) {
                read_back(target_system, items, on_verified);
            }
        },
        now_());
}

void MissionServiceImpl::read_back(std::uint8_t target_system, std::vector<MissionItem> sent,
                                   Verified on_verified) {
    download(target_system,
             [sent = std::move(sent), on_verified = std::move(on_verified)](
                 const MissionResult& result, const std::vector<MissionItem>& items) {
                 Verification verification{result, items.size(), std::nullopt};
                 if (result.outcome == MissionOutcome::Success) {
                     verification.mismatch = mission::compare(sent, items);
                 }
                 on_verified(verification);
             });
}

bool MissionServiceImpl::download(std::uint8_t target_system,
                                  MissionClient::DownloadCallback on_done) {
    return mission_client_.download(target_system, MAV_COMP_ID_AUTOPILOT1, std::move(on_done),
                                    now_());
}

}  // namespace

std::shared_ptr<MissionService> make_mission_service(MissionClient& mission_client,
                                                     MissionService::Now now) {
    return std::make_shared<MissionServiceImpl>(mission_client, std::move(now));
}

}  // namespace gcs
