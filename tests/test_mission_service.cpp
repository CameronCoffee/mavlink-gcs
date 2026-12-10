#include "gcs/mission_service.hpp"
#include "gcs/vehicle_session.hpp"

#include "fake_vehicle.hpp"

#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <vector>

namespace {

// A session talking to a fake vehicle, so the class under test has real clients behind it.
class MissionServiceTest : public ::testing::Test {
protected:
    gcs::test::FakeVehicle vehicle;
    const std::shared_ptr<gcs::VehicleSession> session =
        gcs::make_vehicle_session(vehicle, {}, [this] { return vehicle.now; });
    const std::shared_ptr<gcs::MissionService> missions =
        gcs::make_mission_service(session->missions(), [this] { return vehicle.now; });
    const std::vector<gcs::MissionItem> items = gcs::mission::square(-37.87, 144.95, 40, 15);
    std::vector<gcs::MissionResult> uploads;
    std::vector<gcs::MissionService::Verification> verifications;

    bool upload() {
        return missions->upload_and_verify(
            1, items, [this](const gcs::MissionResult& result) { uploads.push_back(result); },
            [this](const gcs::MissionService::Verification& verification) {
                verifications.push_back(verification);
            });
    }

    void hear_vehicle() {
        vehicle.heartbeat();
        session->step();
    }

    void run() {
        for (int pass = 0; pass < 20; ++pass) {
            session->step();
        }
    }
};

TEST_F(MissionServiceTest, UploadsThenReadsBackAndCompares) {
    hear_vehicle();
    EXPECT_TRUE(upload());
    run();
    ASSERT_EQ(uploads.size(), 1U);
    ASSERT_EQ(verifications.size(), 1U);
    EXPECT_EQ(verifications[0].read_back.outcome, gcs::MissionOutcome::Success);
    EXPECT_EQ(verifications[0].item_count, items.size());
    EXPECT_FALSE(verifications[0].mismatch.has_value());
}

TEST_F(MissionServiceTest, DoesNotReadBackARejectedUpload) {
    vehicle.reject_upload = true;
    hear_vehicle();
    upload();
    run();
    ASSERT_EQ(uploads.size(), 1U);
    EXPECT_EQ(uploads[0].outcome, gcs::MissionOutcome::Rejected);
    EXPECT_TRUE(verifications.empty());
}

TEST_F(MissionServiceTest, RefusesASecondTransferWhileBusy) {
    hear_vehicle();
    EXPECT_TRUE(upload());
    EXPECT_TRUE(missions->busy());
    EXPECT_FALSE(upload());
}

}  // namespace
