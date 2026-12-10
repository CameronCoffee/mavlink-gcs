#include "gcs/plan_executor.hpp"
#include "gcs/vehicle_session.hpp"

#include "fake_vehicle.hpp"

#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <vector>

namespace {

// A session talking to a fake vehicle, so the class under test has real clients behind it.
class PlanExecutorTest : public ::testing::Test {
protected:
    gcs::test::FakeVehicle vehicle;
    const std::shared_ptr<gcs::VehicleSession> session =
        gcs::make_vehicle_session(vehicle, {}, [this] { return vehicle.now; });
    std::vector<std::string> lines;
    const std::shared_ptr<gcs::PlanExecutor> executor = gcs::make_plan_executor(
        session->telemetry(), session->commands(),
        [this](const std::string& line) { lines.push_back(line); }, [this] { return vehicle.now; });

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

TEST_F(PlanExecutorTest, LogsARefusalAndSendsNothing) {
    hear_vehicle();
    executor->execute({.refusal = "not today"});
    run();
    EXPECT_EQ(lines, std::vector<std::string>{"not today"});
    EXPECT_FALSE(session->commands().busy());
}

TEST_F(PlanExecutorTest, QueuesNothingWithoutALink) {
    executor->execute({.steps = {gcs::cmd::arm()}});
    EXPECT_EQ(lines, std::vector<std::string>{"no vehicle link: arm not sent"});
    EXPECT_FALSE(session->commands().busy());
}

TEST_F(PlanExecutorTest, SendsTheStepsAndLogsEachResult) {
    hear_vehicle();
    executor->execute({.steps = {gcs::cmd::arm(), gcs::cmd::disarm()}});
    run();
    EXPECT_EQ(lines, (std::vector<std::string>{"sending arm -> disarm", "arm: accepted",
                                               "disarm: accepted"}));
}

}  // namespace
