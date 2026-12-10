#pragma once

#include "gcs/command.hpp"
#include "gcs/telemetry.hpp"
#include "gcs/vehicle.hpp"

#include <chrono>
#include <functional>
#include <memory>
#include <string>

namespace gcs {

// Carries out a Plan: logs why it was refused, or sends its steps to the vehicle and logs each
// result. Nothing is queued without a live link.
class PlanExecutor {
public:
    using Clock = std::chrono::steady_clock;
    using Log = std::function<void(const std::string&)>;
    using Now = std::function<Clock::time_point()>;

    virtual ~PlanExecutor() = default;

    virtual void execute(Plan plan) = 0;
};

std::shared_ptr<PlanExecutor> make_plan_executor(const Telemetry& telemetry,
                                                 CommandClient& command_client,
                                                 PlanExecutor::Log log,
                                                 PlanExecutor::Now now = PlanExecutor::Clock::now);

}  // namespace gcs
