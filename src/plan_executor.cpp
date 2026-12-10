#include "gcs/plan_executor.hpp"

#include <utility>

namespace gcs {

namespace {

class PlanExecutorImpl final : public PlanExecutor {
public:
    PlanExecutorImpl(const Telemetry& telemetry, CommandClient& command_client, Log log, Now now)
        : telemetry_(telemetry), command_client_(command_client), log_(std::move(log)),
          now_(std::move(now)) {}

    // The callbacks given to the command client capture this object, so it must not be copied.
    PlanExecutorImpl(const PlanExecutorImpl&) = delete;
    PlanExecutorImpl& operator=(const PlanExecutorImpl&) = delete;

    void execute(Plan plan) override;

private:
    void report(const CommandResult& result) const;

    const Telemetry& telemetry_;
    CommandClient& command_client_;
    Log log_;
    Now now_;
};

// Steps that depend on each other go as one sequence: CommandClient cancels the rest if a step
// fails (no arming after a failed mode change).
void PlanExecutorImpl::execute(Plan plan) {
    if (!plan.refusal.empty()) {
        log_(plan.refusal);
        return;
    }
    std::string labels;
    for (const auto& step : plan.steps) {
        labels += (labels.empty() ? "" : " -> ") + step.label;
    }
    const auto now = now_();
    const auto target = telemetry_.target_system();
    if (!target || !telemetry_.link_ok(now)) {
        log_("no vehicle link: " + labels + " not sent");
        return;
    }
    log_("sending " + labels);
    command_client_.submit_sequence(*target, MAV_COMP_ID_AUTOPILOT1, std::move(plan.steps),
                                    [this](const CommandResult& result) { report(result); }, now);
}

void PlanExecutorImpl::report(const CommandResult& result) const {
    std::string text = result.command.label + ": " + to_string(result.outcome);
    if (result.attempts > 1) {
        text += " (" + std::to_string(result.attempts) + " attempts)";
    }
    log_(text);
}

}  // namespace

std::shared_ptr<PlanExecutor> make_plan_executor(const Telemetry& telemetry,
                                                 CommandClient& command_client,
                                                 PlanExecutor::Log log, PlanExecutor::Now now) {
    return std::make_shared<PlanExecutorImpl>(telemetry, command_client, std::move(log),
                                              std::move(now));
}

}  // namespace gcs
