#pragma once

#include "gcs/vehicle.hpp"
#include "gcs/vehicle_session.hpp"

#include <chrono>
#include <cstddef>
#include <functional>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace gcs {

// End-to-end test of a vehicle: upload a square mission, read it back and verify it, arm
// (retrying until the pre-arm checks pass), run it in AUTO, and check that every item is reached
// and the vehicle ends up disarmed.
//
// How the square is built, when to disarm and how high or deep it must get depend on the kind of
// vehicle (see Vehicle).
//
// Call step() until it returns something other than Running. The clock is injected.
class FlightTest {
public:
    using Clock = VehicleSession::Clock;
    using Log = std::function<void(const std::string&)>;

    enum class Result { Running, Passed, Failed };

    struct Summary {
        std::string height_word = "altitude";  // or "depth"
        int items_reached = 0;
        std::size_t items_total = 0;
        float max_height_m = 0.0F;
        int arm_attempts = 0;
        std::string failure;  // why it failed
    };

    // The telemetry the test judges the vehicle by.
    static std::vector<StreamRequest> streams();

    FlightTest(VehicleSession& session, std::string address, std::chrono::seconds timeout,
               VehicleFactoryGenerator& vehicles, Log log,
               VehicleSession::Now now = Clock::now);

    // The callbacks given to the clients capture this object, so it must not be copied.
    FlightTest(const FlightTest&) = delete;
    FlightTest& operator=(const FlightTest&) = delete;

    Result step(int poll_ms = 50);

    // True if the last step couldn't open the connection: wait before the next one.
    bool retry_later() const { return retry_later_; }

    Summary summary() const;

private:
    enum class Stage { Connecting, WaitingForGps, Uploading, Arming, Starting, Flying, Passed, Failed };

    void watch_vehicle();
    void wait_for_vehicle();
    void upload_when_gps_ready();
    void verify_upload(const MissionResult& uploaded);
    void arm_until_ready();
    void start_mission();
    void check_progress();
    void disarm(const std::string& why);
    void fail(const std::string& why);
    Result result() const;

    VehicleSession& session_;
    VehicleFactoryGenerator& vehicles_;
    std::string address_;
    std::chrono::seconds timeout_;
    Log log_;
    VehicleSession::Now now_;
    Clock::time_point started_;

    Stage stage_ = Stage::Connecting;
    std::string failure_;
    std::vector<MissionItem> mission_;
    std::set<int> reached_;
    std::optional<Clock::time_point> disarmed_at_;
    std::shared_ptr<const Vehicle> vehicle_;  // created when the mission is built
    float max_height_ = 0.0F;
    bool disarm_sent_ = false;
    bool arm_in_flight_ = false;
    bool retry_later_ = false;
    int arm_attempts_ = 0;
    Clock::time_point arming_since_{};
    Clock::time_point next_arm_attempt_{};
    std::string last_text_;
};

}  // namespace gcs
