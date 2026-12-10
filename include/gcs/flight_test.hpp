#pragma once

#include "gcs/vehicle.hpp"
#include "gcs/vehicle_session.hpp"

#include <chrono>
#include <cstddef>
#include <functional>
#include <memory>
#include <optional>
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

    virtual ~FlightTest() = default;

    virtual Result step(int poll_ms = 50) = 0;

    // True if the last step couldn't open the connection: wait before the next one.
    virtual bool retry_later() const = 0;

    virtual Summary summary() const = 0;
};

// The telemetry the test judges the vehicle by.
std::vector<StreamRequest> flight_test_streams();

std::shared_ptr<FlightTest> make_flight_test(
    VehicleSession& session, std::string address, std::chrono::seconds timeout,
    VehicleRegistry& vehicles, FlightTest::Log log,
    VehicleSession::Now now = FlightTest::Clock::now);

}  // namespace gcs
