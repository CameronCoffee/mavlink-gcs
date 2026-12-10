#pragma once

// GoogleTest printers: failures show "accepted" / "timed out" instead of raw enum bytes.
// Declared in namespace gcs so GoogleTest finds them by argument-dependent lookup.
//
// Note on MAVLink structs: they are packed, so a uint16/int32/float field may be misaligned and
// can't be bound to a reference (EXPECT_EQ takes its arguments by const reference). Tests copy such
// fields first, e.g. EXPECT_EQ(+message.seq, 3) - unary plus makes a temporary.

#include "gcs/command.hpp"
#include "gcs/mission.hpp"

#include <ostream>

namespace gcs {

inline void PrintTo(CommandOutcome outcome, std::ostream* output_stream) { *output_stream << to_string(outcome); }

inline void PrintTo(MissionOutcome outcome, std::ostream* output_stream) {
    *output_stream << to_string(MissionResult{outcome, MAV_MISSION_ACCEPTED, ""});
}

}  // namespace gcs
