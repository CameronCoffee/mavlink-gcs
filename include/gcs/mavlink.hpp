#pragma once

// Single include point for the generated MAVLink headers.
// The ardupilotmega dialect includes the common message set plus ArduPilot's own
// messages, so ArduPilot-specific packets frame correctly instead of failing CRC checks.
#include <ardupilotmega/mavlink.h>
