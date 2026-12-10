#pragma once

#include "gcs/transport.hpp"

#include <memory>
#include <cstdint>
#include <string>

namespace gcs {

// TCP client transport (POSIX sockets). ArduPilot SITL serves MAVLink on TCP 5760.
std::shared_ptr<Connection> make_tcp_connection(std::string host, std::uint16_t port);

}  // namespace gcs
