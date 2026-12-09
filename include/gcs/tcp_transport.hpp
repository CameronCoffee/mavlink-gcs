#pragma once

#include "gcs/transport.hpp"

#include <cstdint>
#include <string>

namespace gcs {

// TCP client transport (POSIX sockets). ArduPilot SITL serves MAVLink on TCP 5760.
class TcpTransport final : public Connection {
public:
    TcpTransport(std::string host, std::uint16_t port);
    ~TcpTransport() override;

    TcpTransport(const TcpTransport&) = delete;
    TcpTransport& operator=(const TcpTransport&) = delete;

    bool connect() override;
    void close();
    bool connected() const override { return fd_ >= 0; }

    std::ptrdiff_t read(std::span<std::uint8_t> buffer, int timeout_ms) override;
    bool write(std::span<const std::uint8_t> data) override;

private:
    std::string host_;
    std::uint16_t port_;
    int fd_ = -1;
};

}  // namespace gcs
