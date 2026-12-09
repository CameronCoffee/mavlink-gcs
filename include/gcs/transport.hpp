#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

namespace gcs {

// Byte-stream link to a vehicle. Abstract so the MAVLink layer can be unit tested
// with a fake transport, and so TCP can later be swapped for UDP or serial.
class Transport {
public:
    virtual ~Transport() = default;

    // Waits up to timeout_ms for data. Returns bytes read (> 0), 0 on timeout,
    // or -1 if the link failed or was closed.
    virtual std::ptrdiff_t read(std::span<std::uint8_t> buffer, int timeout_ms) = 0;

    // Sends all bytes. Returns false if the link failed.
    virtual bool write(std::span<const std::uint8_t> data) = 0;
};

// A Transport that can be opened and reopened.
class Connection : public Transport {
public:
    virtual bool connect() = 0;  // false if it couldn't; safe to call again
    virtual bool connected() const = 0;
};

}  // namespace gcs
