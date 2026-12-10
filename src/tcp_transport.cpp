#include "gcs/tcp_transport.hpp"

#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <utility>

namespace gcs {

namespace {

class TcpTransportImpl final : public Connection {
public:
    TcpTransportImpl(std::string host, std::uint16_t port);
    ~TcpTransportImpl() override;

    TcpTransportImpl(const TcpTransportImpl&) = delete;
    TcpTransportImpl& operator=(const TcpTransportImpl&) = delete;

    bool connect() override;
    bool connected() const override { return socket_descriptor_ >= 0; }
    std::ptrdiff_t read(std::span<std::uint8_t> buffer, int timeout_ms) override;
    bool write(std::span<const std::uint8_t> data) override;

private:
    void close();

    std::string host_;
    std::uint16_t port_;
    int socket_descriptor_ = -1;
};

}  // namespace

TcpTransportImpl::TcpTransportImpl(std::string host, std::uint16_t port)
    : host_(std::move(host)), port_(port) {}

TcpTransportImpl::~TcpTransportImpl() { close(); }

bool TcpTransportImpl::connect() {
    close();

    addrinfo hints{};
    hints.ai_family = AF_UNSPEC;
    hints.ai_socktype = SOCK_STREAM;
    addrinfo* results = nullptr;
    const std::string port = std::to_string(port_);
    if (::getaddrinfo(host_.c_str(), port.c_str(), &hints, &results) != 0) {
        return false;
    }

    for (addrinfo* address_info = results; address_info != nullptr; address_info = address_info->ai_next) {
        const int socket_descriptor = ::socket(address_info->ai_family, address_info->ai_socktype, address_info->ai_protocol);
        if (socket_descriptor < 0) {
            continue;
        }
        if (::connect(socket_descriptor, address_info->ai_addr, address_info->ai_addrlen) == 0) {
            const int one = 1;
            // Telemetry and commands are small packets: send immediately, don't batch.
            ::setsockopt(socket_descriptor, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
            socket_descriptor_ = socket_descriptor;
            break;
        }
        ::close(socket_descriptor);
    }
    ::freeaddrinfo(results);
    return socket_descriptor_ >= 0;
}

void TcpTransportImpl::close() {
    if (socket_descriptor_ >= 0) {
        ::close(socket_descriptor_);
        socket_descriptor_ = -1;
    }
}

std::ptrdiff_t TcpTransportImpl::read(std::span<std::uint8_t> buffer, int timeout_ms) {
    if (socket_descriptor_ < 0) {
        return -1;
    }
    pollfd poll_descriptor{socket_descriptor_, POLLIN, 0};
    const int ready = ::poll(&poll_descriptor, 1, timeout_ms);
    if (ready == 0) {
        return 0;
    }
    if (ready < 0) {
        return errno == EINTR ? 0 : -1;
    }
    const ssize_t byte_count = ::recv(socket_descriptor_, buffer.data(), buffer.size(), 0);
    if (byte_count <= 0) {  // 0 = peer closed the connection
        close();
        return -1;
    }
    return byte_count;
}

bool TcpTransportImpl::write(std::span<const std::uint8_t> data) {
    std::size_t sent = 0;
    while (socket_descriptor_ >= 0 && sent < data.size()) {
        // MSG_NOSIGNAL: a dropped connection returns an error instead of raising SIGPIPE.
        const ssize_t byte_count = ::send(socket_descriptor_, data.data() + sent, data.size() - sent, MSG_NOSIGNAL);
        if (byte_count < 0) {
            if (errno == EINTR) {
                continue;
            }
            close();
            return false;
        }
        sent += static_cast<std::size_t>(byte_count);
    }
    return socket_descriptor_ >= 0;
}

std::shared_ptr<Connection> make_tcp_connection(std::string host, std::uint16_t port) {
    return std::make_shared<TcpTransportImpl>(std::move(host), port);
}

}  // namespace gcs
