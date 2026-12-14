// Thin platform layer: monotonic clock and UDP sockets.
// QNX and Linux use POSIX; Windows (host testing only) uses Winsock.
#pragma once

#include <cstddef>
#include <cstdint>

namespace gg {
namespace plat {

uint64_t mono_ns();  // CLOCK_MONOTONIC (QNX/POSIX) or QueryPerformanceCounter (Windows)

bool net_init();
void net_shutdown();

struct UdpSocket {
    intptr_t fd = -1;
};

struct Peer {
    uint32_t ip = 0;    // IPv4, host byte order
    uint16_t port = 0;  // host byte order
};

bool udp_bind(UdpSocket& s, uint16_t port);
// Waits up to timeout_ms. Returns bytes received, 0 on timeout, -1 on error.
int udp_recv(UdpSocket& s, uint8_t* buf, size_t len, int timeout_ms, Peer& from);
bool udp_send(UdpSocket& s, const uint8_t* buf, size_t len, const Peer& to);
void udp_close(UdpSocket& s);

// Parses dotted IPv4; "any" yields 0. Returns false on bad input.
bool parse_ipv4(const char* text, uint32_t& ip);

}  // namespace plat
}  // namespace gg
