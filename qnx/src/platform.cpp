#include "gg/platform.h"

#include <cstdio>
#include <cstring>

#if defined(_WIN32)
#include <winsock2.h>
#include <windows.h>
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>
#endif

namespace gg {
namespace plat {

uint64_t mono_ns() {
#if defined(_WIN32)
    static LARGE_INTEGER freq = {};
    if (freq.QuadPart == 0) QueryPerformanceFrequency(&freq);
    LARGE_INTEGER c;
    QueryPerformanceCounter(&c);
    return uint64_t(double(c.QuadPart) * 1e9 / double(freq.QuadPart));
#else
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return uint64_t(ts.tv_sec) * 1000000000ull + uint64_t(ts.tv_nsec);
#endif
}

bool net_init() {
#if defined(_WIN32)
    WSADATA wsa;
    return WSAStartup(MAKEWORD(2, 2), &wsa) == 0;
#else
    return true;
#endif
}

void net_shutdown() {
#if defined(_WIN32)
    WSACleanup();
#endif
}

bool parse_ipv4(const char* text, uint32_t& ip) {
    if (std::strcmp(text, "any") == 0) {
        ip = 0;
        return true;
    }
    unsigned a, b, c, d;
    char extra;
    if (std::sscanf(text, "%u.%u.%u.%u%c", &a, &b, &c, &d, &extra) != 4) return false;
    if (a > 255 || b > 255 || c > 255 || d > 255) return false;
    ip = (a << 24) | (b << 16) | (c << 8) | d;
    return true;
}

bool udp_bind(UdpSocket& s, uint16_t port) {
#if defined(_WIN32)
    SOCKET fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (fd == INVALID_SOCKET) return false;
#else
    int fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (fd < 0) return false;
#endif
    struct sockaddr_in addr;
    std::memset(&addr, 0, sizeof addr);
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof addr) != 0) {
#if defined(_WIN32)
        closesocket(fd);
#else
        close(fd);
#endif
        return false;
    }
#if defined(_WIN32)
    // Windows reports an ICMP "port unreachable" from an earlier sendto() as an error on the
    // next recvfrom() (WSAECONNRESET). A peer that has gone away must not disturb the receive
    // path, so switch that behaviour off (SIO_UDP_CONNRESET).
    {
        const DWORD kSioUdpConnreset = 0x9800000C;
        BOOL off = FALSE;
        DWORD ret = 0;
        WSAIoctl(fd, kSioUdpConnreset, &off, sizeof off, nullptr, 0, &ret, nullptr, nullptr);
    }
#endif
    s.fd = intptr_t(fd);
    return true;
}

int udp_recv(UdpSocket& s, uint8_t* buf, size_t len, int timeout_ms, Peer& from) {
    fd_set set;
    FD_ZERO(&set);
#if defined(_WIN32)
    SOCKET fd = SOCKET(s.fd);
#else
    int fd = int(s.fd);
#endif
    FD_SET(fd, &set);
    struct timeval tv;
    tv.tv_sec = timeout_ms / 1000;
    tv.tv_usec = (timeout_ms % 1000) * 1000;
    int r = select(int(fd) + 1, &set, nullptr, nullptr, &tv);
    if (r == 0) return 0;
    if (r < 0) return -1;
    struct sockaddr_in addr;
#if defined(_WIN32)
    int alen = sizeof addr;
    int n = recvfrom(fd, reinterpret_cast<char*>(buf), int(len), 0, reinterpret_cast<struct sockaddr*>(&addr), &alen);
#else
    socklen_t alen = sizeof addr;
    ssize_t n = recvfrom(fd, buf, len, 0, reinterpret_cast<struct sockaddr*>(&addr), &alen);
#endif
    if (n < 0) return -1;
    from.ip = ntohl(addr.sin_addr.s_addr);
    from.port = ntohs(addr.sin_port);
    return int(n);
}

bool udp_send(UdpSocket& s, const uint8_t* buf, size_t len, const Peer& to) {
    struct sockaddr_in addr;
    std::memset(&addr, 0, sizeof addr);
    addr.sin_family = AF_INET;
    addr.sin_port = htons(to.port);
    addr.sin_addr.s_addr = htonl(to.ip);
#if defined(_WIN32)
    int n = sendto(SOCKET(s.fd), reinterpret_cast<const char*>(buf), int(len), 0,
                   reinterpret_cast<struct sockaddr*>(&addr), sizeof addr);
#else
    ssize_t n = sendto(int(s.fd), buf, len, 0, reinterpret_cast<struct sockaddr*>(&addr), sizeof addr);
#endif
    return n == int(len);
}

void udp_close(UdpSocket& s) {
    if (s.fd < 0) return;
#if defined(_WIN32)
    closesocket(SOCKET(s.fd));
#else
    close(int(s.fd));
#endif
    s.fd = -1;
}

}  // namespace plat
}  // namespace gg
