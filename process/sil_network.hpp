/**
 * sil_network.hpp
 * ===============
 * Abstraction reseau portable Windows/Linux pour les processus SIL.
 * Inclure ce header dans plant_main, autopilot_main, monitor_main.
 */
#pragma once

#ifdef _WIN32
  #include <winsock2.h>
  #include <ws2tcpip.h>
  #pragma comment(lib, "ws2_32.lib")
  using SilSocket = SOCKET;
  constexpr SilSocket SIL_INVALID_SOCKET = INVALID_SOCKET;
  inline void sil_net_init() { WSADATA w; WSAStartup(MAKEWORD(2,2), &w); }
  inline void sil_net_cleanup() { WSACleanup(); }
  inline void sil_close(SilSocket s) { closesocket(s); }
  inline void sil_nonblocking(SilSocket s) {
      u_long m = 1; ioctlsocket(s, FIONBIO, &m); }
  using sil_socklen = int;
#else
  #include <sys/socket.h>
  #include <netinet/in.h>
  #include <arpa/inet.h>
  #include <unistd.h>
  #include <fcntl.h>
  using SilSocket = int;
  constexpr SilSocket SIL_INVALID_SOCKET = -1;
  inline void sil_net_init() {}
  inline void sil_net_cleanup() {}
  inline void sil_close(SilSocket s) { ::close(s); }
  inline void sil_nonblocking(SilSocket s) {
      fcntl(s, F_SETFL, fcntl(s, F_GETFL, 0) | O_NONBLOCK); }
  using sil_socklen = socklen_t;
#endif

#include "../src/core/SilFrame.hpp"
#include <cstring>

inline SilSocket sil_make_socket() {
    SilSocket s = ::socket(AF_INET, SOCK_DGRAM, 0);
    sil_nonblocking(s);
    return s;
}

inline sockaddr_in sil_make_addr(const char* ip, uint16_t port) {
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_port   = htons(port);
    inet_pton(AF_INET, ip, &a.sin_addr);
    return a;
}

inline bool sil_bind(SilSocket s, uint16_t port) {
    sockaddr_in a{};
    a.sin_family      = AF_INET;
    a.sin_port        = htons(port);
    a.sin_addr.s_addr = INADDR_ANY;
    return ::bind(s, reinterpret_cast<sockaddr*>(&a), sizeof(a)) == 0;
}

inline void sil_send_frame(SilSocket s, const sil::core::SilFrame& f,
                            const sockaddr_in& dest) {
    uint8_t buf[sizeof(sil::core::SilFrame)];
    sil::core::serialize(f, buf);
    ::sendto(s, reinterpret_cast<const char*>(buf),
             sizeof(buf), 0,
             reinterpret_cast<const sockaddr*>(&dest), sizeof(dest));
}

inline int sil_recv_frame(SilSocket s, sil::core::SilFrame& f) {
    uint8_t buf[sizeof(sil::core::SilFrame)];
    sockaddr_in src{};
    sil_socklen src_len = sizeof(src);
    const int n = static_cast<int>(
        ::recvfrom(s, reinterpret_cast<char*>(buf),
                   sizeof(buf), 0,
                   reinterpret_cast<sockaddr*>(&src), &src_len));
    if (n == sizeof(sil::core::SilFrame)) {
        sil::core::deserialize(buf, f);
        return n;
    }
    return -1;
}