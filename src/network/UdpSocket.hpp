#pragma once

/**
 * @brief Abstraction UDP portable Windows/Linux.
 *
 * Sur Windows : Winsock2
 * Sur Linux   : POSIX sockets
 *
 * Usage :
 *   UdpSocket sock;
 *   sock.bind(8080);
 *   sock.setNonBlocking(true);
 *
 *   // Envoi
 *   sock.sendTo(buf, len, "127.0.0.1", 8081);
 *
 *   // Reception non-bloquante
 *   int received = sock.recvFrom(buf, sizeof(buf));
 */

#ifdef _WIN32
  #include <winsock2.h>
  #include <ws2tcpip.h>
  #pragma comment(lib, "ws2_32.lib")
  using SockHandle = SOCKET;
  constexpr SockHandle INVALID_SOCK = INVALID_SOCKET;
#else
  #include <sys/socket.h>
  #include <netinet/in.h>
  #include <arpa/inet.h>
  #include <unistd.h>
  #include <fcntl.h>
  using SockHandle = int;
  constexpr SockHandle INVALID_SOCK = -1;
#endif

#include <cstring>
#include <string>
#include <iostream>
#include "../core/SilFrame.hpp"

namespace sil {
namespace network {

class UdpSocket {
public:
    UdpSocket() {
#ifdef _WIN32
        WSADATA wsa;
        WSAStartup(MAKEWORD(2, 2), &wsa);
#endif
        sock_ = ::socket(AF_INET, SOCK_DGRAM, 0);
        if (sock_ == INVALID_SOCK)
            std::cerr << "[UdpSocket] socket() failed\n";
    }

    ~UdpSocket() {
        close();
#ifdef _WIN32
        WSACleanup();
#endif
    }

    // Non-copiable
    UdpSocket(const UdpSocket&)            = delete;
    UdpSocket& operator=(const UdpSocket&) = delete;

    /**
     * @brief Lie le socket a un port local.
     */
    bool bind(uint16_t port) {
        sockaddr_in addr{};
        addr.sin_family      = AF_INET;
        addr.sin_port        = htons(port);
        addr.sin_addr.s_addr = INADDR_ANY;

        if (::bind(sock_, reinterpret_cast<sockaddr*>(&addr),
                   sizeof(addr)) != 0) {
            std::cerr << "[UdpSocket] bind(" << port << ") failed\n";
            return false;
        }
        bound_port_ = port;
        return true;
    }

    /**
     * @brief Active/desactive le mode non-bloquant.
     */
    void setNonBlocking(bool enable) {
#ifdef _WIN32
        u_long mode = enable ? 1 : 0;
        ioctlsocket(sock_, FIONBIO, &mode);
#else
        int flags = fcntl(sock_, F_GETFL, 0);
        if (enable) flags |= O_NONBLOCK;
        else        flags &= ~O_NONBLOCK;
        fcntl(sock_, F_SETFL, flags);
#endif
    }

    /**
     * @brief Envoie des octets vers une adresse UDP.
     * @return Nombre d'octets envoyes, -1 si erreur
     */
    int sendTo(const void* buf, int len,
               const std::string& ip, uint16_t port)
    {
        sockaddr_in dest{};
        dest.sin_family = AF_INET;
        dest.sin_port   = htons(port);
        inet_pton(AF_INET, ip.c_str(), &dest.sin_addr);

        return static_cast<int>(
            ::sendto(sock_, static_cast<const char*>(buf), len, 0,
                     reinterpret_cast<sockaddr*>(&dest), sizeof(dest)));
    }

    /**
     * @brief Envoie une SilFrame vers une adresse UDP.
     */
    int sendFrame(const core::SilFrame& frame,
                  const std::string& ip, uint16_t port)
    {
        uint8_t buf[sizeof(core::SilFrame)];
        core::serialize(frame, buf);
        return sendTo(buf, sizeof(buf), ip, port);
    }

    /**
     * @brief Recoit des octets (non-bloquant si setNonBlocking(true)).
     * @param buf  Buffer destination
     * @param len  Taille max
     * @return     Nombre d'octets recus, 0 si rien, -1 si erreur
     */
    int recvFrom(void* buf, int len) {
        sockaddr_in src{};
#ifdef _WIN32
        int src_len = sizeof(src);
#else
        socklen_t src_len = sizeof(src);
#endif
        int n = static_cast<int>(
            ::recvfrom(sock_, static_cast<char*>(buf), len, 0,
                       reinterpret_cast<sockaddr*>(&src), &src_len));
#ifdef _WIN32
        if (n == SOCKET_ERROR) {
            const int err = WSAGetLastError();
            if (err == WSAEWOULDBLOCK) return 0;
            return -1;
        }
#else
        if (n < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) return 0;
            return -1;
        }
#endif
        return n;
    }

    /**
     * @brief Recoit et deserialise une SilFrame.
     * @param frame  Frame destination
     * @return       true si une frame valide a ete recue
     */
    bool recvFrame(core::SilFrame& frame) {
        uint8_t buf[sizeof(core::SilFrame)];
        const int n = recvFrom(buf, sizeof(buf));
        if (n != sizeof(core::SilFrame)) return false;
        core::deserialize(buf, frame);
        return true;
    }

    bool isValid() const { return sock_ != INVALID_SOCK; }

    void close() {
        if (sock_ != INVALID_SOCK) {
#ifdef _WIN32
            closesocket(sock_);
#else
            ::close(sock_);
#endif
            sock_ = INVALID_SOCK;
        }
    }

private:
    SockHandle sock_       = INVALID_SOCK;
    uint16_t   bound_port_ = 0;
};

} // namespace network
} // namespace sil