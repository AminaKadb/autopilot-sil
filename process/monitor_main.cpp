/**
 * monitor_main.cpp — Monitor console (optionnel si GCS Qt actif)
 *
 * Compilation Windows :
 *   g++ -std=c++17 -Wall -O2
 *       -I src/core -I src/utils -I process
 *       process/monitor_main.cpp
 *       -o monitor.exe -lws2_32
 */

#include "sil_network.hpp"
#include "Logger.hpp"

#include <iostream>
#include <iomanip>
#include <atomic>
#include <csignal>
#include <thread>
#include <chrono>
#include <cmath>

using namespace sil;

static std::atomic<bool> running{true};
static void onSignal(int) { running = false; }

int main() {
    std::signal(SIGINT, onSignal);
    sil_net_init();

    constexpr uint16_t PORT = 9998;
    std::cout << "=== Monitor Node ===\n"
              << "  Ecoute : UDP :" << PORT << "\n"
              << "  (GCS Qt ecoute sur :9999)\n\n";

    SilSocket sock = sil_make_socket();
    sil_bind(sock, PORT);

    utils::Logger log("monitor_log.csv",
        {"seq","type","p0","p1","p2","p3"});
    utils::PacketWatchdog watchdog;

    uint64_t pkt = 0, last = 0;
    double alt_max = 0.0;
    const auto start = std::chrono::steady_clock::now();

    std::cout << "| t(s)  |    x   |    y   |   vx   | thrust | lost | hz |\n"
              << "| ----- | ------ | ------ | ------ | ------ | ---- | -- |\n";

    while (running) {
        core::SilFrame f;
        if (sil_recv_frame(sock, f) > 0) {
            watchdog.update(f.sequence_id);
            ++pkt;
            const double t = f.timestamp_us / 1e6;
            if (f.payload[1] > alt_max) alt_max = f.payload[1];
            log.write({static_cast<double>(f.sequence_id),
                       static_cast<double>(static_cast<uint8_t>(f.msg_type)),
                       f.payload[0], f.payload[1], f.payload[2], f.payload[3]});

            if (pkt - last >= 100) {
                const auto now = std::chrono::steady_clock::now();
                const double hz = pkt /
                    std::chrono::duration<double>(now - start).count();
                std::cout << std::fixed
                    << "| " << std::setw(5) << std::setprecision(1) << t
                    << " | " << std::setw(6) << std::setprecision(1) << f.payload[0]
                    << " | " << std::setw(6) << std::setprecision(2) << f.payload[1]
                    << " | " << std::setw(6) << std::setprecision(1) << f.payload[2]
                    << " | " << std::setw(6) << std::setprecision(1) << f.payload[4]
                    << " | " << std::setw(4) << watchdog.getLossCount()
                    << " | " << std::setw(2) << static_cast<int>(hz) << " |\n";
                last = pkt;
            }
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }

    sil_close(sock);
    sil_net_cleanup();
    std::cout << "\nPaquets : " << pkt
              << "  Perdus : " << watchdog.getLossCount()
              << "  Alt max : " << alt_max << "m\n";
    return 0;
}
