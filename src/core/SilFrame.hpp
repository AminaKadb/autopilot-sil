#pragma once
#include <cstdint>
#include <cstring>

namespace sil {
namespace core {

/**
 * @brief Types de messages echanges entre les processus SIL.
 */
enum class MsgType : uint8_t {
    THRUST_CMD  = 1,   // autopilote -> plant   : commande moteur
    STATE_FRAME = 2,   // plant -> autopilote   : mesures capteurs
    TELEMETRY   = 3,   // plant -> monitor      : telemetrie complete
    FAULT_CMD   = 4,   // monitor -> plant      : injection de panne
    HEARTBEAT   = 5,   // any -> any            : keepalive
};

/**
 * @brief Trame binaire partagee entre les 3 processus SIL.
 *
 * Design :
 *   - Packed : pas de padding, taille fixe et predictible
 *   - sequence_id : detection de perte de paquets UDP
 *   - timestamp_us : horodatage CLOCK_MONOTONIC (Linux) ou
 *                    GetTickCount64 * 1000 (Windows)
 *   - payload[8]  : donnees variables selon msg_type
 *
 * Convention payload par MsgType :
 *
 *   THRUST_CMD  [0]=thrust(N)  [1]=elevator(rad)
 *
 *   STATE_FRAME [0]=x(m)  [1]=y(m)  [2]=vx  [3]=vy
 *               [4]=pitch(rad)  [5]=omega  [6]=alt_meas  [7]=gps_valid
 *
 *   TELEMETRY   [0]=x_true  [1]=y_true  [2]=vx_true  [3]=vy_true
 *               [4]=thrust_act  [5]=elevator_act  [6]=wp_index  [7]=cte
 *
 *   FAULT_CMD   [0]=sensor_id  [1]=fault_mode  [2..7]=params
 *
 *   HEARTBEAT   [0]=process_id
 *
 * Sans CRC16 en V1 : SIL tourne sur localhost, pas de corruption reseau.
 * sequence_id suffit pour detecter les pertes dans PacketWatchdog.
 */
struct SilFrame {
    MsgType  msg_type;        // 1 octet
    uint8_t  _pad;            // 1 octet (alignement)
    uint16_t process_id;      // 2 octets  identifiant du processus emetteur
    uint32_t sequence_id;     // 4 octets  numero de sequence croissant
    int64_t  timestamp_us;    // 8 octets  horodatage microsecondes
    float    payload[8];      // 32 octets donnees
} __attribute__((packed));    // taille totale : 48 octets

static_assert(sizeof(SilFrame) == 48, "SilFrame size mismatch");

/**
 * @brief IDs de processus standardises.
 */
constexpr uint16_t PID_PLANT     = 1;
constexpr uint16_t PID_AUTOPILOT = 2;
constexpr uint16_t PID_MONITOR   = 3;

/**
 * @brief Ports UDP par defaut.
 */
constexpr uint16_t PORT_PLANT     = 8080;
constexpr uint16_t PORT_AUTOPILOT = 8081;
constexpr uint16_t PORT_MONITOR   = 9999;

/**
 * @brief Serialise une SilFrame en buffer d'octets.
 * @param frame  Trame source
 * @param buf    Buffer destination (>= 48 octets)
 */
inline void serialize(const SilFrame& frame, uint8_t* buf) {
    std::memcpy(buf, &frame, sizeof(SilFrame));
}

/**
 * @brief Deserialise un buffer en SilFrame.
 * @param buf    Buffer source
 * @param frame  Trame destination
 */
inline void deserialize(const uint8_t* buf, SilFrame& frame) {
    std::memcpy(&frame, buf, sizeof(SilFrame));
}

} // namespace core
} // namespace sil