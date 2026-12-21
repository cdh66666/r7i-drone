#pragma once
#include <stdint.h>
#include <string.h>
#include "lwip/sockets.h"
#include "lwip/netdb.h"
#include "cf_ekf.h"

// Lightweight Native LwIP UDP MAVLink v2 (Port 14550) for QGroundControl (QGC)
// Runs strictly on Core 0 so Core 1 500Hz flight loop has ZERO network jitter!
class MavlinkQgcUdp {
public:
  bool init(uint16_t port = 14550) {
    sock_ = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (sock_ < 0) return false;
    int broadcast = 1;
    setsockopt(sock_, SOL_SOCKET, SO_BROADCAST, &broadcast, sizeof(broadcast));
    struct timeval tv = {0, 1000}; // 1 ms non-blocking rx timeout
    setsockopt(sock_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    struct sockaddr_in local = {};
    local.sin_family = AF_INET;
    local.sin_port = htons(port);
    local.sin_addr.s_addr = htonl(INADDR_ANY);
    bind(sock_, (struct sockaddr*)&local, sizeof(local));

    gcs_.sin_family = AF_INET;
    gcs_.sin_port = htons(port);
    gcs_.sin_addr.s_addr = inet_addr("192.168.4.255"); // Broadcast to connected QGC on AP subnet
    return true;
  }

  void sendHeartbeat(bool armed) {
    uint8_t pl[9] = {};
    // custom_mode (4B=0), type=2 (QUADROTOR), autopilot=3 (ARDUPILOTMEGA/GENERIC),
    // base_mode = 0x51 | (armed ? 0x80 : 0), system_status = armed ? 4 : 3, mavlink_version=3
    pl[4] = 2;
    pl[5] = 12; // MAV_AUTOPILOT_PX4 / generic QGC compatible
    pl[6] = armed ? 0xD1 : 0x51;
    pl[7] = armed ? 4 : 3;
    pl[8] = 3;
    sendFrame(0, pl, 9, 50); // MSG_ID 0 = HEARTBEAT, CRC_EXTRA = 50
  }

  void sendAttitude(uint32_t boot_ms, const CfState& st) {
    uint8_t pl[28] = {};
    memcpy(pl + 0,  &boot_ms, 4);
    memcpy(pl + 4,  &st.roll, 4);
    memcpy(pl + 8,  &st.pitch, 4);
    memcpy(pl + 12, &st.yaw, 4);
    sendFrame(30, pl, 28, 39); // MSG_ID 30 = ATTITUDE, CRC_EXTRA = 39
  }

  void sendLocalPosNed(uint32_t boot_ms, const CfState& st) {
    uint8_t pl[28] = {};
    float z_ned = -st.pz, vz_ned = -st.vz;
    memcpy(pl + 0,  &boot_ms, 4);
    memcpy(pl + 4,  &st.px, 4);
    memcpy(pl + 8,  &st.py, 4);
    memcpy(pl + 12, &z_ned, 4);
    memcpy(pl + 16, &st.vx, 4);
    memcpy(pl + 20, &st.vy, 4);
    memcpy(pl + 24, &vz_ned, 4);
    sendFrame(32, pl, 28, 185); // MSG_ID 32 = LOCAL_POSITION_NED, CRC_EXTRA = 185
  }

  void pollRx() {
    if (sock_ < 0) return;
    uint8_t rx[128];
    struct sockaddr_in from = {};
    socklen_t flen = sizeof(from);
    int n = recvfrom(sock_, rx, sizeof(rx), 0, (struct sockaddr*)&from, &flen);
    if (n > 0) {
      gcs_ = from; // Lock unicast to active QGC host for minimal latency
    }
  }

private:
  int sock_ = -1;
  uint8_t seq_ = 0;
  struct sockaddr_in gcs_ = {};

  static uint16_t crcAcc(uint8_t b, uint16_t crc) {
    uint8_t tmp = b ^ (uint8_t)(crc & 0xFF);
    tmp ^= (tmp << 4);
    return (uint16_t)((crc >> 8) ^ ((uint16_t)tmp << 8) ^ ((uint16_t)tmp << 3) ^ (tmp >> 4));
  }

  void sendFrame(uint32_t msg_id, const uint8_t* pl, uint8_t len, uint8_t crc_extra) {
    if (sock_ < 0) return;
    uint8_t pkt[64];
    pkt[0] = 0xFD; // MAVLink v2 STX
    pkt[1] = len;
    pkt[2] = 0;    // incompat_flags
    pkt[3] = 0;    // compat_flags
    pkt[4] = seq_++;
    pkt[5] = 1;    // sysid
    pkt[6] = 1;    // compid
    pkt[7] = (uint8_t)(msg_id & 0xFF);
    pkt[8] = (uint8_t)((msg_id >> 8) & 0xFF);
    pkt[9] = (uint8_t)((msg_id >> 16) & 0xFF);
    memcpy(pkt + 10, pl, len);
    uint16_t crc = 0xFFFF;
    for (int i = 1; i < 10 + len; ++i) crc = crcAcc(pkt[i], crc);
    crc = crcAcc(crc_extra, crc);
    pkt[10 + len] = (uint8_t)(crc & 0xFF);
    pkt[11 + len] = (uint8_t)(crc >> 8);
    sendto(sock_, pkt, 12 + len, 0, (struct sockaddr*)&gcs_, sizeof(gcs_));
  }
};
