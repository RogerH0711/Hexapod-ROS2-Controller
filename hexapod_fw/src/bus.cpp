#include "bus.h"

#ifndef BUS_RX_PIN
#define BUS_RX_PIN 18
#endif
#ifndef BUS_TX_PIN
#define BUS_TX_PIN 19
#endif
#ifndef BUS_BAUD
#define BUS_BAUD 115200
#endif

namespace bus {
namespace {

HardwareSerial port(2);

enum : uint8_t {
  CMD_MOVE_TIME_WRITE = 1,
  CMD_ANGLE_LIMIT_WRITE = 20,
  CMD_ANGLE_LIMIT_READ = 21,
  CMD_TEMP_READ = 26,
  CMD_VIN_READ = 27,
  CMD_POS_READ = 28,
  CMD_LOAD_WRITE = 31,
};
const uint32_t REPLY_TIMEOUT_MS = 30;

void sendPacket(uint8_t id, uint8_t cmd, const uint8_t *prm, uint8_t n) {
  uint8_t buf[16];
  buf[0] = buf[1] = 0x55;
  buf[2] = id;
  buf[3] = n + 3;
  buf[4] = cmd;
  uint8_t sum = id + buf[3] + cmd;
  for (uint8_t i = 0; i < n; i++) {
    buf[5 + i] = prm[i];
    sum += prm[i];
  }
  buf[5 + n] = ~sum;
  while (port.available()) port.read();  // 清掉舊資料
  port.write(buf, 6 + n);
  port.flush();  // 等送完，才開始等回覆
}

// 等待指定 ID/CMD、參數數為 nPrm 的回覆封包
bool readReply(uint8_t id, uint8_t cmd, uint8_t *prm, uint8_t nPrm) {
  uint8_t buf[16];
  size_t len = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < REPLY_TIMEOUT_MS) {
    if (!port.available()) continue;
    uint8_t c = port.read();
    if (len < 2) {  // 對齊 header
      if (c == 0x55) buf[len++] = c;
      else len = 0;
      continue;
    }
    buf[len++] = c;
    if (len >= 4 && (buf[3] < 3 || buf[3] > 10)) {  // 長度不合理，重新同步
      len = 0;
      continue;
    }
    if (len < 4 || len < (size_t)buf[3] + 3) continue;

    uint8_t sum = 0;
    for (size_t i = 2; i < len - 1; i++) sum += buf[i];
    if ((uint8_t)~sum == buf[len - 1] && buf[2] == id && buf[4] == cmd && buf[3] == nPrm + 3) {
      memcpy(prm, &buf[5], nPrm);
      return true;
    }
    len = 0;
  }
  return false;
}

bool query(uint8_t id, uint8_t cmd, uint8_t *prm, uint8_t nPrm) {
  sendPacket(id, cmd, nullptr, 0);
  return readReply(id, cmd, prm, nPrm);
}

}  // namespace

void begin() { port.begin(BUS_BAUD, SERIAL_8N1, BUS_RX_PIN, BUS_TX_PIN); }

void moveTo(uint8_t id, int pos, int ms) {
  pos = constrain(pos, 0, 1000);
  ms = constrain(ms, 0, 30000);
  uint8_t p[4] = {(uint8_t)pos, (uint8_t)(pos >> 8), (uint8_t)ms, (uint8_t)(ms >> 8)};
  sendPacket(id, CMD_MOVE_TIME_WRITE, p, 4);
}

void setLoad(uint8_t id, bool on) {
  uint8_t p = on ? 1 : 0;
  sendPacket(id, CMD_LOAD_WRITE, &p, 1);
}

bool readPos(uint8_t id, int16_t &pos) {
  uint8_t p[2];
  if (!query(id, CMD_POS_READ, p, 2)) return false;
  pos = (int16_t)(p[0] | (p[1] << 8));
  return true;
}

bool readVin(uint8_t id, uint16_t &mv) {
  uint8_t p[2];
  if (!query(id, CMD_VIN_READ, p, 2)) return false;
  mv = p[0] | (p[1] << 8);
  return true;
}

bool readTemp(uint8_t id, uint8_t &c) { return query(id, CMD_TEMP_READ, &c, 1); }

bool readAngleLimit(uint8_t id, uint16_t &lo, uint16_t &hi) {
  uint8_t p[4];
  if (!query(id, CMD_ANGLE_LIMIT_READ, p, 4)) return false;
  lo = p[0] | (p[1] << 8);
  hi = p[2] | (p[3] << 8);
  return true;
}

void writeAngleLimit(uint8_t id, uint16_t lo, uint16_t hi) {
  uint8_t p[4] = {(uint8_t)lo, (uint8_t)(lo >> 8), (uint8_t)hi, (uint8_t)(hi >> 8)};
  sendPacket(id, CMD_ANGLE_LIMIT_WRITE, p, 4);
}

}  // namespace bus
