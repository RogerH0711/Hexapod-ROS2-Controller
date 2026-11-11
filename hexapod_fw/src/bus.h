// 幻爾 bus servo 協定（HTD-45H）：0x55 0x55 | ID | LEN | CMD | PRM... | CHK
// LEN = 參數數 + 3，CHK = ~(ID+LEN+CMD+PRM...)。HAT (A) 的方向切換電路不會 echo。
#pragma once
#include <Arduino.h>

namespace bus {

void begin();

void moveTo(uint8_t id, int pos, int ms);  // pos 0..1000（0.24°/單位），ms 移動時間
void setLoad(uint8_t id, bool on);         // false = 卸力，軸可以用手轉

bool readPos(uint8_t id, int16_t &pos);  // 已扣掉舵機內存的 offset；卸力時可能超出 0..1000
bool readVin(uint8_t id, uint16_t &mv);
bool readTemp(uint8_t id, uint8_t &c);

// 舵機內部的角度限制（斷電保存），超出的指令舵機自己會擋
bool readAngleLimit(uint8_t id, uint16_t &lo, uint16_t &hi);
void writeAngleLimit(uint8_t id, uint16_t lo, uint16_t hi);

}  // namespace bus
