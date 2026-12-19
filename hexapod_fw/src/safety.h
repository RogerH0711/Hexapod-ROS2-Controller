// 溫度／電壓／位置監控：每 SAMPLE_MS 輪流讀一顆舵機，12 顆約 1.2 秒一輪。
// 舵機的過溫保護設 70°C（觸發會卸力、腳軟掉），所以軟體門檻要更低：
// 60°C 警告並擋住新的站立指令；65°C 自動趴下並卸力；全部降到 55°C 以下才解除。
// 電池（3S 鋰電，幻爾 11.1V 2500mAh）：10.5V 警告；10.0V 自動趴下卸力並鎖定，
// 回到 11.0V 以上才解除（卸力後電壓會回彈 0.3–0.5V，門檻太低會自己解除又被拿去用）。
#pragma once
#include <Arduino.h>

namespace safety {

const uint8_t TEMP_WARN = 60;  // 預設值；setThresholds 可暫時改（測試用，重開機恢復）
const uint8_t TEMP_SIT = 65;
const uint16_t BAT_WARN_MV = 10500;  // 每芯 3.5V
const uint16_t BAT_SIT_MV = 10000;   // 每芯 3.33V
const uint16_t BAT_CLEAR_MV = 11000;
const float BAT_ALPHA = 0.2f;  // 每輪（約 1.2s）的平滑係數，約 6 秒時間常數
const uint32_t SAMPLE_MS = 100;

void update();
void setThresholds(uint8_t warn, uint8_t sit);  // 解除門檻 = warn - 5
void thresholds(uint8_t &warn, uint8_t &sit);
bool locked();           // 過熱或電量過低鎖定中：不准站起來、走路
const char *lockReason();  // "過熱" / "電量過低" / ""
String lockMessage();      // 給使用者看的完整說明（沒鎖定時是空字串）
uint8_t maxTemp();       // 最近一輪讀到的最高溫度
void print();            // 印出每顆最近讀到的溫度、電壓
// 最近讀到的值（不佔總線）；j：0..5 抬腿、6..11 髖，順序同 config.h；還沒讀到是 0
uint8_t temp(int j);
uint16_t vin(int j);
bool pos(int j, int16_t &p);  // 最近讀到的位置（pos 單位）；沒讀到回 false
float batteryV();    // 平滑後的電池電壓；0 = 還沒讀到
int batteryPct();    // 粗估電量 0..100；-1 = 還沒讀到
bool batteryLow();   // 10.5V 以下

}  // namespace safety
