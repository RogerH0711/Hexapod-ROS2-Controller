#include "safety.h"
#include "bus.h"
#include "config.h"
#include "motion.h"
#include "pose.h"

namespace safety {
namespace {

const int NUM_JOINTS = NUM_LEGS * 2;
const int MAX_MISSES = 3;  // 連續幾次沒回應才警告

uint8_t g_temp[NUM_JOINTS];
uint16_t g_vin[NUM_JOINTS];
int16_t g_pos[NUM_JOINTS];
bool g_posOk[NUM_JOINTS];  // 最近一次有讀到位置
uint8_t g_miss[NUM_JOINTS];
bool g_warned[NUM_JOINTS];
bool g_locked = false;
bool g_sitTriggered = false;
int g_next = 0;
uint32_t g_last = 0;
uint8_t g_warnT = TEMP_WARN, g_sitT = TEMP_SIT;

float g_batMv = 0;  // 電池電壓（12 顆平均再指數平滑）；0 = 還沒讀到
bool g_batLocked = false, g_batWarned = false;

const JointCfg &joint(int j) { return j < NUM_LEGS ? LIFT[j] : HIP[j - NUM_LEGS]; }

// 自動趴下並卸力。收納中（卸力、腳朝上）就不動，不然趴下會把收好的腳攤開。
void autoSit() {
  if (!motion::engaged() && pose::stowed()) return;
  String msg;
  if (!pose::sit(msg)) motion::relax();  // 連趴下都做不到就直接卸力
}

// 一輪讀完後更新電池電壓；走路時電壓會瞬間掉，所以用約 6 秒的平滑值判斷
void updateBattery() {
  uint32_t sum = 0;
  int n = 0;
  for (int j = 0; j < NUM_JOINTS; j++)
    if (g_vin[j] && g_miss[j] < MAX_MISSES) sum += g_vin[j], n++;
  if (!n) return;
  float mv = (float)sum / n;
  g_batMv = g_batMv == 0 ? mv : g_batMv + BAT_ALPHA * (mv - g_batMv);

  if (g_batMv < BAT_WARN_MV && !g_batWarned) {
    Serial.printf("\n[警告] 電池 %.2fV，電量低\n", g_batMv / 1000);
    g_batWarned = true;
  } else if (g_batMv >= BAT_WARN_MV + 300) {
    g_batWarned = false;
  }
  if (g_batMv < BAT_SIT_MV && !g_batLocked) {
    g_batLocked = true;
    Serial.printf("\n[電量過低] 電池 %.2fV，自動趴下並卸力；充電到 %.1fV 以上才解除\n", g_batMv / 1000,
                  BAT_CLEAR_MV / 1000.0f);
    autoSit();
  } else if (g_batLocked && g_batMv >= BAT_CLEAR_MV) {
    g_batLocked = false;
    Serial.printf("\n[解除] 電池 %.2fV\n", g_batMv / 1000);
  }
}

void sample(int j) {
  uint8_t id = joint(j).id;
  uint8_t t;
  if (!bus::readTemp(id, t)) {
    g_posOk[j] = false;
    if (++g_miss[j] == MAX_MISSES) Serial.printf("\n[警告] ID %u 連續 %d 次沒回應\n", id, MAX_MISSES);
    return;
  }
  g_miss[j] = 0;
  g_temp[j] = t;
  uint16_t mv;
  if (bus::readVin(id, mv)) g_vin[j] = mv;
  g_posOk[j] = bus::readPos(id, g_pos[j]);  // 給網頁顯示，卸力時被手轉動也看得到

  if (t >= g_warnT && !g_warned[j]) {
    Serial.printf("\n[警告] ID %u 溫度 %u°C\n", id, t);
    g_warned[j] = true;
  } else if (t < g_warnT - 3) {
    g_warned[j] = false;
  }
  if (t >= g_warnT) g_locked = true;
  // 不看 motion::engaged()：ESP32 重開機後舵機可能仍上力撐著機身，韌體卻以為沒上力。
  // 觸發一次就鎖住到解除為止，不然趴下卸力後溫度還高，會再觸發、把舵機重新上力。
  if (t >= g_sitT && !g_sitTriggered) {  // 站到一半也要打斷
    g_sitTriggered = true;
    Serial.printf("\n[過熱] ID %u 溫度 %u°C，自動趴下並卸力\n", id, t);
    autoSit();
  }
}

}  // namespace

void update() {
  uint32_t now = millis();
  if (now - g_last < SAMPLE_MS) return;
  g_last = now;
  sample(g_next);
  g_next = (g_next + 1) % NUM_JOINTS;

  if (g_next == 0) {  // 一輪結束才判斷解除和電壓，避免看到一半的資料
    if (g_locked && maxTemp() < g_warnT - 5) {
      g_locked = false;
      g_sitTriggered = false;
      Serial.printf("\n[解除] 全部降到 %u°C 以下\n", g_warnT - 5);
    }
    updateBattery();
  }
}

bool locked() { return g_locked || g_batLocked; }

const char *lockReason() {
  if (g_batLocked) return "電量過低";
  if (g_locked) return "過熱";
  return "";
}

String lockMessage() {
  if (g_batLocked)
    return "電量過低鎖定中（" + String(g_batMv / 1000, 2) + "V），充電到 " + String(BAT_CLEAR_MV / 1000.0f, 1) +
           "V 以上才解除";
  if (g_locked)
    return "過熱鎖定中（最高 " + String(maxTemp()) + "°C），等降到 " + String(g_warnT - 5) + "°C 以下";
  return "";
}

bool pos(int j, int16_t &p) {
  if (j < 0 || j >= NUM_JOINTS || !g_posOk[j]) return false;
  p = g_pos[j];
  return true;
}

float batteryV() { return g_batMv / 1000; }

// 依平滑後的電壓粗估電量（每芯 3.3V = 0%、4.2V = 100%，中間分段線性）。
// 走路時電壓會被拉低，數字會偏低；停著一會兒比較準。
int batteryPct() {
  if (g_batMv == 0) return -1;
  const float cell[] = {3.30, 3.50, 3.65, 3.75, 3.85, 4.00, 4.20};
  const float pct[] = {0, 5, 20, 40, 60, 80, 100};
  float v = g_batMv / 3000;
  if (v <= cell[0]) return 0;
  for (int i = 1; i < 7; i++)
    if (v <= cell[i]) return lroundf(pct[i - 1] + (pct[i] - pct[i - 1]) * (v - cell[i - 1]) / (cell[i] - cell[i - 1]));
  return 100;
}

bool batteryLow() { return g_batWarned || g_batLocked; }

void setThresholds(uint8_t warn, uint8_t sit) {
  g_warnT = warn;
  g_sitT = sit;
}

void thresholds(uint8_t &warn, uint8_t &sit) {
  warn = g_warnT;
  sit = g_sitT;
}

uint8_t temp(int j) { return g_temp[j]; }
uint16_t vin(int j) { return g_vin[j]; }

uint8_t maxTemp() {
  uint8_t m = 0;
  for (int j = 0; j < NUM_JOINTS; j++) m = max(m, g_temp[j]);
  return m;
}

void print() {
  for (int j = 0; j < NUM_JOINTS; j++)
    Serial.printf("ID %2u %s %3u°C %5.2fV%s\n", joint(j).id, j < NUM_LEGS ? "lift" : "hip ", g_temp[j],
                  g_vin[j] / 1000.0f, g_miss[j] >= MAX_MISSES ? " 無回應" : "");
  Serial.printf("最高 %u°C；電池 %.2fV（約 %d%%）%s\n", maxTemp(), batteryV(), batteryPct(),
                batteryLow() ? "，電量低" : "");
  if (locked()) Serial.println(lockMessage());
}

}  // namespace safety
