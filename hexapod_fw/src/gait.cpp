#include "gait.h"
#include <Preferences.h>
#include "config.h"
#include "motion.h"
#include "pose.h"
#include "safety.h"

namespace gait {
namespace {

const float DEADZONE = 0.05;
const uint32_t SETTLE_DELAY_MS = 500;

bool g_walking = false, g_stopping = false, g_web = false;
float g_vx = 0, g_vy = 0, g_w = 0;
float g_period = PERIOD_MS;
float g_stroke = STROKE;
float g_trim = 0, g_heading = 0;  // 目前這一檔的直線修正
int g_gear = GEAR_NORMAL;
float g_gearTrim[2], g_gearHeading[2];  // 兩檔各自的直線修正（NVS: trim0/head0、trim1/head1）
float g_phase = 0;       // 0..1；第 1/3/5 隻腳在前半擺動、第 2/4/6 隻在後半擺動
float g_psi[NUM_LEGS];   // 每隻腳目前的髖角度
float g_swingFrom[NUM_LEGS];
bool g_inSwing[NUM_LEGS];
int g_halvesSinceStop = 0;
uint32_t g_lastTick = 0, g_lastCmd = 0, g_settleAt = 0;

bool groupA(int i) { return i % 2 == 0; }  // 第 1/3/5 隻腳（index 0/2/4）

bool idle(float vx, float vy, float w) {
  return fabsf(vx) < DEADZONE && fabsf(vy) < DEADZONE && fabsf(w) < DEADZONE;
}

// 每隻腳一個支撐期的髖總擺動量（度）。支撐期從 -d/2 推到 +d/2。
void strokes(float d[NUM_LEGS]) {
  // 直線修正（2026-11-05 實測：前進 25cm 時往右側滑 11cm、略右轉）：
  // 平移方向轉 g_heading 度（負 = 往左），再疊加與 vx 成正比的轉向 g_trim
  float h = g_heading * DEG_TO_RAD;
  float vx = g_vx * cosf(h) - g_vy * sinf(h);
  float vy = g_vx * sinf(h) + g_vy * cosf(h);
  float w = g_w + g_trim * g_vx;
  float m = 0;
  for (int i = 0; i < NUM_LEGS; i++) {
    float a = LEG_AZIMUTH[i] * DEG_TO_RAD;
    d[i] = g_stroke * (vx * sinf(a) - vy * cosf(a)) - TURN * w;
    m = max(m, fabsf(d[i]));
  }
  float cap = max(g_stroke, TURN);
  if (m > cap)
    for (int i = 0; i < NUM_LEGS; i++) d[i] *= cap / m;
}

void finish() {
  g_walking = g_stopping = false;
  g_settleAt = millis() + SETTLE_DELAY_MS;
}

}  // namespace

bool command(float vx, float vy, float w, bool fromWeb, String &msg) {
  vx = constrain(vx, -1.0f, 1.0f);
  vy = constrain(vy, -1.0f, 1.0f);
  w = constrain(w, -1.0f, 1.0f);
  g_web = fromWeb;
  g_lastCmd = millis();

  if (idle(vx, vy, w)) {
    g_vx = g_vy = g_w = 0;
    if (g_walking && !g_stopping) {
      g_stopping = true;
      g_halvesSinceStop = 0;
    }
    return true;
  }
  if (!g_walking) {
    if (safety::locked()) {
      msg = safety::lockMessage() + "，不能走";
      return false;
    }
    if (!motion::engaged() || motion::busy() || pose::busy()) {
      msg = "要先站好（stand）才能走";
      return false;
    }
    LegAngles t[NUM_LEGS];
    motion::target(t);
    for (int i = 0; i < NUM_LEGS; i++) {
      if (fabsf(t[i].lift - pose::STAND_LIFT[i]) > 5) {
        msg = "要先站好（stand）才能走";
        return false;
      }
      g_psi[i] = t[i].hip;
      g_inSwing[i] = false;
    }
    g_phase = 0;
    g_walking = true;
    g_settleAt = 0;
    g_lastTick = millis();
  }
  g_stopping = false;
  g_vx = vx, g_vy = vy, g_w = w;
  return true;
}

void halt() {
  if (g_walking) finish();
  g_vx = g_vy = g_w = 0;
}

void update() {
  uint32_t now = millis();
  if (g_settleAt && (int32_t)(now - g_settleAt) >= 0) {
    g_settleAt = 0;
    String msg;
    if (motion::engaged() && !motion::busy() && !pose::busy()) motion::settle(msg);
  }
  if (!g_walking) return;
  // 姿勢指令（含過熱自動趴下）接手時，步態讓出
  if (pose::busy() || motion::busy() || !motion::engaged()) {
    g_walking = g_stopping = false;
    return;
  }
  if (now - g_lastTick < motion::TICK_MS) return;
  float dt = min<uint32_t>(now - g_lastTick, 100);
  g_lastTick = now;

  if (g_web && !g_stopping && now - g_lastCmd > WATCHDOG_MS) {
    Serial.println("\n[步態] 手機沒有更新指令，停下");
    g_vx = g_vy = g_w = 0;
    g_stopping = true;
    g_halvesSinceStop = 0;
  }

  bool firstHalf = g_phase < 0.5f;
  g_phase += dt / g_period;
  if (g_phase >= 1) g_phase -= 1;
  bool crossed = (g_phase < 0.5f) != firstHalf;
  if (crossed) g_halvesSinceStop++;

  // 收步：指令歸零後兩組腳都各擺動一次回到中間；在半週期交界（剛擺完的那組剛著地）停下
  if (g_stopping && crossed && g_halvesSinceStop >= 2) {
    bool centered = true;
    for (int i = 0; i < NUM_LEGS; i++) centered = centered && fabsf(g_psi[i]) < 0.5f;
    if (centered) {
      LegAngles t[NUM_LEGS];
      for (int i = 0; i < NUM_LEGS; i++) t[i] = {pose::STAND_LIFT[i], g_psi[i]};
      motion::stream(t);
      finish();
      return;
    }
  }

  float d[NUM_LEGS];
  strokes(d);
  float u = fmodf(g_phase, 0.5f) / 0.5f;  // 這半週期的進度
  LegAngles t[NUM_LEGS];
  for (int i = 0; i < NUM_LEGS; i++) {
    bool swing = groupA(i) == (g_phase < 0.5f);
    float lift = pose::STAND_LIFT[i];
    if (swing) {
      if (!g_inSwing[i]) g_swingFrom[i] = g_psi[i];
      float e = (1 - cosf(PI * u)) / 2;
      g_psi[i] = g_swingFrom[i] + (-d[i] / 2 - g_swingFrom[i]) * e;
      lift += LIFT * sinf(PI * u);
    } else {
      g_psi[i] += d[i] * dt / (g_period / 2);
    }
    g_inSwing[i] = swing;
    g_psi[i] = constrain(g_psi[i], -HIP_LIMIT, HIP_LIMIT);
    t[i] = {lift, g_psi[i]};
  }
  motion::stream(t);
}

void setPeriod(float ms) { g_period = constrain(ms, 600.0f, 6000.0f); }
void setStroke(float deg) { g_stroke = constrain(deg, 10.0f, 50.0f); }
float stroke() { return g_stroke; }

void begin() {
  Preferences p;
  p.begin("gait", false);
  // 舊版只有一組 trim/heading（不分檔）。第一次開新版時兩檔都用出廠值（12/22 實測），
  // 不沿用舊值：舊值是哪一檔量的不一定，猜錯會走歪。舊值印出來給人對照。
  if (!p.isKey("trim0")) {
    if (p.isKey("trim"))
      Serial.printf("[步態] 舊版直線修正 %.3f / %.1f°，改成分檔：一般 %.2f / %.0f°、快 %.2f / %.0f°\n",
                    p.getFloat("trim", 0), p.getFloat("heading", 0), GEAR_TRIM_DEFAULT[0], GEAR_HEADING_DEFAULT[0],
                    GEAR_TRIM_DEFAULT[1], GEAR_HEADING_DEFAULT[1]);
    for (int g = 0; g < 2; g++) {
      char k1[8], k2[8];
      snprintf(k1, sizeof k1, "trim%d", g);
      snprintf(k2, sizeof k2, "head%d", g);
      p.putFloat(k1, GEAR_TRIM_DEFAULT[g]);
      p.putFloat(k2, GEAR_HEADING_DEFAULT[g]);
    }
  }
  for (int g = 0; g < 2; g++) {
    char k1[8], k2[8];
    snprintf(k1, sizeof k1, "trim%d", g);
    snprintf(k2, sizeof k2, "head%d", g);
    g_gearTrim[g] = p.getFloat(k1, GEAR_TRIM_DEFAULT[g]);
    g_gearHeading[g] = p.getFloat(k2, GEAR_HEADING_DEFAULT[g]);
  }
  int g = p.getUChar("gear", GEAR_NORMAL);
  p.end();
  setGear(g == GEAR_FAST ? GEAR_FAST : GEAR_NORMAL);
}

void setGear(int g) {
  g = g == GEAR_FAST ? GEAR_FAST : GEAR_NORMAL;
  g_gear = g;
  g_period = GEAR_PERIOD_MS[g];
  g_stroke = GEAR_STROKE[g];
  g_trim = g_gearTrim[g];
  g_heading = g_gearHeading[g];
  Preferences p;
  p.begin("gait", false);
  if (p.getUChar("gear", 255) != g) p.putUChar("gear", g);  // 沒變就不寫，少磨 flash
  p.end();
}

int gear() { return g_gear; }
const char *gearName(int g) { return g == GEAR_FAST ? "快" : "一般"; }

void setTrim(float yaw, float heading) {
  g_trim = constrain(yaw, -0.5f, 0.5f);
  g_heading = constrain(heading, -45.0f, 45.0f);
  g_gearTrim[g_gear] = g_trim;
  g_gearHeading[g_gear] = g_heading;
  char k1[8], k2[8];
  snprintf(k1, sizeof k1, "trim%d", g_gear);
  snprintf(k2, sizeof k2, "head%d", g_gear);
  Preferences p;
  p.begin("gait", false);
  p.putFloat(k1, g_trim);
  p.putFloat(k2, g_heading);
  p.end();
}

float trim() { return g_trim; }
float heading() { return g_heading; }
float period() { return g_period; }

bool walking() { return g_walking; }

void print() {
  Serial.printf("步態：%s vx=%.2f vy=%.2f w=%.2f phase=%.2f%s\n", g_walking ? "走路中" : "停著", g_vx, g_vy,
                g_w, g_phase, g_stopping ? "（收步中）" : "");
  if (!g_walking) return;
  Serial.print("髖：");
  for (int i = 0; i < NUM_LEGS; i++) Serial.printf(" %.1f", g_psi[i]);
  Serial.println();
}

}  // namespace gait
