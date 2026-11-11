#include "motion.h"
#include "bus.h"

namespace motion {
namespace {

const int NUM_JOINTS = NUM_LEGS * 2;
// 起點離角度限制多遠以內可以直接夾回範圍內（約 3.6°）；再遠代表腳被手扳到範圍外，例如收納姿勢
const int START_TOLERANCE = 15;

bool g_engaged = false;
bool g_busy = false, g_ease = true;
uint32_t g_t0 = 0, g_dur = 0, g_lastTick = 0;
float g_from[NUM_JOINTS], g_to[NUM_JOINTS], g_now[NUM_JOINTS];  // pos 單位

// 關節順序：0..5 抬腿、6..11 髖
const JointCfg &joint(int j) { return j < NUM_LEGS ? LIFT[j] : HIP[j - NUM_LEGS]; }

float degToPos(const JointCfg &c, float deg) { return 500 + c.sign * deg / DEG_PER_UNIT; }
float posToDeg(const JointCfg &c, float pos) { return (pos - 500) * c.sign * DEG_PER_UNIT; }

void send(uint32_t ms) {
  for (int j = 0; j < NUM_JOINTS; j++) bus::moveTo(joint(j).id, lroundf(g_now[j]), ms);
}

}  // namespace

bool start(const LegAngles target[NUM_LEGS], uint32_t ms, String &msg, bool ease) {
  g_ease = ease;
  msg = "";
  if (!g_engaged) {
    for (int j = 0; j < NUM_JOINTS; j++) {
      const JointCfg &c = joint(j);
      int16_t pos;
      if (!bus::readPos(c.id, pos)) {
        msg = "ID " + String(c.id) + " 無回應，不動作";
        return false;
      }
      if (pos < c.posMin - START_TOLERANCE || pos > c.posMax + START_TOLERANCE) {
        msg = "ID " + String(c.id) + " 在 " + String(pos) + "，超出 " + String(c.posMin) + ".." +
              String(c.posMax) + " 太多，請先用手扳回範圍內";
        return false;
      }
      g_now[j] = constrain(pos, c.posMin, c.posMax);
    }
  }
  for (int j = 0; j < NUM_JOINTS; j++) {
    const JointCfg &c = joint(j);
    const LegAngles &t = target[j % NUM_LEGS];
    float p = degToPos(c, j < NUM_LEGS ? t.lift : t.hip);
    if (p < c.posMin || p > c.posMax) {
      if (msg.length()) msg += "；";
      msg += "ID " + String(c.id) + " 被角度限制擋住";
      p = constrain(p, c.posMin, c.posMax);
    }
    g_from[j] = g_now[j];
    g_to[j] = p;
  }
  g_engaged = true;
  g_busy = true;
  g_t0 = g_lastTick = millis();
  g_dur = max<uint32_t>(ms, TICK_MS);
  return true;
}

void update() {
  if (!g_busy) return;
  uint32_t now = millis();
  if (now - g_lastTick < TICK_MS) return;
  g_lastTick = now;
  float u = (float)(now - g_t0) / g_dur;
  if (u >= 1) {
    for (int j = 0; j < NUM_JOINTS; j++) g_now[j] = g_to[j];
    g_busy = false;
  } else {
    float e = g_ease ? (1 - cosf(PI * u)) / 2 : u;
    for (int j = 0; j < NUM_JOINTS; j++) g_now[j] = g_from[j] + (g_to[j] - g_from[j]) * e;
  }
  send(TICK_MS);
}

bool busy() { return g_busy; }

bool stream(const LegAngles target[NUM_LEGS]) {
  if (!g_engaged || g_busy) return false;
  for (int j = 0; j < NUM_JOINTS; j++) {
    const JointCfg &c = joint(j);
    const LegAngles &t = target[j % NUM_LEGS];
    // 走路用較窄的範圍：髖 ±43° 才不會撞到隔壁腳
    g_now[j] = g_to[j] = constrain(degToPos(c, j < NUM_LEGS ? t.lift : t.hip), c.walkMin, c.walkMax);
  }
  send(TICK_MS);
  return true;
}

void stop() {
  if (!g_busy) return;
  g_busy = false;
  for (int j = 0; j < NUM_JOINTS; j++) g_to[j] = g_now[j];
  send(TICK_MS);
}

bool settle(String &msg) {
  msg = "";
  if (!g_engaged || g_busy) {
    msg = "要上力而且停著才能 settle";
    return false;
  }
  for (int j = 0; j < NUM_JOINTS; j++) {
    const JointCfg &c = joint(j);
    int16_t pos;
    if (!bus::readPos(c.id, pos)) {
      msg += "ID " + String(c.id) + " 無回應；";
      continue;
    }
    g_now[j] = g_to[j] = constrain(pos, c.posMin, c.posMax);
    bus::moveTo(c.id, lroundf(g_now[j]), TICK_MS);
  }
  return true;
}

void relax() {
  g_busy = false;
  g_engaged = false;
  for (int j = 0; j < NUM_JOINTS; j++) bus::setLoad(joint(j).id, false);
}

int reportLag(int maxErr) {
  int n = 0;
  for (int j = 0; j < NUM_JOINTS; j++) {
    int16_t pos;
    if (!bus::readPos(joint(j).id, pos)) continue;
    int err = pos - lroundf(g_to[j]);
    if (abs(err) > maxErr) {
      Serial.printf("[沒到位] ID %u 目標 %ld 實際 %d（差 %.1f°）\n", joint(j).id, lroundf(g_to[j]), pos,
                    err * DEG_PER_UNIT);
      n++;
    }
  }
  return n;
}

bool engaged() { return g_engaged; }

void target(LegAngles out[NUM_LEGS]) {
  for (int i = 0; i < NUM_LEGS; i++) {
    out[i].lift = posToDeg(LIFT[i], g_to[i]);
    out[i].hip = posToDeg(HIP[i], g_to[NUM_LEGS + i]);
  }
}

}  // namespace motion
