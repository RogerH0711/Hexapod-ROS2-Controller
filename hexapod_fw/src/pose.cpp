#include "pose.h"
#include "bus.h"
#include "motion.h"

namespace pose {
namespace {

enum Finish { NONE, SETTLE, RELAX };
struct Step {
  LegAngles legs[NUM_LEGS];
  uint32_t ms;
};

const int MAX_STEPS = 4;
const int LAG_WARN = 12;  // 約 3°
Step g_steps[MAX_STEPS];
int g_nSteps = 0, g_cur = 0;
Finish g_finish = NONE;
bool g_active = false, g_waitSettle = false, g_relaxing = false;
uint32_t g_doneAt = 0;

void clear() { g_nSteps = g_cur = 0; }

void add(const float lift[NUM_LEGS], float hip, uint32_t ms) {
  Step &s = g_steps[g_nSteps++];
  for (int i = 0; i < NUM_LEGS; i++) s.legs[i] = {lift[i], hip};
  s.ms = ms;
}

void add(float lift, float hip, uint32_t ms) {
  float l[NUM_LEGS];
  for (float &x : l) x = lift;
  add(l, hip, ms);
}

bool startStep(String &msg) { return motion::start(g_steps[g_cur].legs, g_steps[g_cur].ms, msg); }

bool run(Finish finish, String &msg) {
  g_finish = finish;
  g_waitSettle = false;
  g_relaxing = finish == RELAX;
  g_active = startStep(msg);
  return g_active;
}

}  // namespace

// 讀實際位置：任何一隻抬腿高於 STOWED_ABOVE 就是收納中。讀不到的腳不算。
bool stowed() {
  for (int i = 0; i < NUM_LEGS; i++) {
    int16_t pos;
    if (bus::readPos(LIFT[i].id, pos) && (pos - 500) * LIFT[i].sign * DEG_PER_UNIT > STOWED_ABOVE)
      return true;
  }
  return false;
}

bool stand(String &msg) {
  clear();
  add(STAND_LIFT, 0, MOVE_MS);
  return run(SETTLE, msg);
}

bool sit(String &msg) {
  clear();
  add(SIT_LIFT, 0, MOVE_MS);
  return run(RELAX, msg);
}

bool stow(String &msg) {
  clear();
  add(SIT_LIFT, 0, MOVE_MS);  // 已經趴著的話這步幾乎不動
  add(SIT_LIFT, STOW_HIP, STOW_HIP_MS);
  add(STOW_LIFT, STOW_HIP, STOW_LIFT_MS);
  return run(RELAX, msg);
}

bool unfold(String &msg) {
  clear();
  add(STOW_LIFT, STOW_HIP, 1500);  // 收納時卸力，先上力回到收納角度
  add(SIT_LIFT, STOW_HIP, STOW_LIFT_MS);
  add(SIT_LIFT, 0, STOW_HIP_MS);
  add(STAND_LIFT, 0, MOVE_MS);
  return run(SETTLE, msg);
}

bool toggleStow(String &msg) {
  bool unfolding = stowed();
  msg = unfolding ? "展開" : "收納";
  String err;
  if (unfolding ? unfold(err) : stow(err)) return true;
  msg = err;
  return false;
}

void update() {
  if (!g_active || motion::busy()) return;
  if (g_waitSettle) {
    if (millis() - g_doneAt < SETTLE_DELAY_MS) return;
    String msg;
    motion::settle(msg);
    if (msg.length()) Serial.println(msg);
    g_active = g_waitSettle = false;
    return;
  }
  if (++g_cur < g_nSteps) {
    String msg;
    if (!startStep(msg)) {
      Serial.println(msg);
      g_active = false;
    }
    return;
  }
  if (g_finish == RELAX) {
    // 卸力前檢查：收納時腳會超過垂直，卸力後會倒向上板，事後就分不出是不是轉的時候碰到
    motion::reportLag(LAG_WARN);
    motion::relax();
    g_active = g_relaxing = false;
  } else if (g_finish == SETTLE) {
    g_doneAt = millis();
    g_waitSettle = true;
  } else {
    g_active = false;
  }
}

void cancel() { g_active = g_waitSettle = g_relaxing = false; }

bool busy() { return g_active; }
bool sitting() { return g_active && g_relaxing; }

}  // namespace pose
