#include "motion.h"
#include "bus.h"

namespace motion {
namespace {

const int NUM_JOINTS = NUM_LEGS * 2;
// 起點離角度限制多遠以內可以直接夾回範圍內（約 3.6°）；再遠代表腳被手扳到範圍外，例如收納姿勢
const int START_TOLERANCE = 15;
// 單顆調整的速度：每度 25ms（10° 約 0.25 秒），最短 0.3 秒、最長 3 秒
const float MS_PER_DEG = 25;
const uint32_t MIN_JOINT_MS = 300, MAX_JOINT_MS = 3000;

bool g_engaged = false;
bool g_busy = false, g_ease = true;
uint32_t g_t0 = 0, g_dur = 0, g_lastTick = 0;
float g_from[NUM_JOINTS], g_to[NUM_JOINTS], g_now[NUM_JOINTS];  // pos 單位

float degToPos(const JointCfg &c, float deg) { return 500 + c.sign * deg / DEG_PER_UNIT; }

void send(uint32_t ms) {
  for (int j = 0; j < NUM_JOINTS; j++) bus::moveTo(joint(j).id, lroundf(g_now[j]), ms);
}

// 角度範圍 lo..hi（度），sign 為負時 pos 的上下限會對調
void degRange(const JointCfg &c, int16_t pMin, int16_t pMax, float &lo, float &hi) {
  lo = posToDeg(c, pMin);
  hi = posToDeg(c, pMax);
  if (lo > hi) {
    float t = lo;
    lo = hi;
    hi = t;
  }
}

String fmtDeg(float d) { return (d > 0 ? "+" : "") + String(d, 1) + "°"; }

}  // namespace

const JointCfg &joint(int j) { return j < NUM_LEGS ? LIFT[j] : HIP[j - NUM_LEGS]; }
float posToDeg(const JointCfg &c, float pos) { return (pos - 500) * c.sign * DEG_PER_UNIT; }

String jointLabel(int j) {
  return "第 " + String(j % NUM_LEGS + 1) + " 隻腳的" + (j < NUM_LEGS ? "抬腿" : "髖") + "（ID " +
         String(joint(j).id) + "）";
}

// 超出範圍時要往哪轉：角度太大要往負的方向轉，太小往正的方向。
// 抬腿 + = 往上；髖 + = 從上往下看順時針，腳順時針編號，所以 + 是往下一號腳那側。
String turnHint(int j, float d, float lo, float hi) {
  bool down = d > hi;  // 要把角度變小
  int amount = (int)ceilf(down ? d - hi : lo - d);
  String s;
  if (j < NUM_LEGS) {
    s = down ? "往下轉" : "往上轉";
  } else {
    int leg = j - NUM_LEGS + 1;
    int toward = down ? (leg == 1 ? NUM_LEGS : leg - 1) : (leg == NUM_LEGS ? 1 : leg + 1);
    s = String(down ? "從上往下看逆時針轉" : "從上往下看順時針轉") + "（往第 " + String(toward) + " 隻腳那側）";
  }
  return s + "至少 " + String(amount) + "°；轉到" + (j < NUM_LEGS ? "腳水平" : "腳朝外伸直") + "（0°）附近最保險";
}

bool start(const LegAngles target[NUM_LEGS], uint32_t ms, String &msg, bool ease) {
  g_ease = ease;
  msg = "";
  if (!g_engaged) {
    for (int j = 0; j < NUM_JOINTS; j++) {
      const JointCfg &c = joint(j);
      int16_t pos;
      if (!bus::readPos(c.id, pos)) {
        msg = jointLabel(j) + " 沒有回應，不動作（電池有接好嗎？）";
        return false;
      }
      if (pos < c.posMin - START_TOLERANCE || pos > c.posMax + START_TOLERANCE) {
        float lo, hi;
        degRange(c, c.posMin, c.posMax, lo, hi);
        float d = posToDeg(c, pos);
        msg = jointLabel(j) + " 現在在 " + fmtDeg(d) + "（pos " + String(pos) + "），超出可動範圍 " + fmtDeg(lo) +
              "～" + fmtDeg(hi) + "。請在卸力狀態用手把它" + turnHint(j, d, lo, hi);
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
      msg += jointLabel(j) + " 被角度限制擋住";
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

bool moveJoint(int j, float deg, String &msg) {
  msg = "";
  if (j < 0 || j >= NUM_JOINTS) {
    msg = "關節編號錯誤";
    return false;
  }
  const JointCfg &c = joint(j);
  float lo, hi;
  degRange(c, c.walkMin, c.walkMax, lo, hi);
  String note;
  if (deg < lo || deg > hi) {
    deg = constrain(deg, lo, hi);
    note = "，超出可調範圍，改成 " + fmtDeg(deg);
  }
  // 其他 11 顆維持原狀：上力中用目前目標；卸力時用實際位置（夾回可動範圍，超出太多的由 start 擋下）
  LegAngles t[NUM_LEGS];
  if (g_engaged) {
    target(t);
  } else {
    for (int k = 0; k < NUM_JOINTS; k++) {
      const JointCfg &ck = joint(k);
      int16_t pos;
      if (!bus::readPos(ck.id, pos)) {
        msg = jointLabel(k) + " 沒有回應，不動作（電池有接好嗎？）";
        return false;
      }
      float d = posToDeg(ck, constrain(pos, ck.posMin, ck.posMax));
      (k < NUM_LEGS ? t[k].lift : t[k - NUM_LEGS].hip) = d;
    }
  }
  float &slot = j < NUM_LEGS ? t[j].lift : t[j - NUM_LEGS].hip;
  uint32_t ms = constrain((uint32_t)(fabsf(deg - slot) * MS_PER_DEG), MIN_JOINT_MS, MAX_JOINT_MS);
  slot = deg;
  String err;
  // 上一次還沒到位就接著改目標（網頁按住連續調）：用等速，避免每一段都從 0 緩起、一頓一頓
  if (!start(t, ms, err, !g_busy)) {
    msg = err;
    return false;
  }
  msg = jointLabel(j) + " → " + fmtDeg(deg) + note + (err.length() ? "；" + err : "");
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
